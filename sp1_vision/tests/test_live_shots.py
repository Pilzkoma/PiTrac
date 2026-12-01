"""live_shots: the state machine, the recordings and the live state file
(live shots design 2026-11-30). The camera loop itself is checked live."""

import json
import os
import socket
import tempfile
import threading
import unittest

import numpy as np

from sp1_vision import live_shots as ls
from sp1_vision import shot_times, strobe_shot

O, I, A, R, N = ls.OFFLINE, ls.IDLE, ls.ARMED, ls.READY, ls.ANALYSING


class Transitions(unittest.TestCase):
    def test_transition_table(self):
        t = ls.transition
        self.assertEqual(t(O, "connected"), I)
        for s in (I, A, R, N):
            self.assertEqual(t(s, "disconnected"), O)
        self.assertEqual(t(I, "sim_ready"), A)
        self.assertEqual(t(A, "sim_not_ready"), I)
        self.assertEqual(t(R, "sim_not_ready"), I)
        self.assertEqual(t(A, "rest_stable"), R)
        self.assertEqual(t(R, "rest_lost"), A)
        self.assertEqual(t(R, "impact"), N)
        self.assertEqual(t(N, "sent"), I)
        # every other pair keeps the state
        self.assertEqual(t(O, "sim_ready"), O)
        self.assertEqual(t(I, "rest_stable"), I)
        self.assertEqual(t(A, "impact"), A)
        self.assertEqual(t(I, "impact"), I)

    def test_refused_result_returns_to_armed(self):
        self.assertEqual(ls.transition(N, "refused"), A)

    def test_failed_send_goes_idle(self):
        self.assertEqual(ls.transition(N, "send_failed"), I)

    def test_mode_change_while_analysing_is_ignored(self):
        for ev in ("sim_ready", "sim_not_ready", "rest_stable", "rest_lost", "impact", "connected"):
            self.assertEqual(ls.transition(N, ev), N, ev)


class NewestPair(unittest.TestCase):
    def test_pairs_the_newest_cam2_frame_with_its_cam1_frame(self):
        from sp1_vision import live_capture
        ring = live_capture.RingBuffer()
        for k in range(5):
            ring.append(1, 0.010 * k + 0.0140, "c1-%d" % k)
            if k < 4:                                  # cam2 of period 4 not arrived yet
                ring.append(2, 0.010 * k + 0.0150, "c2-%d" % k)
        t, b1, b2 = ls.newest_pair(ring)
        self.assertEqual((b1, b2), ("c1-3", "c2-3"))
        self.assertAlmostEqual(t, 0.044)

    def test_no_pair_without_frames(self):
        from sp1_vision import live_capture
        ring = live_capture.RingBuffer()
        self.assertIsNone(ls.newest_pair(ring))
        ring.append(1, 0.1, "x")
        self.assertIsNone(ls.newest_pair(ring))


class Recordings(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()

    def test_recording_round_trip(self):
        ok, buf = __import__("cv2").imencode(".jpg", np.zeros((8, 8), np.uint8))
        got = {1: [(100.0 + 0.01 * k, buf.reshape(-1)) for k in range(5)],
               2: [(100.001 + 0.01 * k, buf.reshape(-1)) for k in range(5)]}
        info = strobe_shot.trigger_info(10.0, 900, 100, 5, 1000, {"mode": "short"})
        res = {"status": "rejected: x", "track": None, "launch": None, "images": [], "spin": None,
               "components": None, "coarse_components": None, "rest_xyz": np.zeros(3),
               "t_imp": 0.0, "info": None, "_rays": []}
        path = ls.write_recording(self.root, 1764540000.0, "short", got, info, res,
                                  {"window": 0.1, "analyse": 0.5})
        self.assertTrue(path.startswith(self.root))
        self.assertTrue(path.endswith("_short"))
        back = strobe_shot.load_raw(path)
        self.assertEqual((len(back[1]), len(back[2])), (5, 5))
        self.assertAlmostEqual(back[1][1][0] - back[1][0][0], 0.01, places=3)
        self.assertEqual(shot_times.load_trigger_info(path)["offset_us"], 1000)
        with open(os.path.join(path, "result.json")) as fh:
            self.assertEqual(json.load(fh)["status"], "rejected: x")
        with open(os.path.join(path, "timing.json")) as fh:
            self.assertEqual(json.load(fh)["analyse"], 0.5)

    def test_prune_keeps_newest(self):
        for name in ("2026-12-01/090000_putt", "2026-12-01/090100_short", "2026-12-02/080000_putt",
                     "2026-12-02/080500_full", "2026-11-30/230000_short"):
            os.makedirs(os.path.join(self.root, name))
        ls.prune_recordings(self.root, keep=3)
        left = sorted(d + "/" + n for d in os.listdir(self.root)
                      for n in os.listdir(os.path.join(self.root, d)))
        self.assertEqual(left, ["2026-12-01/090100_short", "2026-12-02/080000_putt",
                                "2026-12-02/080500_full"])


class StateFile(unittest.TestCase):
    def test_live_state_file_is_atomic(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "live.json")
        ls.write_live_state(p, {"state": R, "mode": "putt", "cameras_held": True, "last_shot": None})
        with open(p) as fh:
            st = json.load(fh)
        self.assertEqual((st["state"], st["mode"], st["cameras_held"]), (R, "putt", True))
        self.assertEqual(st["pid"], os.getpid())
        self.assertFalse(os.path.exists(p + ".tmp"))


@unittest.skipUnless(hasattr(socket, "AF_UNIX"), "Unix sockets (Jetson)")
class SendRequest(unittest.TestCase):
    def test_round_trip_and_no_link(self):
        d = tempfile.mkdtemp()
        path = os.path.join(d, "s.sock")
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(path)
        srv.listen(1)

        def serve():
            c, _ = srv.accept()
            f = c.makefile("rw")
            msg = json.loads(f.readline())
            f.write(json.dumps({"status": "ok", "echo": msg["type"]}) + "\n")
            f.flush()
            c.close()

        th = threading.Thread(target=serve)
        th.start()
        self.assertEqual(ls.send_request(path, {"type": "ball_detected", "value": True}),
                         {"status": "ok", "echo": "ball_detected"})
        th.join(2)
        srv.close()
        self.assertIsNone(ls.send_request(os.path.join(d, "none.sock"), {"type": "x"}, timeout_s=0.5))


class FakeRing:
    def __init__(self, got):
        self.got = got

    def wait_until(self, t, timeout):
        return True

    def as_got(self, t0, t1):
        return {n: [(t, b) for t, b in self.got[n] if t0 <= t < t1] for n in (1, 2)}


class FakeCams:
    def __init__(self):
        self.calls = []
        self.armed = True
        self.caps = {1: None}

    def disarm(self):
        self.calls.append("disarm")
        self.armed = False

    def arm(self, sim):
        self.calls.append("arm")
        self.armed = True
        return {"shot_mode": sim}

    def open(self):
        self.calls.append("open")

    def close(self):
        self.calls.append("close")


class FakeWatch:
    def __init__(self, still=False):
        self.still = still

    def still_there(self, buf):
        return self.still


def service(tmp, state, got=None, still=False):
    """A LiveService without hardware: fakes for ring, cameras and watch."""
    from unittest import mock
    s = ls.LiveService.__new__(ls.LiveService)
    s.socket_path = os.path.join(tmp, "none.sock")
    s.shots_root = os.path.join(tmp, "shots")
    s.rig = s.mmap = s.floor = None
    buf = np.frombuffer(b"x", np.uint8)
    s.ring = FakeRing(got or {1: [(10.0 + 0.01 * k, buf) for k in range(200)],
                              2: [(10.001 + 0.01 * k, buf) for k in range(200)]})
    s.cams = FakeCams()
    s.pool = None
    s.state = state
    s.sim = {"connected": True, "ready": True, "mode": "putt", "club": "PT"}
    s.mode = "putt"
    s.info = strobe_shot.trigger_info(10.0, 900, 100, 5, 1000, s.sim)
    s.last_shot = None
    s._reset_ball()
    s.ball = type("B", (), {"xyz_m": np.array([0.0, 0.1, 0.45]), "uv1": (640.0, 400.0), "radius1_px": 44.0})()
    s.impact_watch = FakeWatch(still)
    return s


class ServiceLogic(unittest.TestCase):
    def setUp(self):
        from unittest import mock
        self.tmp = tempfile.mkdtemp()
        self.patches = [mock.patch.object(ls, "led", lambda m: None),
                        mock.patch.object(ls, "LIVE_STATE_PATH", os.path.join(self.tmp, "live.json"))]
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in self.patches:
            p.stop()

    def test_mode_change_while_ready_keeps_the_strobe_and_the_ball(self):
        # final review I4: one pattern for every mode - a club change never re-arms
        from unittest import mock
        s = service(self.tmp, ls.READY)
        ball = s.ball
        new = dict(s.sim, mode="short", club="SW")
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=new):
            s._poll_sim()
        self.assertEqual(s.state, ls.READY)
        self.assertEqual(s.cams.calls, [])
        self.assertIs(s.ball, ball)
        self.assertEqual((s.mode, s.info["shot_mode"]["mode"]), ("short", "short"))

    def test_an_analysis_error_is_refused_and_recorded(self):
        # final review I6: an exception in the analysis never ends the service
        from unittest import mock
        s = service(self.tmp, ls.READY)
        with mock.patch.object(ls.rest_ball, "rest_position", return_value=(s.ball.xyz_m, "refined x")), \
                mock.patch.object(ls.live_analysis, "analyse_window", side_effect=RuntimeError("boom")):
            s._shot(11.0)
        self.assertEqual(s.state, ls.ARMED)
        self.assertTrue(s.last_shot["status"].startswith("error: RuntimeError: boom"))
        self.assertIsNotNone(s.last_shot["recording"])
        self.assertTrue(os.path.isdir(s.last_shot["recording"]))

    def test_a_ball_back_at_its_spot_is_refused_without_analysis(self):
        # final review I7: no half minute of analysis for a nudged ball
        from unittest import mock
        s = service(self.tmp, ls.READY, still=True)
        with mock.patch.object(ls.live_analysis, "analyse_window",
                               side_effect=AssertionError("must not run")) as aw:
            s._shot(11.0)
        self.assertEqual(s.state, ls.ARMED)
        self.assertIn("rest spot", s.last_shot["status"])
        aw.assert_not_called()

    def test_the_rest_is_refined_at_the_impact_as_the_replay_does(self):
        # final review I8: the same rest path as acceptance 1's replay
        from unittest import mock
        s = service(self.tmp, ls.READY)
        seen = {}

        def rest_position(rig, got, t_imp, seed):
            seen["t_imp"], seen["n"] = t_imp, len(got[1])
            return seed, "refined from test"

        res = {"status": "rejected: test", "track": None, "launch": None, "timing": {}}
        with mock.patch.object(ls.rest_ball, "rest_position", side_effect=rest_position), \
                mock.patch.object(ls.live_analysis, "analyse_window", return_value=res) as aw:
            s._shot(11.0)
        self.assertEqual(seen["t_imp"], 11.0)
        self.assertGreater(seen["n"], 50)              # the frames of the second before the impact
        self.assertIs(aw.call_args[0][7], True)        # rest_refined

    def test_failed_send_is_marked(self):
        # final review I5: the live pill shows "nicht gesendet"
        from unittest import mock
        s = service(self.tmp, ls.READY)
        res = {"status": "rolling: x", "track": type("T", (), {"model": "rolling"})(),
               "launch": {"speed_mps": 1.0, "launch_deg": 0.0, "direction_deg": 0.0},
               "components": None, "timing": {}}
        with mock.patch.object(ls.rest_ball, "rest_position", return_value=(s.ball.xyz_m, "refined")), \
                mock.patch.object(ls.live_analysis, "analyse_window", return_value=res), \
                mock.patch.object(ls, "send_request", return_value={"status": "ok", "gspro_code": None}):
            s._shot(11.0)
        self.assertEqual(s.state, ls.IDLE)
        self.assertIs(s.last_shot["sent"], False)


class SigTerm(unittest.TestCase):
    def test_sigterm_runs_the_cleanup(self):
        # final review I1: systemctl stop / kill must reach run()'s finally
        import signal
        old = signal.getsignal(signal.SIGTERM)
        try:
            ls.install_sigterm()
            with self.assertRaises(SystemExit):
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
        finally:
            signal.signal(signal.SIGTERM, old)


if __name__ == "__main__":
    unittest.main()
