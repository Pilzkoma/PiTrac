"""live_shots: the state machine, the recordings and the live state file
(live shots design 2026-11-30). The camera loop itself is checked live."""

import json
import os
import socket
import tempfile
import time
import threading
import unittest

import numpy as np

from sp1_vision import live_shots as ls
from sp1_vision import flash_patterns, shot_times, strobe_shot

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

    def window(self, cam, t0, t1):
        return [(t, b) for t, b in self.got[cam] if t0 <= t < t1]

    def newest(self, cam):
        return self.got[cam][-1][0] if self.got[cam] else None

    def as_got(self, t0, t1):
        return {n: self.window(n, t0, t1) for n in (1, 2)}


class FakeCams:
    def __init__(self):
        self.calls = []
        self.armed = True
        self.caps = {1: None}

    def disarm(self):
        self.calls.append("disarm")
        self.armed = False
        if hasattr(self, "log"):
            self.log.append("disarm")

    def arm(self, sim):
        self.calls.append("arm")
        self.armed = True
        return flash_patterns.record(flash_patterns.pattern_for(sim), sim)

    def open(self):
        self.calls.append("open")

    def close(self):
        self.calls.append("close")


class FakeWatch:
    """gone() from the frame buffer: frames labelled b"g" are gone."""

    def gone(self, buf):
        return bytes(buf) == b"g"

    def still_there(self, buf):
        return not self.gone(buf)


class FakePrep:
    def __init__(self, t_p, rest=(0.0, 0.1, 0.45)):
        self.t_p, self.rest_xyz = t_p, np.array(rest)
        self.rest_refined, self.rest_note, self.cost_s = True, "refined (fake)", 0.5

    def ref(self, cam):
        return None


class FakePool:
    def __init__(self):
        self.jobs = []

    def apply_async(self, fn, args):
        self.jobs.append((fn, args))
        return type("J", (), {"ready": lambda self: False})()


class FakeCones:
    """fast_analysis.ConeWorkers without fits: every circle a ray at once."""

    def __init__(self, executor=None):
        self.done = []

    def submit(self, rig, cam, gray, circle, t, k, period=None):
        self.done.append((cam, k, t, circle, "ray"))

    def due(self, period):
        out, self.done = self.done, []
        return out

    def wait_all(self):
        return self.due(None)


class FakeTracker:
    """Scripted: seed_at - the period whose update seeds (None: never);
    done_at - the period whose update ends tracking."""
    made = []

    def __init__(self, rig, rest, info, mode, t_cand, seed_at=None, done_at=3, ended="lost",
                 raise_at=None):
        self.rest, self.t_cand, self.seed_at, self.done_at = rest, t_cand, seed_at, done_at
        self.ended, self.raise_at = ended, raise_at
        self.state, self.points, self.circles, self.verdict, self.ended_by = "seeking", [], [], None, None
        self.k0 = None
        FakeTracker.made.append(self)

    def boxes(self, k):
        return {1: None, 2: None}

    def fit_boxes(self):
        return {1: None, 2: None}

    def update(self, k, cands):
        self.k0 = k if self.k0 is None else self.k0
        n = k - self.k0
        if self.raise_at is not None and n >= self.raise_at:
            raise RuntimeError("bad frame")
        acc = []
        if self.seed_at is not None and n >= self.seed_at:
            self.state = "tracking"
            self.points.append(n)
            acc = [(1, k, 0.0, (1.0, 2.0, 40.0)), (2, k, 0.001, (3.0, 4.0, 40.0))]
            self.circles += acc
        if n >= self.done_at:
            self.stop(self.ended)
        return acc

    def stop(self, why):
        if self.state != "done":
            self.state, self.ended_by = "done", why
            self.verdict = ("track", self.circles) if self.points else ("no shot", "no ball left the rest spot")


def labelled(pattern, t0=10.0):
    """Ring frames from a pattern string: "p" present, "g" gone, one per period."""
    got = {1: [], 2: []}
    for k, ch in enumerate(pattern):
        b = np.frombuffer(ch.encode(), np.uint8)
        got[1].append((t0 + 0.01 * k, b))
        got[2].append((t0 + 0.01 * k + 0.001, b))
    return got


def service(tmp, state, got=None):
    """A LiveService without hardware: fakes for ring, cameras, watch, pool."""
    s = ls.LiveService.__new__(ls.LiveService)
    s.socket_path = os.path.join(tmp, "none.sock")
    s.shots_root = os.path.join(tmp, "shots")
    s.rig = s.mmap = s.floor = None
    s.ring = FakeRing(got or labelled("p" * 200))
    s.cams = FakeCams()
    s.pool = FakePool()
    s.threads = None
    s.io = None
    s.state = state
    s.sim = {"connected": True, "ready": True, "mode": "putt", "club": "PT"}
    s.mode = "putt"
    s.info = flash_patterns.record(flash_patterns.pattern_for(s.sim), s.sim)
    s.last_shot = None
    s.early, s.search_at = False, None
    s._reset_ball()
    s.ball = type("B", (), {"xyz_m": np.array([0.0, 0.1, 0.45]), "uv1": (640.0, 400.0),
                            "radius1_px": 44.0})()
    s.impact_watch = FakeWatch()
    s._make_watch = lambda ball, buf: FakeWatch()
    s.bounds = (30.0, 100.0)
    s.prep = FakePrep(9.5) if state == ls.READY else None
    s.last_frame_t = 9.99
    return s


class ServiceLogic(unittest.TestCase):
    def setUp(self):
        from unittest import mock
        self.tmp = tempfile.mkdtemp()
        self.sent = []
        FakeTracker.made = []
        self.patches = [mock.patch.object(ls, "led", lambda m: None),
                        mock.patch.object(ls, "LIVE_STATE_PATH", os.path.join(self.tmp, "live.json")),
                        mock.patch.object(ls, "send_request",
                                          lambda path, msg, timeout_s=8.0: self.sent.append(msg) or
                                          {"status": "ok", "gspro_code": 200}),
                        mock.patch.object(ls, "_decode", lambda buf: buf),
                        mock.patch.object(ls.fast_track, "crop_candidates", lambda *a: []),
                        mock.patch.object(ls.fast_analysis, "ConeWorkers", FakeCones)]
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in self.patches:
            p.stop()

    def run_frames(self, s, tracker_kw, finish=None):
        """Drive the impact / tracking steps over every ring frame."""
        from unittest import mock
        finish = finish or (lambda *a, **k: {"status": "rejected: test", "track": None,
                                             "launch": None, "components": None, "timing": {}})
        make = lambda *a: FakeTracker(*a, **tracker_kw.pop(0) if tracker_kw else {})  # noqa: E731
        with mock.patch.object(ls.fast_track, "Tracker", make), \
                mock.patch.object(ls.fast_analysis, "finish", side_effect=finish) as fin:
            for _ in range(400):
                if s.tracking is not None:
                    s._track_step()
                elif s.state == ls.READY:
                    s._impact_step()
                else:
                    break
            return fin

    def test_ready_waits_for_the_first_prep(self):
        s = service(self.tmp, ls.ARMED)
        s._on_rest_ball(s.ball, 10.5)
        self.assertEqual(s.state, ls.ARMED)
        self.assertEqual(len(s.pool.jobs), 1)
        self.assertFalse([m for m in self.sent if m.get("type") == "ball_detected"])
        s._on_prep(FakePrep(10.5))
        self.assertEqual(s.state, ls.READY)
        self.assertIn({"type": "ball_detected", "value": True}, self.sent)

    def test_a_flicker_keeps_the_ball_ready_and_the_next_shot_is_found(self):
        s = service(self.tmp, ls.READY, labelled("ppppgpppppppgggggggggggggggg" + "p" * 40))
        good = {"status": "no spin: estimated (fast path)", "launch": {"speed_mps": 4.5, "launch_deg": 30.0,
                "direction_deg": 1.0}, "components": None, "track": None, "timing": {}}
        fin = self.run_frames(s, [{"seed_at": None, "done_at": 2}, {"seed_at": 1, "done_at": 4}],
                              finish=lambda *a, **k: dict(good))
        self.assertEqual(len(FakeTracker.made), 2)
        self.assertEqual(s.cams.calls.count("disarm"), 1)
        shots = [m for m in self.sent if m.get("type") == "shot"]
        self.assertEqual(len(shots), 1)
        self.assertEqual(shots[0]["spin_source"], "estimated")
        self.assertEqual(s.state, ls.IDLE)
        self.assertEqual(fin.call_count, 1)

    def test_seeding_enters_analysing(self):
        s = service(self.tmp, ls.READY, labelled("pppgggggggggggggg" + "p" * 20))
        from unittest import mock
        make = lambda *a: FakeTracker(*a, seed_at=1, done_at=50)  # noqa: E731
        with mock.patch.object(ls.fast_track, "Tracker", make):
            for _ in range(10):
                if s.tracking is not None:
                    s._track_step()
                else:
                    s._impact_step()
                if s.state == ls.ANALYSING:
                    break
        self.assertEqual(s.state, ls.ANALYSING)
        self.assertIn({"type": "ball_detected", "value": False}, self.sent)

    def test_finished_track_is_sent_and_recorded(self):
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        good = {"status": "no spin: estimated (fast path)", "launch": {"speed_mps": 4.5, "launch_deg": 30.0,
                "direction_deg": 1.0}, "components": None, "track": None, "timing": {"fit": 0.01}}
        self.run_frames(s, [{"seed_at": 0, "done_at": 3}], finish=lambda *a, **k: dict(good))
        self.assertEqual(s.state, ls.IDLE)
        self.assertEqual([m["type"] for m in self.sent if m.get("type") == "shot"], ["shot"])
        rec = s.last_shot["recording"]
        with open(os.path.join(rec, "result.json")) as fh:
            self.assertEqual(json.load(fh)["status"], good["status"])
        with open(os.path.join(rec, "timing.json")) as fh:
            tm = json.load(fh)
        self.assertIn("latency_s", tm)
        self.assertIn("prep_age_s", tm)

    def test_rejected_track_returns_to_armed(self):
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        self.run_frames(s, [{"seed_at": 0, "done_at": 3}])
        self.assertEqual(s.state, ls.ARMED)
        self.assertFalse([m for m in self.sent if m.get("type") == "shot"])
        self.assertTrue(s.last_shot["status"].startswith("rejected"))

    def test_an_unseeded_candidate_is_not_analysed(self):
        # a nudged ball, a passing foot: nothing left the spot - no finish,
        # no shot, the ball stays ready
        s = service(self.tmp, ls.READY, labelled("pppgpppp" + "p" * 20))
        fin = self.run_frames(s, [{"seed_at": None, "done_at": 2}])
        self.assertEqual(fin.call_count, 0)
        self.assertEqual(s.state, ls.READY)
        self.assertEqual(s.cams.calls, [])
        self.assertIsNone(s.last_shot)

    def test_an_unseeded_candidate_is_recorded_apart(self):
        # 2026-12-04 live: two hard putts never seeded and left nothing to
        # look at; the candidates go to shots/candidates/, kept few
        s = service(self.tmp, ls.READY, labelled("pppgpppp" + "p" * 20))
        self.run_frames(s, [{"seed_at": None, "done_at": 2}])
        root = os.path.join(s.shots_root, ls.CANDIDATES_DIR)
        recs = [os.path.join(dp, d) for dp, dn, _ in os.walk(root) for d in dn if d.endswith("_candidate")]
        self.assertEqual(len(recs), 1)
        with open(os.path.join(recs[0], "result.json")) as fh:
            self.assertIn("no ball left the rest spot", json.load(fh)["status"])
        self.assertTrue(os.path.isdir(os.path.join(recs[0], "raw")))
        shot_days = [d for d in os.listdir(s.shots_root) if d != ls.CANDIDATES_DIR]
        self.assertEqual(shot_days, [])

    def test_a_sent_shot_searches_the_next_ball_3_s_later(self):
        # owner 2026-12-04: Golfinator's ready comes after its ball animation,
        # then 2 s of search - search during the animation instead, from 3 s
        # after the shot (the golfer fetches and places a ball first)
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        good = {"status": "no spin: estimated (fast path)", "launch": {"speed_mps": 4.5, "launch_deg": 30.0,
                "direction_deg": 1.0}, "components": None, "track": None, "timing": {}}
        t0 = time.monotonic()
        self.run_frames(s, [{"seed_at": 0, "done_at": 3}], finish=lambda *a, **k: dict(good))
        self.assertEqual(s.state, ls.IDLE)
        self.assertEqual(ls.SEARCH_AFTER_SHOT_S, 3.0)
        self.assertGreaterEqual(s.search_at, t0 + 3.0)
        self.assertLess(s.search_at, time.monotonic() + 3.0 + 1e-6)

    def test_the_early_search_arms_without_the_simulator(self):
        from unittest import mock
        s = service(self.tmp, ls.IDLE)
        s.search_at = 100.0
        busy = dict(s.sim, ready=False)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=busy):
            s._poll_sim(now=99.9)
            self.assertEqual(s.state, ls.IDLE)
            s._poll_sim(now=100.0)
            self.assertEqual(s.state, ls.ARMED)
            self.assertTrue(s.early)
            s._poll_sim(now=100.2)          # the simulator still busy: the search goes on
            self.assertEqual(s.state, ls.ARMED)

    def test_ready_while_busy_waits_for_the_search_time(self):
        # "Schlag waehrend der Animation" (2026-12-05): the simulator accepts a
        # shot while its ball still moves - the next ball is searched 3 s after
        # our own shot as before, but then armed as a normal search: its impact
        # watch is live once the ball is found, without waiting for BallReady
        from unittest import mock
        s = service(self.tmp, ls.IDLE)
        s.search_at = 100.0
        busy = dict(s.sim, ready=True, ready_while_busy=True)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=busy):
            s._poll_sim(now=99.9)
            self.assertEqual(s.state, ls.IDLE)
            s._poll_sim(now=100.0)
            self.assertEqual(s.state, ls.ARMED)
            self.assertFalse(s.early)
            self.assertIsNone(s.search_at)

    def test_ready_while_busy_without_a_shot_of_ours_arms_at_once(self):
        from unittest import mock
        s = service(self.tmp, ls.IDLE)
        busy = dict(s.sim, ready=True, ready_while_busy=True)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=busy):
            s._poll_sim(now=5.0)
        self.assertEqual(s.state, ls.ARMED)
        self.assertFalse(s.early)

    def test_a_not_ready_simulator_still_idles_a_normal_search(self):
        from unittest import mock
        s = service(self.tmp, ls.ARMED)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=dict(s.sim, ready=False)):
            s._poll_sim(now=1.0)
        self.assertEqual(s.state, ls.IDLE)

    def test_an_early_ball_is_ready_for_the_player_only_with_the_simulator(self):
        from unittest import mock
        s = service(self.tmp, ls.ARMED)
        s.early = True
        s._on_rest_ball(s.ball, 10.5)
        s._on_prep(FakePrep(10.5))
        self.assertEqual(s.state, ls.READY)
        self.assertNotIn({"type": "ball_detected", "value": True}, self.sent)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=dict(s.sim, ready=True)):
            s._poll_sim(now=1.0)
        self.assertFalse(s.early)
        self.assertIn({"type": "ball_detected", "value": True}, self.sent)

    def test_no_impact_is_watched_before_the_simulator_is_ready(self):
        from unittest import mock
        s = service(self.tmp, ls.READY, labelled("pppgggggg" + "p" * 20))
        s.early = True
        s._impact_step()
        self.assertIsNone(s.tracking)
        # ready now: the frames from the busy time are skipped, not replayed
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=dict(s.sim, ready=True)):
            s._poll_sim(now=1.0)
        s._impact_step()
        self.assertIsNone(s.tracking)

    def test_a_scene_change_searches_the_ball_anew(self):
        # 2026-12-03, 27c: a crop full of circles (the ball picked up or put
        # down) ended the tracker unseeded; kept ready on the old spot, two
        # real putts were missed and one phantom sent
        s = service(self.tmp, ls.READY, labelled("pppgpppp" + "p" * 20))
        fin = self.run_frames(s, [{"seed_at": None, "done_at": 1,
                                   "ended": "scene changed (50 circles in a crop)"}])
        self.assertEqual(fin.call_count, 0)
        self.assertEqual(s.state, ls.ARMED)
        self.assertIsNone(s.last_shot)

    def test_the_shot_uses_the_newest_prep_before_the_candidate(self):
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        s.prep = FakePrep(9.8, rest=(0.01, 0.1, 0.46))
        self.run_frames(s, [{"seed_at": 0, "done_at": 3}])
        self.assertTrue(np.allclose(FakeTracker.made[0].rest, [0.01, 0.1, 0.46]))

    def _poll_with(self, s, **change):
        from unittest import mock
        new = dict(s.sim, **change)
        with mock.patch.object(ls.shot_mode, "read_shot_mode", return_value=new):
            s._poll_sim()

    def test_pattern_change_while_ready_rearms_and_drops_ready(self):
        s = service(self.tmp, ls.READY)
        s.ball = "old ball"
        self._poll_with(s, mode="short", club="SW")
        self.assertEqual(s.cams.calls, ["disarm", "arm"])
        self.assertEqual(s.state, ls.ARMED)
        self.assertNotEqual(s.ball, "old ball")
        self.assertEqual(s.info["pattern"], "short")
        self.assertEqual((s.mode, s.info["shot_mode"]["mode"]), ("short", "short"))

    def test_pattern_change_while_armed_rearms_directly(self):
        s = service(self.tmp, ls.ARMED)
        self._poll_with(s, mode="short", club="SW")
        self.assertEqual(s.cams.calls, ["disarm", "arm"])
        self.assertEqual(s.state, ls.ARMED)
        self.assertEqual((s.mode, s.info["pattern"]), ("short", "short"))

    def test_same_pattern_keeps_the_strobe_and_the_ball(self):
        s = service(self.tmp, ls.READY)
        self._poll_with(s, mode="short", club="SW")      # putt -> short: re-arm
        s.prep = FakePrep(9.5)
        s._enter(ls.READY)
        s.cams.calls[:] = []
        ball = s.ball
        self._poll_with(s, mode="short", club="GW")
        self.assertEqual(s.state, ls.READY)
        self.assertEqual(s.cams.calls, [])
        self.assertIs(s.ball, ball)
        self.assertEqual(s.mode, "short")
        self.assertEqual(s.info["shot_mode"]["mode"], "short")

    def test_full_and_short_share_a_pattern(self):
        s = service(self.tmp, ls.READY)
        self._poll_with(s, mode="short", club="SW")
        s.prep = FakePrep(9.5)
        s._enter(ls.READY)
        s.cams.calls[:] = []
        self._poll_with(s, mode="full", club="D")
        self.assertEqual((s.state, s.cams.calls, s.mode), (ls.READY, [], "full"))
        self.assertEqual(s.info["shot_mode"]["mode"], "full")

    def test_pattern_change_while_a_candidate_is_tracked_waits(self):
        # final review F1: re-arming now would reset the ball and lose the hit
        s = service(self.tmp, ls.READY)
        s.tracking = object()
        info = s.info
        self._poll_with(s, mode="short", club="SW")
        self.assertEqual((s.cams.calls, s.state, s.info), ([], ls.READY, info))
        self.assertIsNotNone(s.tracking)
        s.tracking = None                       # the shot ended unseeded
        self._poll_with(s, mode="short", club="SW")
        self.assertEqual(s.cams.calls, ["disarm", "arm"])
        self.assertEqual(s.info["pattern"], "short")

    def test_pattern_change_while_ready_early_announces_nothing(self):
        # final review F2: an early READY never told the player True, so the
        # re-arm must not tell False (nor blink the LED slow)
        from unittest import mock
        leds = []
        s = service(self.tmp, ls.READY)
        s.early = True
        with mock.patch.object(ls, "led", lambda m: leds.append(m)):
            self._poll_with(s, mode="short", club="SW", ready=True)
        self.assertEqual(s.cams.calls, ["disarm", "arm"])
        self.assertEqual(s.state, ls.ARMED)
        self.assertFalse(s.early)
        self.assertEqual(s.info["pattern"], "short")
        self.assertFalse([m for m in self.sent if m.get("type") == "ball_detected"], self.sent)
        self.assertNotIn("slow", leds)

    def test_caught_up_with_other_pattern_rearms(self):
        s = service(self.tmp, ls.ARMED)
        s.early = True
        self._poll_with(s, mode="short", club="SW", ready=True)
        self.assertFalse(s.early)
        self.assertEqual(s.cams.calls, ["disarm", "arm"])
        self.assertEqual((s.state, s.info["pattern"]), (ls.ARMED, "short"))

    def test_an_analysis_error_is_refused_and_recorded(self):
        # final review I6: an exception in the analysis never ends the service
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))

        def boom(*a, **k):
            raise RuntimeError("boom")
        self.run_frames(s, [{"seed_at": 0, "done_at": 3}], finish=boom)
        self.assertEqual(s.state, ls.ARMED)
        self.assertTrue(s.last_shot["status"].startswith("error: RuntimeError: boom"))
        self.assertTrue(os.path.isdir(s.last_shot["recording"]))

    def test_failed_send_is_marked(self):
        # final review I5: the live pill shows "nicht gesendet"
        from unittest import mock
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        res = {"status": "rolling: x", "track": type("T", (), {"model": "rolling"})(),
               "launch": {"speed_mps": 1.0, "launch_deg": 0.0, "direction_deg": 0.0},
               "components": None, "timing": {}}
        with mock.patch.object(ls, "send_request", return_value={"status": "ok", "gspro_code": None}):
            self.run_frames(s, [{"seed_at": 0, "done_at": 3}], finish=lambda *a, **k: dict(res))
        self.assertEqual(s.state, ls.IDLE)
        self.assertIs(s.last_shot["sent"], False)


class ReviewFixes(ServiceLogic):
    """Final whole-branch review 2026-12-03."""

    def test_a_nudged_ball_is_searched_anew(self):
        # C1: the ball nudged 1 cm at address - the spot stays "gone", no seed,
        # and RestWatch still sees an object there: without a rule the service
        # stayed READY and blind. Live now does what the replay does: the spot
        # empty REARM_S after an unseeded candidate -> rest search anew.
        s = service(self.tmp, ls.READY, labelled("ppp" + "g" * 150))
        fin = self.run_frames(s, [{"seed_at": None, "done_at": 2}])
        self.assertEqual(fin.call_count, 0)
        self.assertEqual(s.state, ls.ARMED)
        self.assertIsNone(s.last_shot)

    def test_the_rearm_rule_is_the_replays(self):
        from sp1_vision import live_detect, live_replay
        self.assertEqual(live_replay.REARM_S, live_detect.REARM_S)

    def test_an_error_in_a_period_ends_the_candidate_not_the_service(self):
        # I2: a corrupt frame (imdecode None) raised out of run()
        s = service(self.tmp, ls.READY, labelled("pppgpppp" + "p" * 20))
        fin = self.run_frames(s, [{"seed_at": None, "done_at": 50, "raise_at": 1}])
        self.assertEqual(fin.call_count, 0)
        self.assertIsNone(s.tracking)
        self.assertEqual(s.state, ls.READY)

    def test_an_error_after_seeding_finishes_what_was_tracked(self):
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        fin = self.run_frames(s, [{"seed_at": 0, "done_at": 50, "raise_at": 3}])
        self.assertEqual(fin.call_count, 1)
        self.assertTrue(s.last_shot["status"].startswith("rejected"))
        self.assertTrue(FakeTracker.made[0].ended_by.startswith("error"))

    def test_a_broken_cone_pool_restarts_the_service_after_the_shot(self):
        # I2: a dead worker pool stays dead; it is not re-forked with the
        # cameras open (I1) - the service exits after recording, systemd
        # restarts it clean
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        s.cone_pool = type("P", (), {"_broken": "a worker died"})()
        with self.assertRaises(SystemExit):
            self.run_frames(s, [{"seed_at": 0, "done_at": 3}])
        self.assertTrue(os.path.isdir(s.last_shot["recording"]))

    def test_an_unrefined_first_prep_searches_the_ball_again(self):
        # I3: the fast path never sends on the coarse rest; and asking again
        # with the same pending ball (acc9 chips) blocked for good on a spot
        # that never refines - every new rest ball was ignored meanwhile
        s = service(self.tmp, ls.ARMED)
        s._on_rest_ball(s.ball, 10.5)
        p = FakePrep(10.5)
        p.rest_refined = False
        s._on_prep(p)
        self.assertEqual(s.state, ls.ARMED)
        self.assertIsNone(s.prep)
        self.assertIsNone(s.pending_ball)
        self.assertEqual(len(s.pool.jobs), 1)          # not asked again
        s._on_rest_ball(s.ball, 11.0)                  # the next stable sample
        s._on_prep(FakePrep(11.0))
        self.assertEqual(s.state, ls.READY)

    def test_a_refresh_refines_the_rest_anew(self):
        # acc11 (2026-12-04): a refresh that kept the first prep's rest put
        # putts 0.5-1.2 deg off the reference - its depth noise (0.3-1.1 mm
        # between refinements) is independent of the reference's, which
        # refines from the frames just before the hit; a fresh rest shares
        # them. So every prep refines its own rest from its own frames.
        s = service(self.tmp, ls.READY)
        s.next_prep = 0.0
        s._prep_step(1.0)
        (fn, args), = s.pool.jobs
        self.assertIs(fn, ls._w_prepare)
        self.assertEqual(len(args), 3)

    def test_an_unrefined_refresh_keeps_the_refined_prep(self):
        s = service(self.tmp, ls.READY)
        good = s.prep
        p = FakePrep(10.5)
        p.rest_refined = False
        s._on_prep(p)
        self.assertIs(s.prep, good)
        self.assertEqual(s.state, ls.READY)

    def test_a_failed_first_prep_searches_the_ball_again(self):
        # I4: pending_ball stayed set and every new rest ball was ignored
        s = service(self.tmp, ls.ARMED)
        s._on_rest_ball(s.ball, 10.5)

        def fail():
            raise RuntimeError("prep failed")
        s.prep_job = type("J", (), {"ready": lambda self: True, "get": lambda self: fail()})()
        s._prep_step(0.0)
        self.assertIsNone(s.pending_ball)
        self.assertEqual(s.state, ls.ARMED)

    def test_seeding_does_not_wait_for_the_link(self):
        # I6: ball_detected (socket, up to 2 s) and the LED (sudo subprocess)
        # ran inline at the start of the flight
        import time
        from concurrent.futures import ThreadPoolExecutor
        from unittest import mock
        s = service(self.tmp, ls.READY)
        s.io = ThreadPoolExecutor(1)

        def slow(path, msg, timeout_s=8.0):
            time.sleep(0.5)
            self.sent.append(msg)
            return {"status": "ok"}
        with mock.patch.object(ls, "send_request", slow):
            t0 = time.monotonic()
            s._event("impact")
            took = time.monotonic() - t0
            s.io.shutdown(wait=True)
        self.assertEqual(s.state, ls.ANALYSING)
        self.assertLess(took, 0.2)
        self.assertIn({"type": "ball_detected", "value": False}, self.sent)

    def test_the_strobe_is_disarmed_after_the_send(self):
        # I6: disarm's serial round trips ran before the fit and the send
        from unittest import mock
        s = service(self.tmp, ls.READY, labelled("pppggggggggggggggggg" + "p" * 20))
        log = s.cams.log = []
        good = {"status": "no spin: estimated (fast path)", "launch": {"speed_mps": 4.5, "launch_deg": 30.0,
                "direction_deg": 1.0}, "components": None, "track": None, "timing": {}}
        with mock.patch.object(ls, "send_request",
                               lambda path, msg, timeout_s=8.0: log.append(msg["type"]) or
                               {"status": "ok", "gspro_code": 200}):
            self.run_frames(s, [{"seed_at": 0, "done_at": 3}], finish=lambda *a, **k: dict(good))
        self.assertLess(log.index("shot"), log.index("disarm"))

    def test_track_step_reports_no_work_when_caught_up(self):
        # M1: run() spun without a pause while the tracker had caught up
        from unittest import mock
        s = service(self.tmp, ls.READY, labelled("pppggggg"))
        make = lambda *a: FakeTracker(*a, seed_at=None, done_at=999)  # noqa: E731
        with mock.patch.object(ls.fast_track, "Tracker", make):
            s._impact_step()
            self.assertGreater(s._track_step(), 0)
            self.assertEqual(s._track_step(), 0)

    def test_a_lagging_tracker_is_not_stopped_while_frames_arrive(self):
        # M2: the watchdog counted from the start (cap + 1 s): a putt still
        # working off its backlog lost its last periods as "frames stalled"
        import time
        from unittest import mock
        s = service(self.tmp, ls.READY, labelled("pppggggg"))
        make = lambda *a: FakeTracker(*a, seed_at=0, done_at=999)  # noqa: E731
        now = [time.monotonic()]
        with mock.patch.object(ls.fast_track, "Tracker", make), \
                mock.patch.object(ls.time, "monotonic", lambda: now[0]):
            s._impact_step()
            s._track_step()
            tr = FakeTracker.made[0]
            for j in range(5):                       # 5 s on, frames still coming
                now[0] += 1.0
                t = s.ring.got[1][-1][0] + 0.01
                s.ring.got[1].append((t, np.frombuffer(b"g", np.uint8)))
                s.ring.got[2].append((t + 0.001, np.frombuffer(b"g", np.uint8)))
                s._track_step()
                self.assertNotEqual(tr.state, "done")
            now[0] += ls.TRACK_STALL_S + 0.1         # then nothing new
            s._track_step()
        self.assertEqual(tr.ended_by, "frames stalled")


class ConePool(unittest.TestCase):
    def test_the_cone_workers_are_started_at_once(self):
        # I1: ProcessPoolExecutor forks at its first submit - the first
        # accepted circle of the first shot, with the cameras streaming; the
        # workers then held the V4L2 fds and buffers for good
        import multiprocessing
        ctx = multiprocessing.get_context("spawn" if os.name == "nt" else "fork")
        pool = ls.start_cone_pool(ctx, 2)
        try:
            self.assertEqual(len(pool._processes), 2)
        finally:
            pool.shutdown()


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


class RestSampleCadence(unittest.TestCase):
    """2026-12-05: "ready" took up to 5 s after the ball was placed (three
    still rest samples at most every 0.5 s, each 0.3-1.2 s, then the prep).
    While searching the samples come every REST_SEARCH_SAMPLE_S; once ready
    every REST_SAMPLE_S (no extra load when the hit comes)."""

    def step(self, state):
        s = service(tempfile.mkdtemp(), state)
        s.rest_job, s.next_sample = None, 0.0
        s._rest_step(100.0)
        self.assertEqual(len(s.pool.jobs), 1)
        return s.next_sample - 100.0

    def test_searching_samples_every_quarter_second(self):
        self.assertAlmostEqual(self.step(ls.ARMED), ls.REST_SEARCH_SAMPLE_S)
        self.assertEqual(ls.REST_SEARCH_SAMPLE_S, 0.25)

    def test_ready_samples_every_half_second(self):
        self.assertAlmostEqual(self.step(ls.READY), ls.REST_SAMPLE_S)
        self.assertEqual(ls.REST_SAMPLE_S, 0.5)
