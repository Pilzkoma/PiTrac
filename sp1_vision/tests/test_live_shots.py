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


if __name__ == "__main__":
    unittest.main()
