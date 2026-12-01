"""live_capture.RingBuffer: the last RING_S of raw frames per camera, never
blocking the capture threads (live shots design 2026-11-30)."""

import threading
import time
import unittest

from sp1_vision import live_capture


class Ring(unittest.TestCase):
    def test_ring_drops_old_frames(self):
        r = live_capture.RingBuffer(seconds=3.0)
        for k in range(400):
            r.append(1, k * 0.01, b"x")
        frames = r.window(1, 0.0, 10.0)
        self.assertGreaterEqual(frames[0][0], 3.99 - 3.0 - 1e-9)
        self.assertAlmostEqual(r.newest(1), 3.99)
        self.assertIsNone(r.newest(2))

    def test_window_bounds_and_copy(self):
        r = live_capture.RingBuffer()
        for k in range(10):
            r.append(1, k * 0.01, k)
        w = r.window(1, 0.02, 0.05)
        self.assertEqual([b for _, b in w], [2, 3, 4])      # t0 <= t < t1
        r.append(1, 0.10, 10)
        self.assertEqual([b for _, b in w], [2, 3, 4])

    def test_window_copy_does_not_block_append(self):
        r = live_capture.RingBuffer(seconds=3.0)
        for k in range(300):
            r.append(1, k * 0.01, b"x" * 50000)
        stop = threading.Event()
        worst = [0.0]

        def writer():
            for k in range(300, 1300):
                t0 = time.perf_counter()
                r.append(1, k * 0.01, b"y")
                worst[0] = max(worst[0], time.perf_counter() - t0)

        def reader():
            while not stop.is_set():
                r.window(1, 0.0, 1e9)

        th = threading.Thread(target=reader)
        th.start()
        writer()
        stop.set()
        th.join(2)
        self.assertAlmostEqual(r.newest(1), 12.99)
        self.assertLess(worst[0], 0.05)

    def test_wait_until(self):
        r = live_capture.RingBuffer()
        r.append(1, 1.0, b"")
        self.assertFalse(r.wait_until(1.0, timeout=0.05))   # cam2 has nothing
        threading.Timer(0.05, lambda: r.append(2, 1.01, b"")).start()
        self.assertTrue(r.wait_until(1.0, timeout=1.0))

    def test_as_got_shape(self):
        r = live_capture.RingBuffer()
        for k in range(5):
            r.append(1, k * 0.01, b"a")
            r.append(2, k * 0.01 + 0.001, b"b")
        got = r.as_got(0.0, 0.03)
        self.assertEqual(sorted(got), [1, 2])
        self.assertEqual(len(got[1]), 3)
        self.assertEqual(got[2][0], (0.001, b"b"))


if __name__ == "__main__":
    unittest.main()
