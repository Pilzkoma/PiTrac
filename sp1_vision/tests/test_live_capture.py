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


class FrameTime(unittest.TestCase):
    """final review I3: frames are stamped with the kernel's buffer time
    (CAP_PROP_POS_MSEC, CLOCK_MONOTONIC, 2026-12-01: ~8 ms before the read),
    so a slow Python read does not shift them; implausible stamps fall back."""

    def test_kernel_stamp_is_used(self):
        self.assertAlmostEqual(live_capture.frame_time(99992.0, 100.0), 99.992)

    def test_missing_or_foreign_stamp_falls_back(self):
        self.assertEqual(live_capture.frame_time(0.0, 100.0), 100.0)
        self.assertEqual(live_capture.frame_time(-1.0, 100.0), 100.0)
        self.assertEqual(live_capture.frame_time(1.7e12, 100.0), 100.0)     # wall clock
        self.assertEqual(live_capture.frame_time(98000.0, 100.0), 100.0)    # 2 s old: not this frame


class OpenTurnsTriggerModeOff(unittest.TestCase):
    """final review I1: a service killed in trigger mode leaves the cameras
    waiting for edges; open() turns trigger mode off before the warm-up reads."""

    def test_trigger_off_before_open(self):
        from unittest import mock
        from sp1_vision import strobe_capture as sc
        calls = []
        cams = live_capture.LiveCameras(live_capture.RingBuffer())
        fake_caps = {}
        with mock.patch.object(sc, "release_dashboard", lambda: calls.append("release")), \
                mock.patch.object(sc, "Teensy", lambda path: mock.MagicMock()), \
\
                mock.patch.object(live_capture, "_all_trigger_off",
                                  lambda: calls.append("trigger_off")), \
                mock.patch.object(sc, "open_cameras", lambda: calls.append("open") or fake_caps), \
                mock.patch.object(sc, "set_gamma", lambda *a: None), \
                mock.patch.object(sc, "set_trigger_mode", lambda caps, on: calls.append("trigger_%s" % on)), \
                mock.patch("sp1_vision.calibration_capture.set_manual_exposure", lambda *a: None):
            cams.open()
        self.assertLess(calls.index("trigger_off"), calls.index("open"))
        cams._stop.set()


class ArmSetsPattern(unittest.TestCase):
    """Task 4 (flash patterns plan 1): arm(mode_state) picks the pattern, switches
    the cameras between trigger mode (0.5 ms) and free-running (8 ms) only when
    needed, and opens the ring after the last switch."""

    def setUp(self):
        from unittest import mock
        from sp1_vision import strobe_capture as sc
        self.log = []
        self.switch_state = []     # (_accept_from, monotonic) at each camera call
        log = self.log

        class FakeTeensy(object):
            def cmd(self, line, expect=None):
                log.append(("teensy", line))

            def feed(self):
                pass

        self.cams = live_capture.LiveCameras(live_capture.RingBuffer())
        self.cams.caps = {1: (None, "/dev/v1"), 2: (None, "/dev/v2")}
        self.cams.teensy = FakeTeensy()
        self.cams._trigger_on = True
        self.cams._exposure_units = live_capture.EXPOSURE_UNITS
        patches = [
            mock.patch.object(sc, "set_trigger_mode", self._fake_trigger_mode),
            mock.patch("sp1_vision.calibration_capture.set_manual_exposure",
                       self._fake_exposure),
        ]
        for pt in patches:
            pt.start()
            self.addCleanup(pt.stop)
        self.addCleanup(self.cams.disarm)

    def _note_switch(self):
        self.switch_state.append((self.cams._accept_from, time.monotonic()))

    def _fake_trigger_mode(self, caps, on):
        self._note_switch()
        self.log.append(("trigger_mode", on))

    def _fake_exposure(self, dev, units):
        self._note_switch()
        if getattr(self, "exposure_error", None):
            raise self.exposure_error
        self.log.append(("exposure", dev, units))

    def teensy_lines(self):
        return [x[1] for x in self.log if x[0] == "teensy"]

    def test_putt_arms_sync_seq(self):
        from sp1_vision import flash_patterns
        self.cams.arm({"mode": "putt"})
        want = flash_patterns.teensy_lines(flash_patterns.pattern_for({"mode": "putt"}))
        self.assertEqual(self.teensy_lines(), ["KEEP,%d" % live_capture.KEEPALIVE_MS] + want)
        self.assertEqual([x for x in self.log if x[0] != "teensy"], [])   # no switch needed
        self.assertTrue(self.cams.armed)
        self.assertEqual(self.cams.pattern.name, "putt")

    def test_short_arms_offset_seq(self):
        from sp1_vision import flash_patterns
        self.cams.arm({"mode": "short"})
        want = flash_patterns.teensy_lines(flash_patterns.pattern_for({"mode": "short"}))
        self.assertEqual(self.teensy_lines(), ["KEEP,%d" % live_capture.KEEPALIVE_MS] + want)
        self.assertEqual(self.cams.pattern.name, "short")

    def test_no_mode_state_still_arms(self):
        info = self.cams.arm(None)
        self.assertEqual(info["pattern"], "short")      # FULL_TRAIN_LIVE is off
        self.assertEqual(self.cams.pattern.name, "short")

    def test_record_names_the_pattern(self):
        info = self.cams.arm({"mode": "putt"})
        self.assertEqual(info["pattern"], "putt")
        self.assertEqual(info["shot_mode"], {"mode": "putt"})

    def test_pattern_none_before_arm(self):
        self.assertIsNone(self.cams.pattern)

    def test_full_then_putt_restores_trigger_and_exposure(self):
        from unittest import mock
        from sp1_vision import flash_patterns as fp
        with mock.patch.object(fp, "FULL_TRAIN_LIVE", True):
            self.cams.arm({"mode": "full", "club": "DR"})
        self.assertEqual(self.cams.pattern.name, "full")
        self.assertFalse(self.cams._trigger_on)
        log = self.log
        i_dis = log.index(("teensy", "TRIG_DISARM"))
        i_mode = log.index(("trigger_mode", False))
        i_exp = log.index(("exposure", "/dev/v1", fp.EXPOSURE_FULL))
        i_run = [k for k, x in enumerate(log) if x[0] == "teensy" and x[1].startswith("RUN")][0]
        self.assertLess(i_dis, i_mode)
        self.assertLess(i_mode, i_exp)
        self.assertLess(i_exp, i_run)
        self.assertIn(("exposure", "/dev/v2", fp.EXPOSURE_FULL), log)

        self.cams.disarm()
        del log[:]
        del self.switch_state[:]
        self.cams.arm({"mode": "putt"})
        i_arm = log.index(("teensy", "TRIG_ARM"))
        i_mode = log.index(("trigger_mode", True))
        i_exp = log.index(("exposure", "/dev/v1", fp.EXPOSURE_TRIGGER))
        self.assertIn(("exposure", "/dev/v2", fp.EXPOSURE_TRIGGER), log)
        i_seq = [k for k, x in enumerate(log) if x[0] == "teensy" and x[1].startswith("SEQ")][0]
        self.assertLess(i_arm, i_mode)
        self.assertLess(i_mode, i_exp)
        self.assertLess(i_exp, i_seq)
        self.assertTrue(self.cams._trigger_on)
        self.assertEqual(self.cams._exposure_units, fp.EXPOSURE_TRIGGER)
        # frames of the old state must never enter the ring: closed during every
        # switch call, opened ARM_SETTLE_S after the last one
        self.assertTrue(self.switch_state)
        for accept, _ in self.switch_state:
            self.assertEqual(accept, float("inf"))
        last = max(t for _, t in self.switch_state)
        self.assertGreaterEqual(self.cams._accept_from, last + live_capture.ARM_SETTLE_S)

    def test_failed_switch_leaves_no_feeder(self):
        from unittest import mock
        from sp1_vision import flash_patterns as fp
        self.exposure_error = RuntimeError("write failed")
        with mock.patch.object(fp, "FULL_TRAIN_LIVE", True):
            with self.assertRaises(RuntimeError):
                self.cams.arm({"mode": "full", "club": "DR"})
        self.assertFalse(self.cams._feeding.is_set())
        self.assertIsNone(self.cams._feeder)
        self.assertFalse(self.cams.armed)
        self.assertNotIn("KEEP,%d" % live_capture.KEEPALIVE_MS, self.teensy_lines())

    def test_back_to_back_arms_leave_one_feeder(self):
        olds = []
        for _ in range(6):
            self.cams.arm({"mode": "putt"})
            olds.append(self.cams._feeder)
            self.cams.disarm()
        self.cams.arm({"mode": "putt"})
        olds.append(self.cams._feeder)
        for th in olds[:-1]:
            th.join(timeout=live_capture.FEED_S + 2.0)
            self.assertFalse(th.is_alive())
        self.assertTrue(olds[-1].is_alive())
        self.assertEqual(sum(1 for th in olds if th.is_alive()), 1)

    def test_same_state_does_not_switch_again(self):
        self.cams.arm({"mode": "putt"})
        self.cams.disarm()
        del self.log[:]
        self.cams.arm({"mode": "short"})
        self.assertEqual([x for x in self.log if x[0] != "teensy"], [])
        self.assertNotIn("TRIG_ARM", self.teensy_lines())


if __name__ == "__main__":
    unittest.main()
