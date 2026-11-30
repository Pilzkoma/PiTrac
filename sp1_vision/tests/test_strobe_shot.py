"""strobe_shot: the Teensy lines that start a triggered recording."""

import unittest

from sp1_vision import strobe_shot as ss


class TriggerRunCommands(unittest.TestCase):
    def test_without_offset_trig_run_as_before(self):
        self.assertEqual(ss.trigger_run_commands(10.0, 900, 100, 17000, None),
                         ["TRIG_RUN,10000,900,100,17000"])

    def test_with_offset_each_camera_its_own_edge_and_flash(self):
        self.assertEqual(ss.trigger_run_commands(10.0, 900, 100, 17000, 1000),
                         ["SEQ,0:E1,900:F100,1000:E2,1900:F100", "SEQ_RUN,10000,17000"])


    def test_max_ms_zero_runs_until_stop_or_keepalive(self):
        # firmware v0.5: max_ms 0 = no cap (only with KEEP on)
        self.assertEqual(ss.trigger_run_commands(10.0, 900, 100, 0, 1000)[-1], "SEQ_RUN,10000,0")


class TeensyFeed(unittest.TestCase):
    """Teensy.feed writes the keepalive line K without waiting for a reply,
    and never in the middle of a cmd (one serial line at a time)."""

    class FakeSerial:
        def __init__(self):
            import threading
            self.written = []
            self.release = threading.Event()

        def write(self, b):
            self.written.append(b)

        def readline(self):
            self.release.wait(2)
            return b"OK\r\n"

    def _teensy(self):
        from sp1_vision import strobe_capture as sc
        t = sc.Teensy.__new__(sc.Teensy)
        t.ser = self.FakeSerial()
        t._init_lock()
        return t

    def test_feed_writes_k_and_reads_nothing(self):
        t = self._teensy()
        t.feed()
        self.assertEqual(t.ser.written, [b"K\n"])

    def test_feed_waits_for_a_running_cmd(self):
        import threading
        import time
        t = self._teensy()
        th = threading.Thread(target=t.cmd, args=("STATUS", None))
        th.start()
        time.sleep(0.05)
        fd = threading.Thread(target=t.feed)
        fd.start()
        time.sleep(0.05)
        self.assertEqual(t.ser.written, [b"STATUS\n"])     # K not yet: cmd holds the line
        t.ser.release.set()
        th.join(1)
        fd.join(1)
        self.assertEqual(t.ser.written, [b"STATUS\n", b"K\n"])


class TriggerInfo(unittest.TestCase):
    def test_records_what_part_4_needs_for_frame_times(self):
        info = ss.trigger_info(10.0, 900, 100, 5, 1000)
        info.pop("shot_mode")             # ShotModeRecorded below
        self.assertEqual(info, {"period_us": 10000, "delay_us": 900, "pulse_us": 100,
                                "exposure_units": 5, "offset_us": 1000,
                                "cam_edge_us": {"1": 0, "2": 1000},
                                "cam_flash_us": {"1": 900, "2": 1900},
                                "gain": 50})

    def test_no_offset_means_both_cameras_on_one_edge(self):
        info = ss.trigger_info(10.0, 900, 100, 5, None)
        self.assertEqual(info["cam_edge_us"], {"1": 0, "2": 0})
        self.assertEqual(info["cam_flash_us"], {"1": 900, "2": 900})

    def test_records_the_fixed_gain(self):
        # 2026-11-28: the cameras run at their power-on state with a fixed
        # V4L2 gain, never on auto; trigger.json says which gain
        info = ss.trigger_info(10.0, 900, 100, 5, None)
        self.assertEqual(info["gain"], ss.FIXED_GAIN)
        self.assertNotIn("settle_on_auto", info)


class ShotModeRecorded(unittest.TestCase):
    def test_records_the_shot_mode(self):
        # docs/superpowers/specs/2026-11-29-shot-mode-design.md: each recording
        # keeps the mode the simulator's player information gave
        from unittest import mock
        with mock.patch.object(ss.shot_mode, "read_shot_mode", return_value={"mode": "short"}):
            self.assertEqual(ss.trigger_info(10.0, 900, 100, 5, None)["shot_mode"], {"mode": "short"})

    def test_the_mode_taken_before_the_recording_is_the_one_recorded(self):
        # final review I3: trigger.json is written after the recording window; by then the
        # simulator may have moved on, so main reads the mode before it starts and passes it
        from unittest import mock
        with mock.patch.object(ss.shot_mode, "read_shot_mode", return_value={"mode": "full"}):
            info = ss.trigger_info(10.0, 900, 100, 5, None, shot_mode_state={"mode": "putt"})
        self.assertEqual(info["shot_mode"], {"mode": "putt"})


class ParseArgs(unittest.TestCase):
    def test_there_is_no_auto_pass_to_skip_any_more(self):
        # --no-settle (da10989) is gone with the auto pass itself
        with self.assertRaises(SystemExit):
            ss.parse_args(["--out", "x", "--no-settle"])

    def test_exposure_default_still_depends_on_trigger(self):
        self.assertEqual(ss.parse_args(["--out", "x", "--trigger"]).exposure, 5)
        self.assertEqual(ss.parse_args(["--out", "x"]).exposure, 80)


if __name__ == "__main__":
    unittest.main()
