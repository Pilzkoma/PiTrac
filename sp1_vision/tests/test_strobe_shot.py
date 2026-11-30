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
