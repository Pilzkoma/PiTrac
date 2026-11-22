"""shot_times: frames on the trigger grid at their flash centre."""
import json
import os
import tempfile
import unittest

from sp1_vision import shot_times, strobe_shot


class ShotTimesTest(unittest.TestCase):
    def test_offset_flash_times_are_one_ms_apart(self):
        info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)
        f1, f2 = shot_times.flash_times_s(info)
        self.assertAlmostEqual(f1, 0.00095, places=9)
        self.assertAlmostEqual(f2 - f1, 0.0010, places=9)
        self.assertAlmostEqual(shot_times.frame_time_s(3, 2, info, 0.010), 0.03195, places=9)
        self.assertAlmostEqual(shot_times.frame_time_s(3, 1, info, 0.010), 0.03095, places=9)

    def test_no_trigger_json_is_simultaneous(self):
        f1, f2 = shot_times.flash_times_s(None)
        self.assertEqual(f1, f2)
        self.assertAlmostEqual(f1, 0.00095, places=9)

    def test_load_trigger_info(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNone(shot_times.load_trigger_info(d))
            info = strobe_shot.trigger_info(10, 900, 100, 5, 0)
            with open(os.path.join(d, "trigger.json"), "w") as f:
                json.dump(info, f)
            self.assertEqual(shot_times.load_trigger_info(d), info)

    def test_usb_pairs_snap_to_the_grid(self):
        a1 = [0, 0.008, 0.020, 0.028, 0.040]
        a2 = [t + 0.001 for t in a1]
        self.assertEqual(shot_times.period_grid(a1, a2),
                         [(k, k, k) for k in range(5)])

    def test_a_dropped_cam2_frame_leaves_its_period_unpaired(self):
        a1 = [0, 0.008, 0.020, 0.028, 0.040]
        a2 = [0.001, 0.009, 0.021, 0.041]
        self.assertEqual(shot_times.period_grid(a1, a2),
                         [(0, 0, 0), (1, 1, 1), (2, 2, 2), (3, 3, None), (4, 4, 3)])

    def test_a_dropped_cam1_frame(self):
        a1 = [0, 0.008, 0.028, 0.040]
        a2 = [0.001, 0.009, 0.021, 0.029, 0.041]
        self.assertEqual(shot_times.period_grid(a1, a2),
                         [(0, 0, 0), (1, 1, 1), (2, None, 2), (3, 2, 3), (4, 3, 4)])


if __name__ == "__main__":
    unittest.main()
