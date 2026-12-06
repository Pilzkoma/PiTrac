"""flash_patterns: which flash pattern a shot mode gets, its Teensy lines and record."""

import unittest

from sp1_vision import flash_patterns as fp


class PatternFor(unittest.TestCase):
    def test_putt_is_sync_trigger(self):
        p = fp.pattern_for({"mode": "putt", "club": "PT"})
        self.assertEqual((p.name, p.trigger, p.exposure_units), ("putt", True, 5))

    def test_short_is_offset_trigger(self):
        self.assertEqual(fp.pattern_for({"mode": "short", "club": "SW"}).name, "short")

    def test_full_is_offset_while_live_train_is_off(self):
        self.assertEqual(fp.pattern_for({"mode": "full", "club": "DR"}, live=True).name, "short")

    def test_full_offline_is_the_train_by_club(self):
        p = fp.pattern_for({"mode": "full", "club": "I7"}, live=False)
        self.assertEqual((p.name, p.group, p.trigger, p.exposure_units), ("full", "irons", False, 80))
        self.assertTrue(all(1.0 - 1e-9 <= g <= 1.6 + 1e-9 for g in p.gaps_ms))

    def test_unknown_mode_is_gated_like_full(self):
        self.assertEqual(fp.pattern_for({"mode": "chip", "club": "DR"}, live=True).name, "short")
        self.assertEqual(fp.pattern_for({"mode": "chip", "club": "DR"}, live=False).name, "full")

    def test_missing_mode_is_full(self):
        self.assertEqual(fp.pattern_for({}, live=False).name, "full")

    def test_same_group_same_key(self):
        a = fp.pattern_for({"mode": "full", "club": "W3"}, live=False)
        b = fp.pattern_for({"mode": "full", "club": "DR"}, live=False)
        self.assertEqual(a.key(), b.key())

    def test_live_reads_the_module_switch_at_call_time(self):
        old = fp.FULL_TRAIN_LIVE
        fp.FULL_TRAIN_LIVE = True
        try:
            self.assertEqual(fp.pattern_for({"mode": "full", "club": "DR"}).name, "full")
        finally:
            fp.FULL_TRAIN_LIVE = old

    def test_throw_key_differs_from_every_full_group(self):
        t = fp.throw_pattern()
        self.assertEqual((t.name, t.trigger, t.exposure_units), ("throw", False, 80))
        for club in ("DR", "I7", "SW"):
            self.assertNotEqual(t.key(), fp.pattern_for({"mode": "full", "club": club}, live=False).key())


class TeensyLines(unittest.TestCase):
    def test_putt(self):
        self.assertEqual(fp.teensy_lines(fp.pattern_for({"mode": "putt"})),
                         ["SEQ,0:E1,0:E2,900:F100", "SEQ_RUN,10000,0"])

    def test_short(self):
        self.assertEqual(fp.teensy_lines(fp.pattern_for({"mode": "short"})),
                         ["SEQ,0:E1,900:F100,1000:E2,1900:F100", "SEQ_RUN,10000,0"])

    def test_full_train_off_times_are_gap_minus_pulse(self):
        p = fp.pattern_for({"mode": "full", "club": "SW"}, live=False)
        lines = fp.teensy_lines(p, max_ms=5000)
        offs = [float(x) for x in lines[0].split(",")[1:]]
        self.assertEqual(lines[0].split(",")[0], "PULSES_FAST")
        for off, gap in zip(offs, p.gaps_ms):
            self.assertAlmostEqual(off, gap - 0.030, places=3)
        self.assertEqual(lines[1:], ["ON_BITS,1", "BAUD,33333", "MODE,FAST", "RUN,5000"])


class Record(unittest.TestCase):
    def test_putt_record_has_both_flashes_at_900(self):
        r = fp.record(fp.pattern_for({"mode": "putt"}), {"mode": "putt"})
        self.assertEqual((r["pattern"], r["cam_flash_us"], r["offset_us"]), ("putt", {"1": 900, "2": 900}, 0))

    def test_short_record_matches_trigger_info_keys(self):
        r = fp.record(fp.pattern_for({"mode": "short"}), {"mode": "short"})
        for k in ("period_us", "delay_us", "pulse_us", "exposure_units", "offset_us",
                  "cam_edge_us", "cam_flash_us", "gain", "shot_mode", "pattern", "group"):
            self.assertIn(k, r)
        self.assertEqual((r["cam_edge_us"], r["cam_flash_us"], r["offset_us"]),
                         ({"1": 0, "2": 1000}, {"1": 900, "2": 1900}, 1000))

    def test_full_record_has_the_train(self):
        p = fp.pattern_for({"mode": "full", "club": "DR"}, live=False)
        r = fp.record(p, {})
        self.assertEqual((r["pattern"], r["group"], r["pulse_us"], r["exposure_units"]), ("full", "driver", 30, 80))
        self.assertEqual(r["gaps_ms"], p.gaps_ms)
        self.assertTrue(r["free_running"])


if __name__ == "__main__":
    unittest.main()
