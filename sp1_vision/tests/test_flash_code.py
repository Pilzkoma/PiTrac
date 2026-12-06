"""flash_code: gap bands per club group, coded flash train, window checks."""

import unittest

from sp1_vision import flash_code as fc


class ClubGroup(unittest.TestCase):
    def test_woods_hybrids_driver(self):
        for c in ("DR", "W3", "W5", "H4", "h4"):
            self.assertEqual(fc.club_group(c), "driver")

    def test_irons(self):
        for c in ("I3", "I7", "I9"):
            self.assertEqual(fc.club_group(c), "irons")

    def test_unknown_and_odd_codes_are_wedges(self):
        for c in ("PW", "GW", "SW", "LW", "", None, "XX", "PT"):
            self.assertEqual(fc.club_group(c), "wedges")

    def test_numbers_and_padded_codes_do_not_raise_or_misread(self):
        self.assertEqual(fc.club_group(5), "wedges")
        self.assertEqual(fc.club_group(" dr"), "driver")
        self.assertEqual(fc.club_group(" i7 "), "irons")


class Code(unittest.TestCase):
    def test_every_band_code_is_valid(self):
        for name, band in fc.GAP_BANDS_MS.items():
            g = fc.make_code(band)
            self.assertLessEqual(len(g), 64)                       # firmware MAX_INTERVALS
            self.assertGreaterEqual(sum(g), 40.0)                  # >= 2 x the longest flight in view
            self.assertTrue(all(band[0] - 1e-9 <= x <= band[1] + 1e-9 for x in g))
            levels = sorted(set(round(x, 6) for x in g))
            self.assertTrue(all(b / a >= 1.10 - 1e-9 for a, b in zip(levels, levels[1:])))
            self.assertTrue(fc.windows_distinct(g), name)

    def test_a_merged_gap_is_longer_than_any_single_gap(self):
        for band in fc.GAP_BANDS_MS.values():
            self.assertTrue(fc.merge_detectable(band))

    def test_windows_distinct_is_scale_free(self):
        self.assertFalse(fc.windows_distinct([1.0, 1.1, 1.0, 1.1, 1.0, 1.1] * 2))
        self.assertFalse(fc.windows_distinct([0.8, 0.8, 0.8, 0.8, 1.0, 1.0, 1.0, 1.0]))   # same up to scale

    def test_same_seed_same_code(self):
        self.assertEqual(fc.make_code((1.4, 1.7), 3), fc.make_code((1.4, 1.7), 3))


if __name__ == "__main__":
    unittest.main()
