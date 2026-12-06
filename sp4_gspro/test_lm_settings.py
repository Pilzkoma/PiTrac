#!/usr/bin/env python3
"""Tests for lm_settings, the launch monitor's own settings file
(docs/superpowers/specs/2026-12-05-shots-during-animation-design.md).

    cd sp4_gspro && python -m unittest test_lm_settings
"""

import json
import os
import tempfile
import unittest

import lm_settings


class Settings(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "jetsonlm", "settings.json")

    def write_raw(self, text):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, "w") as fh:
            fh.write(text)

    def test_missing_file_is_the_defaults(self):
        self.assertEqual(lm_settings.read_settings(self.path), {"shots_during_animation": False})

    def test_garbled_or_wrong_type_is_the_default(self):
        self.write_raw('{"shots_during_animation": tr')
        self.assertFalse(lm_settings.read_settings(self.path)["shots_during_animation"])
        self.write_raw('[true]')
        self.assertFalse(lm_settings.read_settings(self.path)["shots_during_animation"])
        self.write_raw('{"shots_during_animation": 1, "other": 5}')
        self.assertEqual(lm_settings.read_settings(self.path), {"shots_during_animation": False})

    def test_write_and_read_back(self):
        s, err = lm_settings.write_settings({"shots_during_animation": True, "unknown": 1}, self.path)
        self.assertIsNone(err)
        self.assertEqual(s, {"shots_during_animation": True})
        self.assertEqual(lm_settings.read_settings(self.path), {"shots_during_animation": True})
        with open(self.path) as fh:
            self.assertEqual(json.load(fh), {"shots_during_animation": True})
        self.assertFalse(os.path.exists(self.path + ".tmp"))
        s, err = lm_settings.write_settings({}, self.path)          # nothing named: unchanged
        self.assertEqual((s, err), ({"shots_during_animation": True}, None))

    def test_wrong_type_is_refused_and_nothing_written(self):
        lm_settings.write_settings({"shots_during_animation": True}, self.path)
        s, err = lm_settings.write_settings({"shots_during_animation": "nein"}, self.path)
        self.assertIn("bool", err)
        self.assertEqual(s, {"shots_during_animation": True})
        self.assertTrue(lm_settings.read_settings(self.path)["shots_during_animation"])

    def test_unwritable_path_reports_the_error(self):
        blocker = os.path.join(self.dir, "file")
        with open(blocker, "w") as fh:
            fh.write("x")
        s, err = lm_settings.write_settings({"shots_during_animation": True},
                                            os.path.join(blocker, "settings.json"))
        self.assertIn("not written", err)
        self.assertEqual(s, {"shots_during_animation": False})


if __name__ == "__main__":
    unittest.main()
