"""shot_mode: the shot mode pitrac_lm writes from the simulator's player
information, read with its fallback (docs/superpowers/specs/2026-11-29-shot-mode-design.md)."""

import datetime
import json
import os
import shutil
import tempfile
import unittest

from sp1_vision import shot_mode

T0 = datetime.datetime(2026, 11, 29, 12, 0, 0, tzinfo=datetime.timezone.utc)


class ReadShotMode(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "state.json")

    def tearDown(self):
        shutil.rmtree(self.dir)

    def _write(self, text):
        with open(self.path, "w") as fh:
            fh.write(text)

    def test_missing_file_is_full(self):
        m = shot_mode.read_shot_mode(self.path, now=T0)
        self.assertEqual(m["mode"], "full")
        self.assertEqual(m["source"], "none")
        self.assertIn("keine Info vom Simulator", m["mode_reason"])

    def test_connected_state_is_taken(self):
        self._write(json.dumps({"connected": True, "handed": "RH", "club": "SW", "distance_yd": 31.5,
                                "mode": "short", "mode_reason": "SW at 31.5 yd -> short",
                                "received_at": "2026-11-29T12:00:00Z"}))
        m = shot_mode.read_shot_mode(self.path, now=T0 + datetime.timedelta(seconds=30))
        self.assertEqual(m["mode"], "short")
        self.assertEqual(m["source"], "simulator")
        self.assertEqual(m["club"], "SW")
        self.assertEqual(m["age_s"], 30.0)

    def test_disconnected_is_full(self):
        self._write(json.dumps({"connected": False, "handed": "RH", "club": "PT", "distance_yd": None,
                                "mode": "full", "mode_reason": "simulator disconnected -> full",
                                "received_at": "2026-11-29T12:00:00Z"}))
        m = shot_mode.read_shot_mode(self.path, now=T0)
        self.assertEqual(m["mode"], "full")
        self.assertEqual(m["source"], "disconnected")
        self.assertEqual(m["club"], "PT")

    def test_garbled_file_falls_back(self):
        self._write('{"connected": tr')
        m = shot_mode.read_shot_mode(self.path, now=T0)
        self.assertEqual(m["mode"], "full")
        self.assertEqual(m["source"], "unreadable")

    def test_a_mode_outside_the_three_falls_back(self):
        self._write(json.dumps({"connected": True, "club": "SW", "mode": "turbo",
                                "received_at": "2026-11-29T12:00:00Z"}))
        m = shot_mode.read_shot_mode(self.path, now=T0)
        self.assertEqual(m["mode"], "full")
        self.assertEqual(m["source"], "unreadable")


if __name__ == "__main__":
    unittest.main()
