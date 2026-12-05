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

    def test_a_dead_writer_is_full(self):
        # final review I1: pitrac_lm killed while connected leaves connected:true behind;
        # with its pid gone from /proc the mode is full
        proc = os.path.join(self.dir, "proc")
        os.makedirs(os.path.join(proc, "4242"))
        state = {"connected": True, "club": "PT", "mode": "putt", "received_at": "2026-11-29T12:00:00Z"}
        self._write(json.dumps(dict(state, pid=4242)))
        alive = shot_mode.read_shot_mode(self.path, now=T0, proc_root=proc)
        self.assertEqual((alive["mode"], alive["source"]), ("putt", "simulator"))
        self._write(json.dumps(dict(state, pid=4343)))
        dead = shot_mode.read_shot_mode(self.path, now=T0, proc_root=proc)
        self.assertEqual((dead["mode"], dead["source"]), ("full", "disconnected"))
        self.assertIn("Simulator-Verbindung", dead["mode_reason"])   # sim_link or pitrac_lm
        self.assertFalse(dead["ready"])

    def test_without_proc_the_pid_is_not_checked(self):
        # Windows has no /proc: the state is taken as it is
        self._write(json.dumps({"connected": True, "club": "PT", "mode": "putt", "pid": 4343,
                                "received_at": "2026-11-29T12:00:00Z"}))
        m = shot_mode.read_shot_mode(self.path, now=T0, proc_root=os.path.join(self.dir, "no_proc"))
        self.assertEqual(m["mode"], "putt")

    def test_ready_and_surface_are_read(self):
        # sim_link (live shots design 2026-11-30) adds ready and Muni's surface
        self._write(json.dumps({"connected": True, "club": "PW", "mode": "short", "ready": True,
                                "surface": "Fairway", "received_at": "2026-11-29T12:00:00Z"}))
        m = shot_mode.read_shot_mode(self.path, now=T0)
        self.assertIs(m["ready"], True)
        self.assertEqual(m["surface"], "Fairway")

    def test_ready_while_busy_is_read_only_with_ready(self):
        # docs/superpowers/specs/2026-12-05-shots-during-animation-design.md
        base = {"connected": True, "club": "PT", "mode": "putt", "received_at": "2026-11-29T12:00:00Z"}
        self._write(json.dumps(dict(base, ready=True, ready_while_busy=True)))
        self.assertIs(shot_mode.read_shot_mode(self.path, now=T0)["ready_while_busy"], True)
        self._write(json.dumps(dict(base, ready=False, ready_while_busy=True)))
        self.assertIs(shot_mode.read_shot_mode(self.path, now=T0)["ready_while_busy"], False)
        self._write(json.dumps(dict(base, ready=True)))                 # an older sim_link
        self.assertIs(shot_mode.read_shot_mode(self.path, now=T0)["ready_while_busy"], False)
        self.assertIs(shot_mode.read_shot_mode(os.path.join(self.dir, "none.json"),
                                               now=T0)["ready_while_busy"], False)

    def test_not_ready_when_disconnected(self):
        self._write(json.dumps({"connected": False, "club": "PW", "mode": "full", "ready": True,
                                "received_at": "2026-11-29T12:00:00Z"}))
        self.assertIs(shot_mode.read_shot_mode(self.path, now=T0)["ready"], False)
        self.assertIs(shot_mode.read_shot_mode(os.path.join(self.dir, "none.json"), now=T0)["ready"],
                      False)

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
