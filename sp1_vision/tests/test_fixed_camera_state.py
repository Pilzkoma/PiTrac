"""The cameras' hidden gain stays at its power-on value (2026-11-28).

The B0332's auto exposure sets a gain from the scene that manual mode keeps
and V4L2 gain only multiplies: +5..+44 grey of flash in daylight, ~+135 in
the dark, +10 after an auto start without frames. Never started, the module
keeps its power-on value: +61 / +60 at gain 0, the same by day and by night
and after every replug, and V4L2 gain scales it (gain 50: +112 / +109).
So no code turns auto exposure on, every stream starts on manual exposure
with the fixed gain, and nothing hands the cameras back on auto
(strobe_runs/2026-11-27c_putts_flash, 2026-11-28 replug tests). No hardware
is needed here: v4l2-ctl and the captures are mocked.
"""

import os
import re
import unittest
from unittest import mock

from sp1_vision import calibration_capture as cc
from sp1_vision import strobe_capture as sc

SP1 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class FakeCap(object):
    def __init__(self, dev, log):
        self.dev, self.log = dev, log
        log.append(("open", dev))

    def isOpened(self):
        return True

    def set(self, *a):
        return True

    def read(self):
        return True, None

    def release(self):
        self.log.append(("release", self.dev))


def _ctl_log(log, auto_reads=1, rc=0):
    def run(args, **kw):
        dev = [a for a in args if a.startswith("--device=")][0][len("--device="):]
        ctrl = [a for a in args if a.startswith("--set-ctrl=")]
        if ctrl:
            log.append(("ctl", dev, ctrl[0][len("--set-ctrl="):]))
            return mock.Mock(returncode=rc, stdout="", stderr="")
        get = [a for a in args if a.startswith("--get-ctrl=")]
        log.append(("get", dev, get[0][len("--get-ctrl="):]))
        return mock.Mock(returncode=0, stdout="exposure_auto: %d" % auto_reads, stderr="")
    return run


class SetManualExposure(unittest.TestCase):
    def test_writes_manual_exposure_and_the_fixed_gain(self):
        log = []
        with mock.patch.object(cc.subprocess, "run", side_effect=_ctl_log(log)):
            cc.set_manual_exposure("/dev/a", 80)
        # exposure first, gain after (v4l2-ctl would send the user-class
        # gain before the camera-class exposure in one call), then read back
        self.assertEqual(log, [("ctl", "/dev/a", "exposure_auto=1,exposure_absolute=80"),
                               ("ctl", "/dev/a", "gain=%d" % cc.FIXED_GAIN),
                               ("get", "/dev/a", "exposure_auto")])
        self.assertEqual(cc.FIXED_GAIN, 50)

    def test_a_failed_write_refuses_to_go_on(self):
        # review I1: a silent failure would open the stream on the module's
        # power-on auto mode and lose the fixed gain until a power cycle
        log = []
        with mock.patch.object(cc.subprocess, "run", side_effect=_ctl_log(log, rc=1)):
            with self.assertRaises(RuntimeError):
                cc.set_manual_exposure("/dev/a", 80)

    def test_a_camera_still_on_auto_refuses_to_go_on(self):
        log = []
        with mock.patch.object(cc.subprocess, "run", side_effect=_ctl_log(log, auto_reads=3)):
            with self.assertRaises(RuntimeError):
                cc.set_manual_exposure("/dev/a", 80)

    def test_v4l2_ctl_missing_refuses_to_go_on(self):
        with mock.patch.object(cc.subprocess, "run", side_effect=OSError("no v4l2-ctl")):
            with self.assertRaises(RuntimeError):
                cc.set_manual_exposure("/dev/a", 80)

    def test_auto_exposure_is_refused(self):
        with mock.patch.object(cc.subprocess, "run") as run:
            with self.assertRaises(ValueError):
                cc.set_manual_exposure("/dev/a", None)
        run.assert_not_called()


class StreamsStartManual(unittest.TestCase):
    def _check(self, log, devs):
        for dev in devs:
            opened = log.index(("open", dev))
            manual = [i for i, e in enumerate(log)
                      if e[0] == "ctl" and e[1] == dev and "exposure_auto=1" in e[2]]
            self.assertTrue(manual and manual[0] < opened, (dev, log))
        self.assertFalse([e for e in log if e[0] == "ctl" and "exposure_auto=3" in e[2]], log)

    def test_camera_pair_goes_manual_before_opening_and_stays_manual(self):
        log = []
        devs = {1: "/dev/a", 2: "/dev/b"}
        with mock.patch.object(cc.camera_paths, "all_devices", return_value=devs), \
                mock.patch.object(cc.cv2, "VideoCapture", side_effect=lambda d, api: FakeCap(d, log)), \
                mock.patch.object(cc.subprocess, "run", side_effect=_ctl_log(log)):
            pair = cc.CameraPair().open()          # the dashboard's preview: no exposure given
            pair.release()
        self._check(log, devs.values())
        self.assertIn(("ctl", "/dev/a", "exposure_auto=1,exposure_absolute=%d"
                       % cc.PREVIEW_EXPOSURE_UNITS), log)
        self.assertIn(("ctl", "/dev/a", "gain=%d" % cc.FIXED_GAIN), log)

    def test_strobe_capture_opens_on_manual(self):
        log = []
        devs = {1: "/dev/a", 2: "/dev/b"}
        with mock.patch.object(sc.camera_paths, "all_devices", return_value=devs), \
                mock.patch.object(sc.cv2, "VideoCapture", side_effect=lambda d, api: FakeCap(d, log)), \
                mock.patch.object(cc.subprocess, "run", side_effect=_ctl_log(log)):
            sc.open_cameras()
        self._check(log, devs.values())


class NoCodeTurnsAutoExposureOn(unittest.TestCase):
    def _sources(self):
        for root, dirs, files in os.walk(SP1):
            dirs[:] = [d for d in dirs if d not in ("tests", "strobe_runs", "__pycache__")]
            for f in files:
                if f.endswith(".py"):
                    p = os.path.join(root, f)
                    with open(p, encoding="utf-8") as fh:
                        yield p, fh.read()

    def test_no_source_writes_exposure_auto_3_or_settles_on_auto(self):
        for path, text in self._sources():
            with self.subTest(path=os.path.relpath(path, SP1)):
                # 0 auto, 2 shutter priority, 3 aperture priority: all auto
                self.assertNotRegex(text, r"exposure_auto\s*=\s*[023]")
                self.assertNotIn("CAP_PROP_AUTO_EXPOSURE", text)
                self.assertNotIn("settle_on_auto", text)
                self.assertNotRegex(text, r"set_manual_exposure\([^)]*,\s*None\)")

    def test_every_stream_is_opened_after_going_manual(self):
        for path, text in self._sources():
            if re.search(r"cv2\.VideoCapture\(", text):
                with self.subTest(path=os.path.relpath(path, SP1)):
                    self.assertIn("set_manual_exposure(", text)


if __name__ == "__main__":
    unittest.main()
