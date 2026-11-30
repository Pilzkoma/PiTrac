"""shot_message: an analysis result as GSPro Open Connect ball data, with
measured, estimated or no spin (docs/superpowers/specs/2026-11-30-live-shots-design.md,
"What is sent")."""

import collections
import unittest
from unittest import mock

from sp1_vision import shot_message as sm

Track = collections.namedtuple("Track", "model")


def result(status="spin", model="flight", speed=4.63, launch=33.0, direction=1.2,
           components=None):
    return {"status": status, "track": Track(model),
            "launch": {"speed_mps": speed, "launch_deg": launch, "direction_deg": direction},
            "components": components}


MEASURED = {"total_rpm": 1188.0, "backspin_rpm": 1180.0, "sidespin_rpm": -137.0,
            "axis_tilt_deg": -6.6, "rifle_rpm": 10.0}


class BallData(unittest.TestCase):
    def test_measured_chip(self):
        ball, src = sm.ball_data(result(components=MEASURED))
        self.assertEqual(src, "measured")
        self.assertEqual(ball, {"Speed": 10.36, "VLA": 33.0, "HLA": 1.2, "TotalSpin": 1188.0,
                                "BackSpin": 1180.0, "SideSpin": -137.0, "SpinAxis": -6.6})

    def test_estimated_when_no_spin(self):
        ball, src = sm.ball_data(result(status="no spin: no pair pins the rate"))
        self.assertEqual(src, "estimated")
        self.assertEqual((ball["BackSpin"], ball["TotalSpin"]), (1064.9, 1064.9))
        self.assertEqual((ball["SpinAxis"], ball["SideSpin"]), (0.0, 0.0))

    def test_estimate_is_clipped(self):
        ball, _ = sm.ball_data(result(status="no spin: x", speed=50.0))
        self.assertEqual(ball["TotalSpin"], 10000.0)

    def test_rolling_sends_no_spin(self):
        ball, src = sm.ball_data(result(status="rolling: no spin for a rolling ball",
                                        model="rolling", speed=1.2, launch=0.3, components=None))
        self.assertEqual(src, "none")
        self.assertEqual([ball[k] for k in ("TotalSpin", "BackSpin", "SideSpin", "SpinAxis")],
                         [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(ball["Speed"], 2.68)

    def test_hla_offset_is_added(self):
        with mock.patch.object(sm, "HLA_OFFSET_DEG", -0.8):
            ball, _ = sm.ball_data(result(components=MEASURED))
        self.assertEqual(ball["HLA"], 0.4)


class Sendable(unittest.TestCase):
    def test_shots_are_sendable(self):
        for status in ("spin", "no spin: span 8 ms < 10 ms", "rolling: no spin for a rolling ball"):
            self.assertEqual(sm.sendable(result(status=status))[0], True, status)

    def test_rejected_is_not_sendable(self):
        ok, why = sm.sendable(result(status="rejected: launch speed 0.13 m/s (need > 0.30)"))
        self.assertFalse(ok)
        self.assertIn("launch speed", why)

    def test_no_track_is_not_sendable(self):
        self.assertFalse(sm.sendable({"status": "no track: nothing", "track": None})[0])
        self.assertFalse(sm.sendable({"status": None})[0])
        self.assertFalse(sm.sendable({})[0])


class Request(unittest.TestCase):
    def test_shot_request(self):
        r = sm.shot_request(result(components=MEASURED), "PW", recording="/home/brain/shots/a")
        self.assertEqual((r["type"], r["club"], r["spin_source"], r["recording"]),
                         ("shot", "PW", "measured", "/home/brain/shots/a"))
        self.assertEqual(r["ball"]["Speed"], 10.36)


if __name__ == "__main__":
    unittest.main()
