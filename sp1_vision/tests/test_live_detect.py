"""live_detect: ball ready (RestWatch) and the impact (ImpactWatch), the same
tests strobe_event uses offline (live shots design 2026-11-30)."""

import collections
import unittest

import cv2
import numpy as np

from sp1_vision import live_detect, strobe_event

Ball = collections.namedtuple("Ball", "uv1 radius1_px xyz_m", defaults=((0.0, 0.0, 0.5),))
BALL = Ball((640.0, 400.0), 44.0)


def frame(disc=True, ball=BALL, level=150, field=20):
    img = np.full((800, 1280), field, np.uint8)
    if disc:
        cv2.circle(img, (int(ball.uv1[0]), int(ball.uv1[1])), int(ball.radius1_px), level, -1)
    ok, buf = cv2.imencode(".jpg", img)
    return buf


class Impact(unittest.TestCase):
    def setUp(self):
        self.full, self.empty = frame(True), frame(False)

    def feed(self, w, schedule):
        """schedule: [(t, buf)] -> first impact time or None"""
        for t, b in schedule:
            ti = w.feed(t, b)
            if ti is not None:
                return ti
        return None

    def test_disc_leaving_is_an_impact(self):
        w = live_detect.ImpactWatch(BALL, self.full)
        frames = [(k * 0.01, self.full if k < 100 else self.empty) for k in range(130)]
        self.assertAlmostEqual(self.feed(w, frames), 1.00, delta=0.011)

    def test_brief_cover_is_no_impact(self):
        w = live_detect.ImpactWatch(BALL, self.full)
        frames = [(k * 0.01, self.empty if 100 <= k < 110 else self.full) for k in range(200)]
        self.assertIsNone(self.feed(w, frames))

    def test_gone_matches_feed(self):
        """gone() is the per-frame test feed() counts (fast live analysis:
        the tracker starts on the first gone frame)."""
        w = live_detect.ImpactWatch(BALL, self.full)
        half = frame(True, level=60)
        seq = [self.full, self.full, self.empty, half, self.full, self.empty, self.empty]
        flags = [w.gone(b) for b in seq]
        self.assertEqual(flags, [False, False, True, True, False, True, True])
        w2 = live_detect.ImpactWatch(BALL, self.full)
        for k, b in enumerate(seq):
            w2.feed(k * 0.01, b)
            self.assertEqual(w2.gone_since is not None, flags[k])

    def test_dim_ball_is_refused(self):
        with self.assertRaises(ValueError):
            live_detect.ImpactWatch(BALL, frame(True, level=25))


def sample(*balls):
    return list(balls)


class Rest(unittest.TestCase):
    def test_rest_watch_needs_still_samples(self):
        w = live_detect.RestWatch(still_samples=3)
        self.assertIsNone(w.add(0.0, [BALL], False))
        self.assertIsNone(w.add(0.5, [BALL], False))
        self.assertEqual(w.add(1.0, [BALL], False), BALL)
        moved = Ball((640.0 + 3 * 44, 400.0), 44.0)
        self.assertIsNone(w.add(1.5, [moved], False))       # the run starts again
        self.assertIsNone(w.add(2.0, [moved], False))
        self.assertEqual(w.add(2.5, [moved], False), moved)

    def test_a_sample_without_ball_breaks_the_run(self):
        w = live_detect.RestWatch(still_samples=3)
        w.add(0.0, [BALL], False)
        w.add(0.5, [BALL], False)
        self.assertIsNone(w.add(1.0, [], False))
        self.assertIsNone(w.add(1.5, [BALL], False))

    def test_rest_watch_resolves_ambiguous_like_resolve_rest(self):
        # the slipper next to the ball (2026-11-18): two objects, only the ball lies still
        w = live_detect.RestWatch(still_samples=3)
        got = None
        for k in range(5):
            foot = Ball((300.0 + 200 * k, 600.0), 44.0)
            got = w.add(0.5 * k, [foot, BALL], True)
        self.assertEqual(got, BALL)
        samples = [(0.5 * k, [Ball((300.0 + 200 * k, 600.0), 44.0), BALL], True) for k in range(5)]
        self.assertEqual(strobe_event.resolve_rest(samples)[-1][1], BALL)

    def test_reset(self):
        w = live_detect.RestWatch(still_samples=2)
        w.add(0.0, [BALL], False)
        w.reset()
        self.assertIsNone(w.add(0.5, [BALL], False))


class StillThere(unittest.TestCase):
    """final review I7: a ball back at (or never off) its rest spot at the end
    of the window is no shot - refused before the analysis."""

    def test_still_there(self):
        w = live_detect.ImpactWatch(BALL, frame(True))
        self.assertTrue(w.still_there(frame(True)))
        self.assertFalse(w.still_there(frame(False)))
        moved = Ball((640.0 + 44, 400.0), 44.0)
        self.assertFalse(w.still_there(frame(True, ball=moved)))


if __name__ == "__main__":
    unittest.main()
