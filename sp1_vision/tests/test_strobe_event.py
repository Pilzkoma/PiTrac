"""find_impacts: when a rest ball left, found without rescanning the recording.

The ball view is replaced by a stand-in so the tests need no JPEGs: each
frame "buffer" is a dict {(u, v): brightness} or {(u, v): (brightness, look)}
and ball_view() reads the entry for the ball position asked about; look is
the index of a unit vector (0 when not given), so equal looks correlate 1 and
different ones 0.
"""

import types
import unittest
from unittest import mock

import cv2
import numpy as np

from sp1_vision import strobe_event as se

FPS = 120.0


def ball(u, v, r=10.0, z=0.5):
    """An object at image spot (u, v); its centre in space follows the spot
    (same spot, same place) unless z says otherwise."""
    return types.SimpleNamespace(uv1=(u, v), radius1_px=r, xyz_m=(u / 1000.0, v / 1000.0, z))


def frames(duration_s, present):
    """[(t, buf)]; present(t) -> {(u, v): brightness} for that frame."""
    n = int(duration_s * FPS)
    return [(i / FPS, present(i / FPS)) for i in range(n)]


def rest_samples(t_from, t_to, b, step=se.REST_STEP_S):
    out, t = [], t_from
    while t < t_to:
        out.append((t, b))
        t += step
    return out


class Counter:
    def __init__(self):
        self.calls = 0

    def __call__(self, buf, u, v, r):
        self.calls += 1
        entry = buf.get((u, v), (0.0, 3))
        brightness, look = entry if isinstance(entry, tuple) else (entry, 0)
        return float(brightness), np.eye(4)[look]


class FindImpacts(unittest.TestCase):
    def run_find(self, got1, rest):
        counter = Counter()
        with mock.patch.object(se, "ball_view", counter):
            impacts = se.find_impacts({1: got1}, rest)
        return impacts, counter.calls

    def test_impact_time_is_when_the_ball_went(self):
        a = ball(100, 100)
        got1 = frames(5.0, lambda t: {(100, 100): 80.0 if t < 2.1 else 0.0})
        impacts, _ = self.run_find(got1, rest_samples(0.5, 2.1, a))
        self.assertEqual(len(impacts), 1)
        t_imp, b = impacts[0]
        self.assertIs(b, a)
        self.assertAlmostEqual(t_imp, 2.1, delta=1.5 / FPS)

    def test_a_ball_that_never_leaves_costs_linear_time(self):
        # A ball lying still for a whole 45 s recording, found at every rest
        # sample: each sample must not rescan to the end (that was 180 x 5400
        # presence decodes and over half an hour on the Jetson, 2026-11-12).
        a = ball(100, 100)
        got1 = frames(45.0, lambda t: {(100, 100): 80.0})
        impacts, calls = self.run_find(got1, rest_samples(0.5, 45.0, a))
        self.assertEqual(impacts, [])
        self.assertLess(calls, 3 * len(got1))

    def test_another_ball_found_in_between_does_not_cut_the_search_short(self):
        # Rest samples alternate between the ball about to be hit (A) and a
        # ball lying elsewhere (B). A's search must run on past B's samples.
        a, b = ball(100, 100), ball(300, 300)
        got1 = frames(5.0, lambda t: {(100, 100): 80.0 if t < 3.0 else 0.0,
                                      (300, 300): 80.0})
        rest = sorted(rest_samples(0.5, 1.0, a) + rest_samples(0.6, 5.0, b, step=0.25),
                      key=lambda s: s[0])
        impacts, _ = self.run_find(got1, rest)
        times = [t for t, bb in impacts if bb is a]
        self.assertEqual(len(times), 1)
        self.assertAlmostEqual(times[0], 3.0, delta=1.5 / FPS)

    def test_a_foot_on_the_rest_spot_does_not_hide_the_impact(self):
        # 2026-11-18 putt 1: the slipper pushed the ball and then stood where
        # it had lain, so the spot stayed bright and the impact came ~110 ms
        # late. The look of the spot changes the moment the ball moves.
        a = ball(100, 100)
        got1 = frames(5.0, lambda t: {(100, 100): (80.0, 0 if t < 2.1 else 1)})
        impacts, _ = self.run_find(got1, rest_samples(0.5, 2.1, a))
        self.assertEqual(len(impacts), 1)
        self.assertAlmostEqual(impacts[0][0], 2.1, delta=1.5 / FPS)

    def test_a_dimmer_flash_alone_is_not_an_impact(self):
        # brightness down to 60 % but the same look: the ball is still there
        a = ball(100, 100)
        got1 = frames(5.0, lambda t: {(100, 100): (80.0 if t < 2.1 else 48.0, 0)})
        impacts, _ = self.run_find(got1, rest_samples(0.5, 2.1, a))
        self.assertEqual(impacts, [])

    def test_two_shots_from_the_same_spot(self):
        a1, a2 = ball(100, 100), ball(100, 100)
        def present(t):
            here = t < 1.5 or 3.0 <= t < 4.0
            return {(100, 100): 80.0 if here else 0.0}
        got1 = frames(6.0, present)
        rest = rest_samples(0.25, 1.5, a1) + rest_samples(3.1, 4.0, a2)
        impacts, _ = self.run_find(got1, rest)
        self.assertEqual([round(t, 2) for t, _ in impacts], [1.5, 4.0])


class BallView(unittest.TestCase):
    """ball_view on real JPEGs: the look survives noise, not a moved ball."""

    def frame(self, cx, rng):
        img = rng.normal(24, 3, (200, 300)).clip(0, 255).astype(np.uint8)
        cv2.circle(img, (cx, 100), 40, 78, -1)
        cv2.line(img, (cx - 20, 90), (cx + 15, 110), 30, 5)    # a mark
        return cv2.imencode(".jpg", img)[1]

    def test_the_same_ball_looks_the_same(self):
        rng = np.random.default_rng(1)
        p0, l0 = se.ball_view(self.frame(150, rng), 150, 100, 40)
        p1, l1 = se.ball_view(self.frame(150, rng), 150, 100, 40)
        self.assertGreater(float(l0 @ l1), 0.9)
        self.assertAlmostEqual(p1 / p0, 1.0, delta=0.1)

    def test_a_ball_moved_by_half_its_radius_looks_different(self):
        rng = np.random.default_rng(2)
        _, l0 = se.ball_view(self.frame(150, rng), 150, 100, 40)
        _, l1 = se.ball_view(self.frame(170, rng), 150, 100, 40)
        self.assertLess(float(l0 @ l1), se.LOOK_GONE)


class PositiveImage(unittest.TestCase):
    """The ball-only difference image must not blow noise up into circles."""

    def setUp(self):
        rng = np.random.default_rng(0)
        self.still = rng.uniform(10, 30, (200, 300)).astype(np.uint8)
        self.ref = se.PositiveReference([(0.0, self.still), (0.01, self.still)])
        self.rng = rng

    def test_a_ball_free_frame_stays_dark(self):
        # Triggered frames, 2026-11-12: with no ball the brightest residue is
        # noise of ~9 grey levels; scaled to 220 it gave 1768 Hough circles.
        noisy = np.clip(self.still.astype(int) + self.rng.integers(-9, 10, self.still.shape),
                        0, 255).astype(np.uint8)
        _, d = self.ref.positive(noisy)
        self.assertLess(int(d.max()), 40)

    def test_a_ball_still_comes_out_bright(self):
        frame = self.still.copy()
        cv2.circle(frame, (150, 100), 30, 120, -1)
        _, d = self.ref.positive(frame)
        self.assertGreater(int(d[100, 150]), 150)


class RestSearchOnDarkFrames(unittest.TestCase):
    """find_rest_balls brightens triggered (dark) frames before the search."""

    def seen_maxima(self, level):
        frame = np.full((80, 80), level, np.uint8)
        frame[30:50, 30:50] = min(255, level + 50)
        got = {1: [(0.5, frame)], 2: [(0.5, frame)]}
        seen = []

        def fake_find(rig, f1, f2, **kw):
            seen.append(int(f1.max()))
            return None, "stub"

        with mock.patch.object(se.ball_pair, "find_ball_pair", fake_find), \
             mock.patch.object(se.ss, "REFERENCE_SKIP_S", 0.0):
            se.find_rest_balls(None, got)
        return seen

    def test_a_dark_frame_is_brightened(self):
        # 2026-11-12 triggered chips: rest ball 78 on 24, median ~17; the
        # circle search found it in 0 of 17 moments as is, 16 of 17 at x2.5.
        self.assertEqual(set(self.seen_maxima(17)), {int(67 * se.DARK_FRAME_GAIN)})

    def test_a_normal_frame_is_left_alone(self):
        self.assertEqual(set(self.seen_maxima(100)), {150})


class RestBallBesideAFoot(unittest.TestCase):
    """2026-11-18: before every putt the slipper stood next to the ball and the
    rest search said "ambiguous" - no rest ball, no impact for putts 1 and 2."""

    def samples(self, spots_per_sample, ambiguous=True):
        return [(0.25 * i, [ball(u, v) for u, v in spots], ambiguous)
                for i, spots in enumerate(spots_per_sample)]

    def test_the_object_lying_still_is_the_ball(self):
        # the ball at (100, 100) throughout, the foot moving past it
        s = self.samples([[(100, 100), (300, 200 + 40 * i)] for i in range(5)])
        got = se.resolve_rest(s)
        self.assertEqual(len(got), 5)
        self.assertTrue(all(b.uv1 == (100, 100) for _, b in got))

    def test_a_short_stillness_is_not_enough(self):
        s = self.samples([[(100, 100), (300, 200 + 40 * i)] for i in range(2)])
        self.assertEqual(se.resolve_rest(s), [])

    def test_two_objects_lying_equally_long_stay_unresolved(self):
        s = self.samples([[(100, 100), (300, 300)] for _ in range(5)])
        self.assertEqual(se.resolve_rest(s), [])

    def test_a_phantom_jumping_in_depth_does_not_lie_still(self):
        # 2026-12-03, 27c: the carpet in front of the unit gives 5-10 stereo
        # "objects" per sample, r 50-80 px; one lands inside a big phantom's
        # radius nearly every sample, but each at another depth. Counted as
        # lying still it tied with the ball (rest unresolved, a putt missed)
        # or became the rest ball itself.
        depth = [0.27, 0.33, 0.30, 0.36, 0.28]
        s = [(0.25 * i, [ball(100, 100, z=0.476 + 0.001 * (i % 2)),
                         ball(400 + 10 * i, 300, r=70.0, z=depth[i])], True)
             for i in range(5)]
        got = se.resolve_rest(s)
        self.assertEqual([b.uv1 for _, b in got], [(100, 100)] * 5)

    def test_a_phantom_alone_is_no_rest_ball(self):
        depth = [0.27, 0.33, 0.30, 0.36, 0.28]
        s = [(0.25 * i, [ball(400 + 10 * i, 300, r=70.0, z=depth[i]),
                         ball(900, 100 + 90 * i, r=70.0)], True)
             for i in range(5)]
        self.assertEqual(se.resolve_rest(s), [])

    def test_unambiguous_neighbours_count_towards_the_stillness(self):
        s = self.samples([[(100, 100)]], ambiguous=False) \
            + [(0.25, [ball(100, 100), ball(300, 220)], True)] \
            + self.samples([[(100, 100)]], ambiguous=False)
        s[2] = (0.5,) + s[2][1:]
        got = se.resolve_rest(s)
        self.assertEqual([round(t, 2) for t, _ in got], [0.0, 0.25, 0.5])

    def test_unambiguous_detections_are_kept_as_before(self):
        s = [(0.0, [ball(100, 100)], False), (0.25, [], False),
             (0.5, [ball(400, 100)], False)]
        self.assertEqual([b.uv1 for _, b in se.resolve_rest(s)],
                         [(100, 100), (400, 100)])

    def test_find_rest_balls_lists_the_objects_of_an_ambiguous_sample(self):
        frame = np.full((80, 80), 100, np.uint8)
        got = {1: [(0.25 * i, frame) for i in range(4)],
               2: [(0.25 * i, frame) for i in range(4)]}
        listed = []

        def fake_objects(rig, f1, f2):
            listed.append(1)
            return [ball(100, 100), ball(300, 100 + 50 * len(listed))]

        with mock.patch.object(se.ball_pair, "find_ball_pair",
                               lambda rig, f1, f2, **kw: (None, "ambiguous: two ...")), \
             mock.patch.object(se.ball_pair, "find_ball_objects", fake_objects), \
             mock.patch.object(se.ss, "REFERENCE_SKIP_S", 0.0):
            rest = se.find_rest_balls(None, got)
        # samples at 0, 0.25, 0.5 (the search stops before the last frame)
        self.assertEqual(len(listed), 3)
        self.assertEqual([b.uv1 for _, b in rest], [(100, 100)] * 3)



class RestSampleNoise(unittest.TestCase):
    def test_a_noise_pair_is_skipped_without_pairing(self):
        # 2026-12-04: 27c has frames with 200-540 circles per camera on the
        # brightened frames; pairing every one with every other hung a
        # replay for 1.5 h in the rest search (the live one shares it)
        many = [(10.0 + 3 * i, 400.0, 20.0) for i in range(se.MAX_CANDIDATES + 1)]
        img = np.zeros((800, 1280), np.uint8)
        with mock.patch.object(se.sc, "decode", return_value=img),                 mock.patch("sp1_vision.frame_analysis.ball_candidates", return_value=many),                 mock.patch("sp1_vision.ball_pair._consistent_pairs",
                           side_effect=AssertionError("paired a noise image")):
            from sp1_vision import stereo_geometry
            rig = stereo_geometry.load_rig()
            self.assertEqual(se.rest_sample(rig, b"1", b"2"), ([], False))


class PixelMedian(unittest.TestCase):
    def test_the_pixel_median_is_numpys_median(self):
        # 2026-12-04: np.median(axis=0) over the stacked frames was 0.37 s
        # of a reference half on the Jetson; the offline reference uses the
        # same class, so the faster median must be exact
        rng = np.random.default_rng(3)
        for n in range(1, 11):
            imgs = [rng.integers(0, 256, (40, 60), dtype=np.uint8) for _ in range(n)]
            imgs[0][:5] = 255
            if n > 1:
                imgs[1][:5] = 0
            want = np.median(np.stack(imgs), axis=0).astype(np.float32)
            got = se.pixel_median(imgs)
            self.assertEqual(got.dtype, np.float32)
            self.assertTrue(np.array_equal(got, want), n)

if __name__ == "__main__":
    unittest.main()
