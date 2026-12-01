"""rest_ball: the rest position from cone fits on the frames before the impact.

2026-11-27c putts: strobe_spin took the rest ball from one Hough pair (whole-
pixel disparity), up to 10 mm off in depth, which is sideways for a putt
along the baseline; the fitted path then started 2-11 mm beside it and the
start direction from the rest ball swung -20..+2 deg. The cone fit on the
rest frames is 0.1-0.2 px per camera (tape points, same day)."""

import unittest

import cv2
import numpy as np

from sp1_vision import mark_map, rest_ball, stereo_geometry
from sp1_vision.tests.render_ball import render_ball


class RestBallBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.m = mark_map.load_map()
        # where the putts lay: 9 cm left of camera 1, 46 cm out, on the floor
        cls.truth = np.array([-0.089, 0.105, 0.460])

    def frame(self, cam, centre_cam1, ball_grey=170):
        rig = self.rig
        if cam == 1:
            K, d, c = rig.k1, rig.d1, centre_cam1
        else:
            K, d, c = rig.k2, rig.d2, rig.r @ centre_cam1 + rig.t_m.reshape(3)
        return render_ball(self.m, K, d, np.asarray(c, float), np.eye(3), ball_grey=ball_grey,
                           ink_grey=ball_grey, background=20, oversample=4)

    def frames(self, n, centre=None, ball_grey=170):
        centre = self.truth if centre is None else centre
        f1, f2 = self.frame(1, centre, ball_grey), self.frame(2, centre, ball_grey)
        return [f1] * n, [f2] * n


class RefineRest(RestBallBase):
    def test_a_seed_8_mm_off_in_depth_is_refined_to_the_ball(self):
        f1, f2 = self.frames(4)
        xyz, info = rest_ball.refine_rest(self.rig, f1, f2, self.truth + [0.0, 0.0, 0.008])
        self.assertIsNotNone(xyz, info)
        self.assertLess(float(np.linalg.norm(xyz - self.truth)), 0.0005)
        self.assertEqual(info["kept"], {1: 4, 2: 4})

    def test_frames_whose_outline_has_the_wrong_size_are_dropped(self):
        # the double outline seen at p1/p2 (2026-11-27b): some frames lock on a
        # larger circle; here 3 of 7 cam1 frames show a ball 40 mm nearer
        f1, f2 = self.frames(7)
        near = self.frame(1, self.truth * (1.0 - 0.04 / np.linalg.norm(self.truth)))
        f1 = f1[:4] + [near] * 3
        xyz, info = rest_ball.refine_rest(self.rig, f1, f2, self.truth)
        self.assertIsNotNone(xyz, info)
        self.assertEqual(info["kept"][1], 4)
        self.assertLess(float(np.linalg.norm(xyz - self.truth)), 0.0005)

    def test_cones_scattered_over_pixels_refine_nothing(self):
        # 2026-11-28 rerun, shot 4 (the ball being put down): 4 of 25 cones
        # kept at a MAD of 7.5 px moved the rest ball 39 mm
        f1, f2 = [], []
        for k in range(8):
            c = self.truth + [0.006 * (-1) ** k, 0.0, 0.0]
            f1.append(self.frame(1, c))
            f2.append(self.frame(2, c))
        xyz, why = rest_ball.refine_rest(self.rig, f1, f2, self.truth)
        self.assertIsNone(xyz)
        self.assertIn("MAD", why)

    def test_no_ball_in_the_frames_refines_nothing(self):
        blank = np.full((800, 1280), 20, np.uint8)
        xyz, why = rest_ball.refine_rest(self.rig, [blank] * 3, [blank] * 3, self.truth)
        self.assertIsNone(xyz)
        self.assertIn("cam1", why)

    def test_too_few_frames_kept_refines_nothing(self):
        f1, f2 = self.frames(rest_ball.MIN_FRAMES - 1)
        xyz, why = rest_ball.refine_rest(self.rig, f1, f2, self.truth)
        self.assertIsNone(xyz)


class FramesBefore(unittest.TestCase):
    def test_takes_the_rest_window_before_the_impact_evenly(self):
        ok, buf = cv2.imencode(".jpg", np.full((8, 8), 100, np.uint8))
        got = [(0.01 * i, buf) for i in range(300)]        # 0 .. 2.99 s
        sel = rest_ball.frames_before(got, 2.0, n=10)
        self.assertEqual(len(sel), 10)
        ts = [t for t, _ in sel]
        lo, hi = 2.0 - rest_ball.WINDOW_S[0], 2.0 - rest_ball.WINDOW_S[1]
        self.assertTrue(all(lo - 1e-9 <= t <= hi + 1e-9 for t in ts), ts)
        self.assertGreater(ts[-1] - ts[0], 0.6 * (hi - lo))
        self.assertEqual(sel[0][1].shape, (8, 8))            # decoded grey

    def test_an_impact_near_the_recording_start_takes_what_there_is(self):
        ok, buf = cv2.imencode(".jpg", np.full((8, 8), 100, np.uint8))
        got = [(0.01 * i, buf) for i in range(300)]
        sel = rest_ball.frames_before(got, 0.3, n=10)
        self.assertTrue(0 < len(sel) <= 10)
        self.assertTrue(all(t <= 0.3 - rest_ball.WINDOW_S[1] + 1e-9 for t, _ in sel))


class RestPosition(RestBallBase):
    def _got(self, n, centre=None, t_imp=1.0, ball_grey=170):
        f1, f2 = self.frames(1, centre, ball_grey)
        b1, b2 = cv2.imencode(".jpg", f1[0])[1], cv2.imencode(".jpg", f2[0])[1]
        ts = np.arange(0.0, t_imp + 0.2, 0.01)
        return {1: [(t, b1) for t in ts], 2: [(t + 0.001, b2) for t in ts]}

    def test_refined_when_the_frames_show_the_ball(self):
        got = self._got(1)
        xyz, note = rest_ball.rest_position(self.rig, got, 1.0, self.truth + [0.0, 0.0, 0.006])
        self.assertLess(float(np.linalg.norm(xyz - self.truth)), 0.001)
        self.assertTrue(note.startswith("refined"), note)

    def test_max_frames_limits_the_frames_used(self):
        from unittest import mock
        seen = []

        def fake(rig, f1, f2, seed):
            seen.append((len(f1), len(f2)))
            return None, "fake"
        got = self._got(1)
        with mock.patch.object(rest_ball, "refine_rest", fake):
            rest_ball.rest_position(self.rig, got, 1.0, self.truth, max_frames=5)
        self.assertEqual(seen, [(5, 5)])

    def test_reports_the_flash_on_the_rest_ball(self):
        _, note = rest_ball.rest_position(self.rig, self._got(1), 1.0, self.truth)
        self.assertIn("flash +", note)
        self.assertNotIn("WEAK FLASH", note)

    def test_warns_when_the_flash_is_weak(self):
        # 2026-11-27: a camera whose hidden gain an auto pass had set low
        # showed the flash at +5..+35; the shot report must say so
        xyz, note = rest_ball.rest_position(self.rig, self._got(1, ball_grey=50), 1.0, self.truth)
        self.assertIn("WEAK FLASH", note)

    def test_a_refusal_reports_the_flash_without_a_warning(self):
        # review M3 wanted the flash measured at the seed when the fit fails.
        # 2026-11-29: every ball being put down then read WEAK FLASH (+0..+3
        # at a seed with no ball under it); only a measured rest ball warns
        from unittest import mock
        with mock.patch.object(rest_ball, "refine_rest", return_value=(None, "test refusal")):
            _, note = rest_ball.rest_position(self.rig, self._got(1, ball_grey=24), 1.0,
                                              self.truth)
        self.assertTrue(note.startswith("not refined: test refusal"), note)
        self.assertIn("flash +", note)
        self.assertNotIn("WEAK FLASH", note)

    def test_an_undecodable_frame_is_skipped(self):
        # review M4: a truncated MJPEG frame decodes to None
        got = self._got(1)
        got[1][-15] = (got[1][-15][0], np.zeros(10, np.uint8))
        xyz, note = rest_ball.rest_position(self.rig, got, 1.0, self.truth + [0.0, 0.0, 0.006])
        self.assertTrue(note.startswith("refined"), note)

    def test_falls_back_to_the_seed_and_says_why(self):
        blank = cv2.imencode(".jpg", np.full((800, 1280), 20, np.uint8))[1]
        got = {1: [(0.01 * i, blank) for i in range(120)], 2: [(0.01 * i, blank) for i in range(120)]}
        seed = self.truth + [0.0, 0.0, 0.006]
        xyz, note = rest_ball.rest_position(self.rig, got, 1.0, seed)
        np.testing.assert_allclose(xyz, seed)
        self.assertTrue(note.startswith("not refined"), note)


if __name__ == "__main__":
    unittest.main()
