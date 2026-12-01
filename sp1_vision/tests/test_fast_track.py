"""fast_track: the crop difference image and the stereo tracker (fast live
analysis design 2026-12-01).

Scenes are rendered with render_ball on a dark background (15) with a fixed
bright rectangle, JPEG-encoded as the cameras deliver them; the reference is
the rest scene, as the live service builds it from frames before the impact.
"""

import unittest

import cv2
import numpy as np

from sp1_vision import ball_pair, fast_track, mark_map, rest_ball, stereo_geometry
from sp1_vision.tests.render_ball import render_ball

R_ID = np.eye(3)


def jpeg(img):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    return buf.reshape(-1)


def scene(rig, mmap, cam, xyz_list, extra=None):
    """Camera cam's gray image with a ball at every camera-1 position in
    xyz_list (None entries skipped), the fixed rectangle, and extra(img)
    drawn last."""
    K, d = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
    img = np.full((800, 1280), 15, np.uint8)
    for xyz in xyz_list:
        if xyz is None:
            continue
        x = np.asarray(xyz, float) if cam == 1 else rig.r @ np.asarray(xyz, float) + rig.t_m
        ball = render_ball(mmap, K, d, x, R_ID, background=0)
        img = np.maximum(img, ball)
    cv2.rectangle(img, (100, 600), (260, 700), 180, -1)
    if extra is not None:
        extra(img)
    return img


class CropCandidates(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.mmap = mark_map.load_map()
        cls.rest = np.array([-0.05, 0.08, 0.45])
        rest_img = scene(cls.rig, cls.mmap, 1, [cls.rest])
        cls.rest_img = rest_img
        cls.ref = fast_track.CropReference([(0.01 * i, jpeg(rest_img)) for i in range(8)])
        cls.low, cls.high = ball_pair.radius_bounds_px(cls.rig)

    def test_disc_found_in_crop_at_full_frame_coords(self):
        moved = self.rest + np.array([80 * 0.45 / self.rig.k1[0, 0], 0.0, 0.0])
        img = cv2.imdecode(jpeg(scene(self.rig, self.mmap, 1, [moved])), cv2.IMREAD_GRAYSCALE)
        (u, v), _ = rest_ball._project(self.rig, 1, moved)
        r = rest_ball._expected_radius(self.rig, moved)[1]
        box = fast_track.clip_box(u, v, 100, img.shape)
        cands = fast_track.crop_candidates(self.ref, img, box, self.low, self.high)
        # ball_candidates is permissive by design: the marks give smaller circles
        ball_sized = [c for c in cands if abs(c[2] / r - 1.0) < 0.3]
        self.assertEqual(len(ball_sized), 1, cands)
        cu, cv_, cr = ball_sized[0]
        self.assertLess(abs(cu - u), 1.0)
        self.assertLess(abs(cv_ - v), 1.0)
        self.assertLess(abs(cr - r), 1.0)

    def test_static_scene_gives_no_candidate(self):
        img = cv2.imdecode(jpeg(self.rest_img), cv2.IMREAD_GRAYSCALE)
        (u, v), _ = rest_ball._project(self.rig, 1, self.rest)
        box = fast_track.clip_box(u, v, 150, img.shape)
        self.assertEqual(fast_track.crop_candidates(self.ref, img, box, self.low, self.high), [])

    def test_crop_over_border_is_clipped(self):
        self.assertEqual(fast_track.clip_box(5, 5, 100, (800, 1280)), (0, 0, 105, 105))
        self.assertIsNone(fast_track.clip_box(-300, 5, 100, (800, 1280)))

    def test_box_narrower_than_a_ball_gives_nothing(self):
        img = cv2.imdecode(jpeg(self.rest_img), cv2.IMREAD_GRAYSCALE)
        self.assertEqual(fast_track.crop_candidates(self.ref, img, (0, 0, 10, 800),
                                                    self.low, self.high), [])


if __name__ == "__main__":
    unittest.main()
