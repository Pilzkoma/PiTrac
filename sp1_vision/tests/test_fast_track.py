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


PERIOD = 0.010
# Hough centres against the projected centre: off by up to ~11 px near the image
# edge (lens distortion of the silhouette; the cone fit corrects it later), so
# 'the ball, not something else' is a third of its radius
TOL_R = 0.35


def on_roll_plane(floor, x, z):
    c = floor.roll_plane_point()
    up = floor.up
    y = (float(up @ c) - up[0] * x - up[2] * z) / up[1]
    return np.array([x, y, z])


class TrackerScenes(unittest.TestCase):
    """Rendered shots fed period by period: crop_candidates on
    tracker.boxes(k), then tracker.update(k, cands)."""

    @classmethod
    def setUpClass(cls):
        from sp1_vision import ball_track, strobe_shot
        cls.rig = stereo_geometry.load_rig()
        cls.mmap = mark_map.load_map()
        cls.floor = ball_track.Floor.default()
        cls.info = strobe_shot.trigger_info(10, 900, 100, 5, 1000, {"mode": "short"})
        cls.rest = on_roll_plane(cls.floor, -0.15, 0.42)
        cls.refs = {}
        for cam in (1, 2):
            img = scene(cls.rig, cls.mmap, cam, [cls.rest])
            cls.refs[cam] = fast_track.CropReference([(0.01 * i, jpeg(img)) for i in range(8)])
        cls.low, cls.high = ball_pair.radius_bounds_px(cls.rig)

    def t_of(self, k, cam):
        from sp1_vision import shot_times
        return shot_times.frame_time_s(k, cam, self.info)

    def chip(self, speed=4.5, angle_deg=30.0, t_l=-0.002, rest=None):
        from sp1_vision import ball_track
        up, e1 = self.floor.up, self.floor.basis()[:, 0]
        rest = self.rest if rest is None else rest
        a = np.radians(angle_deg)
        v0 = speed * (np.cos(a) * e1 + np.sin(a) * up)

        def path(t):
            tau = max(0.0, t - t_l)
            return rest + v0 * tau - 0.5 * ball_track.G_MPS2 * up * tau * tau
        return path

    def roll(self, speed, t_l=-0.002):
        e1 = self.floor.basis()[:, 0]

        def path(t):
            return self.rest + speed * max(0.0, t - t_l) * e1
        return path

    def run_tracker(self, path, n, mode="short", extra=None, drop=None):
        """Feed n periods; extra(cam, k, img) draws clutter; drop = {(cam, k)}
        periods without a frame. Returns (tracker, {(cam, k): circle},
        {(cam, k): true pixel})."""
        tr = fast_track.Tracker(self.rig, self.rest, self.info, mode, self.t_of(0, 1))
        got, truth = {}, {}
        for k in range(n):
            if tr.state == "done":
                break
            boxes = tr.boxes(k)
            cands = {}
            for cam in (1, 2):
                if drop and (cam, k) in drop:
                    cands[cam] = None
                    continue
                pos = path(self.t_of(k, cam))
                ex = (lambda img, cam=cam, k=k: extra(cam, k, img)) if extra else None
                img = cv2.imdecode(jpeg(scene(self.rig, self.mmap, cam, [pos], ex)),
                                   cv2.IMREAD_GRAYSCALE)
                truth[(cam, k)] = rest_ball._project(self.rig, cam, pos)[0]
                cands[cam] = fast_track.crop_candidates(self.refs[cam], img, boxes[cam],
                                                        self.low, self.high)
            for cam, kk, t, c in tr.update(k, cands):
                got[(cam, kk)] = c
                self.cone_back(tr, cam, kk, t, c, path)
        return tr, got, truth

    def cone_back(self, tr, cam, kk, t, c, path):
        """As fast_shot / the live service do: the accepted circle's cone ray
        back to the tracker."""
        from sp1_vision import fast_analysis
        gray = cv2.imdecode(jpeg(scene(self.rig, self.mmap, cam, [path(t)])), cv2.IMREAD_GRAYSCALE)
        o = fast_analysis.cone_ray(self.rig, cam, gray, c, t, kk)
        if o is not None:
            tr.set_ray(kk, cam, o.origin, o.direction)

    def moved(self, path, k, cam):
        return float(np.linalg.norm(path(self.t_of(k, cam)) - self.rest))

    def test_offset_chip_is_tracked_every_period(self):
        path = self.chip()
        tr, got, truth = self.run_tracker(path, 12)
        self.assertEqual(tr.verdict[0], "track", tr.verdict)
        r_m = 0.021335
        for k in range(12):
            for cam in (1, 2):
                if self.moved(path, k, cam) < r_m or (cam, k) not in truth:
                    continue
                u, v = truth[(cam, k)]
                r = rest_ball._expected_radius(self.rig, path(self.t_of(k, cam)))[cam]
                if not fast_track._inside((u, v, r), margin=2.0):
                    continue            # cut by the border: refused on purpose
                self.assertIn((cam, k), got, "cam%d period %d not accepted" % (cam, k))
                c = got[(cam, k)]
                self.assertLess(np.hypot(c[0] - u, c[1] - v), TOL_R * c[2], (cam, k, c, (u, v)))

    def test_slow_putt_seeds_within_the_putt_start_window(self):
        path = self.roll(0.30)
        tr, got, _ = self.run_tracker(path, 80, mode="putt")
        self.assertEqual(tr.verdict[0], "track", tr.verdict)
        first = min(k for _, k in got)
        self.assertLessEqual(self.t_of(first, 1) - self.t_of(0, 1), 0.15)
        tr2, _, _ = self.run_tracker(path, 30, mode="short")
        self.assertEqual(tr2.verdict, ("no shot", "no ball left the rest spot"))

    def test_club_blob_beside_the_ball_is_not_seeded(self):
        path = self.chip()
        (ru, rv), _ = rest_ball._project(self.rig, 1, self.rest)
        r_px = rest_ball._expected_radius(self.rig, self.rest)[1]

        def extra(cam, k, img):
            if k > 3:
                return
            (u, v), _ = rest_ball._project(self.rig, cam, path(self.t_of(k, cam)))
            cv2.circle(img, (int(u - 60), int(v)), int(1.6 * r_px), 200, -1)
            if cam == 1:
                cv2.circle(img, (int(ru), int(rv - 90)), int(r_px), 200, -1)

        tr, got, truth = self.run_tracker(path, 10, extra=extra)
        self.assertTrue(got)
        for key, c in got.items():
            u, v = truth[key]
            self.assertLess(np.hypot(c[0] - u, c[1] - v), TOL_R * c[2], (key, c, (u, v)))

    def test_a_missing_cam2_frame_is_skipped(self):
        path = self.chip()
        tr, got, truth = self.run_tracker(path, 10, drop={(2, 5)})
        for cam in (1, 2):
            self.assertIn((cam, 6), got)
            u, v = truth[(cam, 6)]
            self.assertLess(np.hypot(got[(cam, 6)][0] - u, got[(cam, 6)][1] - v),
                            TOL_R * got[(cam, 6)][2])

    def test_ball_leaving_the_image_ends_tracking(self):
        path = self.chip(speed=6.0, angle_deg=60.0)
        tr, got, truth = self.run_tracker(path, 25)
        self.assertEqual(tr.state, "done")
        self.assertIn(tr.ended_by, ("left the image", "lost"))
        self.assertEqual(tr.verdict[0], "track", tr.verdict)

    def test_no_ball_leaving_is_no_shot_after_the_start_window(self):
        tr, got, _ = self.run_tracker(lambda t: self.rest, 12, mode="short")
        self.assertEqual(tr.verdict, ("no shot", "no ball left the rest spot"))
        self.assertEqual(tr.ended_by, "start window")
        self.assertFalse(got)
        last_k = max(k for k in range(12) if self.t_of(k, 1) - self.t_of(0, 1) <= 0.06 + 1e-9)
        self.assertLessEqual(tr.last_k, last_k + 1)

    def frames_for(self, path, k):
        out = {}
        for cam in (1, 2):
            img = cv2.imdecode(jpeg(scene(self.rig, self.mmap, cam, [path(self.t_of(k, cam))])),
                               cv2.IMREAD_GRAYSCALE)
            out[cam] = img
        return out

    def feed(self, tr, path, k):
        imgs = self.frames_for(path, k)
        boxes = tr.boxes(k)
        acc = tr.update(k, {cam: fast_track.crop_candidates(self.refs[cam], imgs[cam], boxes[cam],
                                                            self.low, self.high) for cam in (1, 2)})
        for cam, kk, t, c in acc:
            self.cone_back(tr, cam, kk, t, c, path)
        return acc

    def test_the_candidate_frame_itself_is_searched(self):
        # arrival jitter puts the candidate a few ms after its frame's grid
        # time (2026-11-29 chips: 2.5 ms); that frame must still count
        path = self.chip(t_l=-0.008)
        tr = fast_track.Tracker(self.rig, self.rest, self.info, "short", self.t_of(0, 1) + 0.0025)
        got = []
        for k in range(4):
            got += self.feed(tr, path, k)
        self.assertEqual(min(k for _, k, _, _ in got), 0, got)

    def test_a_seed_half_a_radius_out_counts(self):
        # 2026-11-29 chip at 70.4 s: the first good pair lay 17 mm from the
        # rest ball (a full radius is 21 mm) and starting a period late put
        # the direction 0.57 deg off; the image offset and the two-period
        # confirmation guard the seed, half a radius in space is enough
        path = self.chip(t_l=-0.0025)
        tr = fast_track.Tracker(self.rig, self.rest, self.info, "short", self.t_of(0, 1))
        got = []
        for k in range(4):
            got += self.feed(tr, path, k)
        self.assertLess(self.moved(path, 0, 1), 0.021335)
        self.assertEqual(min(k for _, k, _, _ in got), 0, got)

    def test_a_seed_with_a_wrong_speed_is_still_confirmed(self):
        # one period's two rays fix the seed's speed badly (both cameras look
        # from nearly one direction; 2026-11-29 chip: 8.5 m/s for ~4.5): the
        # confirmation fits both periods' rays, not the seed's prediction
        path = self.chip()
        tr = fast_track.Tracker(self.rig, self.rest, self.info, "short", self.t_of(0, 1))
        self.feed(tr, path, 0)
        self.feed(tr, path, 1)
        self.assertTrue(tr.pending)
        for h in tr.pending:
            h["v"] = h["v"] * 1.9
        acc = self.feed(tr, path, 2)
        self.assertEqual(tr.state, "tracking")
        keys = sorted((cam, k) for cam, k, _, _ in acc)
        # the seed's periods, plus period 0 from the backfill (13 mm out)
        self.assertTrue({(1, 1), (1, 2), (2, 1), (2, 2)} <= set(keys), keys)

    def test_a_mark_circle_inside_the_ball_is_not_taken(self):
        # 2026-11-29 chips at 70.4 / 81.5 s: once tracking, circles of
        # 28-33 px (the marks inside a ~42 px ball) near the predicted
        # centre were taken; a ball's own circle varies about +-12 %
        path = self.chip()
        tr = fast_track.Tracker(self.rig, self.rest, self.info, "short", self.t_of(0, 1))
        for k in range(5):
            self.feed(tr, path, k)
        self.assertTrue(tr.established())
        k = 5
        imgs = self.frames_for(path, k)
        boxes = tr.boxes(k)
        c1 = [c for c in fast_track.crop_candidates(self.refs[1], imgs[1], boxes[1], self.low, self.high)
              if c[2] > 35]
        (u2, v2), _ = rest_ball._project(self.rig, 2, path(self.t_of(k, 2)))
        r2 = rest_ball._expected_radius(self.rig, path(self.t_of(k, 2)))[2]
        mark = (u2 + 6.0, v2 - 4.0, 0.76 * r2)
        acc = tr.update(k, {1: c1, 2: [mark]})
        self.assertNotIn(2, [cam for cam, _, _, _ in acc], acc)
        self.assertIn(1, [cam for cam, _, _, _ in acc], acc)

    def test_a_putt_takes_no_circle_overlapping_its_rest_image(self):
        # owner 2026-12-02 ("hier ist mein okay", step 2): while a slow putt
        # overlaps its own rest image in the reference its difference is a
        # crescent, Hough circles land 5-25 px off and seeded a 0.46 m/s
        # putt at 4-5 m/s (2026-11-27c); a putt's circles count from two
        # rest radii out (the launch track is pinned to the rest ball
        # instead, fast_analysis.finish)
        path = self.roll(0.5)
        tr, got, truth = self.run_tracker(path, 30, mode="putt")
        self.assertEqual(tr.state, "tracking")
        for (cam, k), c in got.items():
            (ru, rv), _ = rest_ball._project(self.rig, cam, self.rest)
            r = rest_ball._expected_radius(self.rig, self.rest)[cam]
            self.assertGreaterEqual(np.hypot(c[0] - ru, c[1] - rv), 2.0 * r, (cam, k, c))
            u, v = truth[(cam, k)]
            self.assertLess(np.hypot(c[0] - u, c[1] - v), TOL_R * c[2], (cam, k, c, (u, v)))
        first = min(k for _, k in got)
        self.assertLess(self.moved(path, first, 1), 0.06, first)

    def test_stop_ends_with_a_verdict(self):
        path = self.chip()
        tr, got, _ = self.run_tracker(path, 5)
        self.assertEqual(tr.state, "tracking")
        tr.stop("frames ended")
        self.assertEqual((tr.state, tr.ended_by), ("done", "frames ended"))
        self.assertEqual(tr.verdict[0], "track")
        tr.stop("again")
        self.assertEqual(tr.ended_by, "frames ended")

    def test_cap_ends_tracking(self):
        path = self.roll(0.5)
        tr, got, _ = self.run_tracker(path, 100, mode="putt")
        self.assertEqual(tr.ended_by, "cap")
        self.assertEqual(tr.verdict[0], "track", tr.verdict)
        t_end = self.t_of(tr.last_k, 1) - self.t_of(0, 1)
        # owner 2026-12-02: putts judged within 0.02 m/s under 1 m/s, so
        # 0.3 s of travel is enough and keeps putts under 2 s
        self.assertGreaterEqual(t_end, 0.30 - 1e-9)
        self.assertLess(t_end, 0.30 + PERIOD + 1e-9)


if __name__ == "__main__":
    unittest.main()
