"""fast_analysis: tracked circles to cone rays, the direct fit, launch and
the shot gate (fast live analysis design 2026-12-01)."""

import json
import math
import unittest

import cv2
import numpy as np

from sp1_vision import ball_pair, ball_track, fast_analysis, fast_track, mark_map
from sp1_vision import shot_message, shot_times, stereo_geometry, strobe_shot
from sp1_vision.tests.test_fast_track import jpeg, on_roll_plane, scene


class Rendered(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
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
        return shot_times.frame_time_s(k, cam, self.info)

    def track(self, path, n, mode):
        """(rays, n_refused, tracker) after n periods (or the tracker's end)."""
        tr = fast_track.Tracker(self.rig, self.rest, self.info, mode, self.t_of(0, 1))
        rays, refused = [], 0
        for k in range(n):
            if tr.state == "done":
                break
            boxes = tr.boxes(k)
            imgs, cands = {}, {}
            for cam in (1, 2):
                imgs[cam] = cv2.imdecode(jpeg(scene(self.rig, self.mmap, cam,
                                                    [path(self.t_of(k, cam))])),
                                         cv2.IMREAD_GRAYSCALE)
                cands[cam] = fast_track.crop_candidates(self.refs[cam], imgs[cam], boxes[cam],
                                                        self.low, self.high)
            for cam, kk, t, c in tr.update(k, cands):
                # a confirmed seed returns the previous period's circles too
                gray = imgs[cam] if kk == k else cv2.imdecode(
                    jpeg(scene(self.rig, self.mmap, cam, [path(t)])), cv2.IMREAD_GRAYSCALE)
                o = fast_analysis.cone_ray(self.rig, cam, gray, c, t, kk)
                if o is None:
                    refused += 1
                else:
                    rays.append(o)
        return rays, refused, tr

    def chip_path(self, speed=4.5, angle=30.0, t_l=-0.002):
        up, e1 = self.floor.up, self.floor.basis()[:, 0]
        v0 = speed * (math.cos(math.radians(angle)) * e1 + math.sin(math.radians(angle)) * up)

        def path(t):
            tau = max(0.0, t - t_l)
            return self.rest + v0 * tau - 0.5 * ball_track.G_MPS2 * up * tau * tau
        return path, v0, t_l

    def test_rendered_chip_is_sent_with_estimated_spin(self):
        path, v0, t_l = self.chip_path()
        rays, refused, tr = self.track(path, 12, "short")
        verdict = tr.verdict or ("track", tr.circles)
        res = fast_analysis.finish(rays, refused, self.rest, True, self.t_of(0, 1),
                                   self.floor, verdict)
        ok, why = shot_message.sendable(res)
        self.assertTrue(ok, res["status"])
        la = res["launch"]
        up = self.floor.up
        v_true = v0 - ball_track.G_MPS2 * up * (la["t_s"] - t_l)
        self.assertLess(abs(la["speed_mps"] / np.linalg.norm(v_true) - 1.0), 0.02)
        true_angle = math.degrees(math.asin(float(v_true @ up) / np.linalg.norm(v_true)))
        self.assertLess(abs(la["launch_deg"] - true_angle), 1.0)
        self.assertEqual(shot_message.ball_data(res)[1], "estimated")
        self.assertIn("fit", res["timing"])

    def test_rendered_putt_is_rolling(self):
        e1 = self.floor.basis()[:, 0]
        rays, refused, tr = self.track(lambda t: self.rest + 0.8 * max(0.0, t + 0.002) * e1,
                                       25, "putt")
        res = fast_analysis.finish(rays, refused, self.rest, True, self.t_of(0, 1),
                                   self.floor, ("track", tr.circles))
        self.assertTrue(res["status"].startswith("rolling:"), res["status"])
        self.assertEqual(shot_message.ball_data(res)[1], "none")

    def test_no_shot_verdict_is_rejected_without_fitting(self):
        res = fast_analysis.finish([], 0, self.rest, True, 0.0, self.floor,
                                   ("no shot", "no ball left the rest spot"))
        self.assertEqual(res["status"], "rejected: no ball left the rest spot")
        self.assertIsNone(res["track"])
        self.assertFalse(shot_message.sendable(res)[0])

    def test_scattered_rays_are_rejected_without_the_peel(self):
        # a tracker that followed clutter (2026-11-29 chips at 22.9 s: 0
        # images passed the centre check, after 3.3 s of leave-one-out
        # peeling): a median across residual of several mm rejects at once
        path, v0, t_l = self.chip_path()
        rng = np.random.RandomState(5)
        c2 = stereo_geometry.camera2_centre_in_camera1(self.rig)
        rays = []
        for k in range(1, 9):
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, c2, 0.001)):
                t = self.t_of(k, 1) + dt
                p = path(t)
                d = (p - origin) / np.linalg.norm(p - origin)
                a = np.cross(d, rng.normal(size=3))
                q = p + 0.008 * a / np.linalg.norm(a)
                rays.append(ball_track.Obs(t, cam, origin, q - origin, k=k,
                                           ref=(cam, k, (0.0, 0.0, 40.0))))
        res = fast_analysis.finish(rays, 0, self.rest, True, self.t_of(0, 1), self.floor,
                                   ("track", []))
        self.assertTrue(res["status"].startswith("rejected: tracked images scatter"), res["status"])
        self.assertNotIn("trajectory", res["timing"])

    def test_one_gross_outlier_does_not_reject_a_chip(self):
        # 2026-11-29: real chips' direct fits had median across 0.87-0.93 mm,
        # one 5-7 mm outlier pulling the plain fit; they must reach the peel
        path, v0, t_l = self.chip_path()
        rng = np.random.RandomState(7)
        c2 = stereo_geometry.camera2_centre_in_camera1(self.rig)
        rays = []
        for k in range(1, 9):
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, c2, 0.001)):
                t = self.t_of(k, 1) + dt
                p = path(t)
                d = (p - origin) / np.linalg.norm(p - origin)
                a = np.cross(d, rng.normal(size=3))
                off = {(5, 1): 0.006, (3, 2): 0.003}.get((k, cam), 0.00035)
                q = p + off * a / np.linalg.norm(a)
                rays.append(ball_track.Obs(t, cam, origin, q - origin, k=k,
                                           ref=(cam, k, (0.0, 0.0, 40.0))))
        res = fast_analysis.finish(rays, 0, self.rest, True, self.t_of(0, 1), self.floor,
                                   ("track", []))
        self.assertTrue(shot_message.sendable(res)[0], res["status"])

    def test_a_crawling_track_is_rejected_without_the_peel(self):
        # 2026-11-29 chips at 3.7 s: something moving at 0.14 m/s followed to
        # the cap, 2.3 s of peel before "launch speed 0.14 m/s"
        e1 = self.floor.basis()[:, 0]
        c2 = stereo_geometry.camera2_centre_in_camera1(self.rig)
        rays = []
        for k in range(1, 25):
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, c2, 0.001)):
                t = self.t_of(k, 1) + dt
                p = self.rest + 0.03 * e1 + 0.12 * (t + 0.002) * e1
                rays.append(ball_track.Obs(t, cam, origin, p - origin, k=k,
                                           ref=(cam, k, (0.0, 0.0, 40.0))))
        res = fast_analysis.finish(rays, 0, self.rest, True, self.t_of(0, 1), self.floor,
                                   ("track", []))
        self.assertTrue(res["status"].startswith("rejected: launch speed"), res["status"])
        self.assertNotIn("trajectory", res["timing"])

    def test_result_json_is_plain(self):
        path, _, _ = self.chip_path()
        rays, refused, tr = self.track(path, 12, "short")
        for verdict in (tr.verdict or ("track", tr.circles), ("no shot", "lost before 6 images")):
            res = fast_analysis.finish(rays, refused, self.rest, True, self.t_of(0, 1),
                                       self.floor, verdict)
            text = json.dumps(fast_analysis.result_json(res))
            self.assertIn("status", text)


class ConeCrops(unittest.TestCase):
    """Cone fits on a crop with the principal point moved (they run in
    worker processes; a whole frame would cost a megabyte per circle)."""

    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.mmap = mark_map.load_map()

    def frame(self, xyz):
        from sp1_vision.tests.render_ball import render_ball
        img = render_ball(self.mmap, self.rig.k1, self.rig.d1, xyz, np.eye(3), background=15)
        p, _ = cv2.projectPoints(np.asarray(xyz, float).reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                                 self.rig.k1, self.rig.d1)
        u, v = p.reshape(2)
        r = 917 * 0.021335 / float(np.linalg.norm(xyz))
        return img, (u + 2.5, v - 1.5, 0.93 * r)

    def test_cone_on_a_crop_matches_the_full_frame(self):
        from sp1_vision import sphere_fit
        for xyz in ([-0.1, 0.05, 0.45], [0.2, -0.1, 0.5], [0.0, 0.08, 0.40]):
            img, c = self.frame(np.array(xyz))
            full = sphere_fit.refine_ball_cone(img, c[0], c[1], c[2], self.rig.k1, self.rig.d1)
            crop = fast_analysis.cone_px(fast_analysis.cone_payload(self.rig, 1, img, c))
            self.assertIsNotNone(full)
            self.assertIsNotNone(crop)
            self.assertLess(max(abs(a - b) for a, b in zip(full, crop)), 0.1, (full, crop))

    def test_cone_workers_hand_back_every_ray(self):
        from concurrent.futures import ThreadPoolExecutor
        img, c = self.frame(np.array([-0.1, 0.05, 0.45]))
        for ex in (None, ThreadPoolExecutor(2)):
            w = fast_analysis.ConeWorkers(ex)
            for k in range(3):
                w.submit(self.rig, 1, img, c, 0.01 * k, k)
            got = w.due(0) + w.wait_all()
            self.assertEqual(sorted(g[1] for g in got), [0, 1, 2])
            self.assertTrue(all(g[4] is not None for g in got))
            self.assertEqual(w.wait_all(), [])
            if ex is not None:
                ex.shutdown()

    def test_due_hands_back_by_submission_period_not_by_speed(self):
        # 2026-12-02 Jetson: the same putt tracked 12 images one run, 5 the
        # next - rays reached the tracker whenever a worker finished. due(p)
        # waits for every circle submitted up to period p and holds back
        # later ones even when they are finished.
        from sp1_vision import fast_analysis as fa

        class Job(object):
            def __init__(self, value, done):
                self.value, self._done, self.waited = value, done, False

            def done(self):
                return self._done

            def result(self, timeout=None):
                self.waited = True
                return self.value

        jobs = []

        class Ex(object):
            def submit(self, fn, payload):
                # the earlier circle is slow, the later one already done
                j = Job((100.0, 100.0, 40.0), done=len(jobs) > 0)
                jobs.append(j)
                return j

        img, c = self.frame(np.array([-0.1, 0.05, 0.45]))
        w = fa.ConeWorkers(Ex())
        w.submit(self.rig, 1, img, c, 0.01, 1, period=1)
        w.submit(self.rig, 2, img, c, 0.02, 2, period=2)
        got = w.due(1)
        self.assertEqual([(g[0], g[1]) for g in got], [(1, 1)])
        self.assertTrue(jobs[0].waited)
        self.assertFalse(jobs[1].waited)
        self.assertEqual([(g[0], g[1]) for g in w.due(2)], [(2, 2)])
        self.assertEqual(w.wait_all(), [])


    def test_a_failed_or_hung_cone_job_is_a_refused_ray(self):
        # final review I2: a worker killed (BrokenProcessPool) or hung must
        # not end or freeze the live service - its circle is refused
        from sp1_vision import fast_analysis as fa
        waits = []

        class Job(object):
            def __init__(self, exc):
                self.exc = exc

            def result(self, timeout=None):
                waits.append(timeout)
                raise self.exc

        class Ex(object):
            def __init__(self):
                self.excs = [RuntimeError("worker died"), TimeoutError()]

            def submit(self, fn, payload):
                return Job(self.excs.pop(0))

        img, c = self.frame(np.array([-0.1, 0.05, 0.45]))
        w = fa.ConeWorkers(Ex())
        w.submit(self.rig, 1, img, c, 0.01, 1)
        w.submit(self.rig, 2, img, c, 0.02, 1)
        got = w.wait_all()
        self.assertEqual([g[4] for g in got], [None, None])
        self.assertEqual(waits, [fa.CONE_TIMEOUT_S] * 2)


class Prepare(unittest.TestCase):
    """The pre-impact work: the crop reference and the refined rest ball from
    frames before t_p only (design "Pre-impact work before the impact")."""

    @classmethod
    def setUpClass(cls):
        from sp1_vision.tests.test_rest_ball import RestBallBase
        RestBallBase.setUpClass.__func__(cls)
        cls.frame = RestBallBase.frame
        f1, f2 = cls.frame(cls, 1, cls.truth), cls.frame(cls, 2, cls.truth)
        later = f1.copy()
        cv2.rectangle(later, (900, 100), (1000, 200), 250, -1)
        b1, b2, bl = (cv2.imencode(".jpg", f)[1] for f in (f1, f2, later))
        ts = np.arange(0.0, 2.0, 0.01)
        cls.t_p = 1.5
        cls.got = {1: [(t, b1 if t < cls.t_p else bl) for t in ts],
                   2: [(t + 0.001, b2) for t in ts]}
        cls.prep = fast_analysis.prepare(cls.rig, cls.got, cls.t_p, cls.truth + [0.0, 0.0, 0.006])

    def test_prepare_uses_only_frames_before_t_p(self):
        p = self.prep
        self.assertLess(float(p.ref1.b[150, 950]), 100.0)       # no square in the reference
        self.assertTrue(p.rest_refined, p.rest_note)
        self.assertLess(float(np.linalg.norm(p.rest_xyz - self.truth)), 0.001)
        self.assertEqual(p.t_p, self.t_p)
        self.assertGreaterEqual(p.cost_s, 0.0)

    def test_the_prep_references_hold_no_rest_ball(self):
        # the rest disc is cleared (fast_track.CropReference.clear_ball):
        # inside it the reference is the surround, not the bright ball
        for cam, ref in ((1, self.prep.ref1), (2, self.prep.ref2)):
            from sp1_vision import rest_ball
            (u, v), _ = rest_ball._project(self.rig, cam, self.prep.rest_xyz)
            r = rest_ball._expected_radius(self.rig, self.prep.rest_xyz)[cam]
            ring = float(np.median(ref.b[int(v - 1.5 * r), int(u - r):int(u + r)]))
            self.assertLess(abs(float(ref.b[int(v), int(u)]) - ring), 15.0, cam)

    def test_a_known_rest_is_reused_not_refined_again(self):
        # refreshes while ready keep the first prep's refined rest (the ball
        # lies still): 0.6 s of the Jetson's prep, 2026-12-04
        from unittest import mock
        from sp1_vision import rest_ball
        with mock.patch.object(rest_ball, "rest_position", side_effect=AssertionError("refined again")):
            p = fast_analysis.prepare(self.rig, self.got, self.t_p, self.truth,
                                      rest=(self.prep.rest_xyz, self.prep.rest_note))
        self.assertTrue(np.array_equal(p.rest_xyz, self.prep.rest_xyz))
        self.assertTrue(p.rest_refined)
        for c in (1, 2):
            self.assertTrue(np.array_equal(p.ref(c).a, self.prep.ref(c).a), c)
            self.assertTrue(np.array_equal(p.ref(c).b, self.prep.ref(c).b), c)

    def test_prep_pickles(self):
        import pickle
        q = pickle.loads(pickle.dumps(self.prep))
        self.assertTrue(np.allclose(q.rest_xyz, self.prep.rest_xyz))
        self.assertEqual(q.ref2.a.shape, self.prep.ref2.a.shape)


if __name__ == "__main__":
    unittest.main()
