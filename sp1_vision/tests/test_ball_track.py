import unittest

import numpy as np

from sp1_vision import ball_track as bt
from sp1_vision import stereo_geometry

PERIOD = 0.01


class SyntheticBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.c2 = stereo_geometry.camera2_centre_in_camera1(cls.rig)
        cls.floor = bt.Floor.default()

    def rays(self, path, n=8, offset=0.001, ranges=None):
        obs = []
        for i in range(n):
            for cam, origin, dt in ((1, np.zeros(3), 0.0),
                                    (2, self.c2, offset)):
                t = i * PERIOD + dt
                p = path(t)
                d = (p - origin) / np.linalg.norm(p - origin)
                rng = None
                if ranges is not None:
                    rng = float(np.linalg.norm(p - origin)) * ranges
                obs.append(bt.Obs(t, cam, origin, d, range_m=rng, k=i))
        return obs


class TestFloor(SyntheticBase):
    def test_plane_point_is_below_camera(self):
        f = self.floor
        pt = f.roll_plane_point()
        self.assertAlmostEqual(float(pt @ f.up),
                               -(f.height_m - bt.BALL_RADIUS_M), places=9)
        self.assertAlmostEqual(float(np.linalg.norm(f.up)), 1.0, places=12)


class TestObsFromPixel(SyntheticBase):
    def test_round_trip_through_both_cameras(self):
        import cv2
        rig = self.rig
        # a few degrees off both optical axes
        p1 = np.array([0.05, -0.03, 0.55])
        p2 = np.asarray(rig.r, float) @ p1 + np.asarray(rig.t_m,
                                                         float).reshape(3)
        for cam, p_cam, K, d, origin in (
                (1, p1, rig.k1, rig.d1, np.zeros(3)),
                (2, p2, rig.k2, rig.d2, self.c2)):
            K = np.asarray(K, float)
            uv = cv2.projectPoints(p_cam.reshape(1, 1, 3), np.zeros(3),
                                   np.zeros(3), K,
                                   np.asarray(d, float))[0].reshape(2)
            radius_px = K[0, 0] * bt.BALL_RADIUS_M / p_cam[2]
            o = bt.obs_from_pixel(rig, cam, uv, radius_px, 0.123, k=4,
                                  ref="x")
            self.assertEqual((o.cam, o.k, o.ref), (cam, 4, "x"))
            self.assertAlmostEqual(o.t, 0.123)
            self.assertLess(np.abs(o.origin - origin).max(), 1e-12)
            self.assertAlmostEqual(o.range_m, p_cam[2], places=9)
            r = p1 - o.origin
            across = r - (r @ o.direction) * o.direction
            self.assertLess(np.linalg.norm(across), 1e-6)
            self.assertGreater(r @ o.direction, 0)


class TestModels(SyntheticBase):
    def test_flight_is_recovered_from_offset_rays(self):
        f = self.floor
        p0 = np.array([0.05, -0.02, 0.50])
        v = np.array([0.8, 2.0, 3.0])

        def path(t):
            return p0 + v * t - 0.5 * bt.G_MPS2 * f.up * t * t
        for ranges in (None, 1.0):
            obs = self.rays(path, ranges=ranges)
            if ranges is not None:  # +-5 % range error, alternating
                for i, o in enumerate(obs):
                    o.range_m *= 1.05 if i % 2 == 0 else 0.95
            tr = bt.fit_track(obs, "flight", 0.0, f)
            tol_p, tol_v = (1e-6, 1e-6) if ranges is None else (5e-4, 1e-2)
            self.assertLess(np.abs(tr.position(0.0) - p0).max(), tol_p)
            self.assertLess(np.abs(tr.velocity(0.0) - v).max(), tol_v)
            self.assertLess(np.abs(tr.velocity(0.03)
                                   - (v - bt.G_MPS2 * f.up * 0.03)).max(),
                            tol_v)

    def _rolling(self, u, w):
        f = self.floor
        c = f.roll_plane_point()
        B = f.basis()
        a = np.array([0.02, 0.45])

        def path(t):
            return c + B @ (a + u * t + w * t * t)
        return path

    def test_rolling_stays_in_the_plane(self):
        f = self.floor
        u = np.array([0.3, 1.2])
        path = self._rolling(u, -0.4 * u / np.linalg.norm(u))
        tr = bt.fit_track(self.rays(path), "rolling", 0.0, f)
        plane = -(f.height_m - bt.BALL_RADIUS_M)
        for t in np.linspace(0, 0.1, 9):
            self.assertLess(abs(tr.position(t) @ f.up - plane), 1e-9)
            self.assertLess(np.abs(tr.position(t) - path(t)).max(), 1e-6)
        self.assertLess(np.abs(tr.velocity(0.0) - f.basis() @ u).max(), 1e-6)

    def test_rolling_allows_a_curved_putt(self):
        f = self.floor
        u = np.array([0.3, 1.2])
        w = np.array([0.5, -0.3])
        path = self._rolling(u, w)
        tr = bt.fit_track(self.rays(path), "rolling", 0.0, f)
        for t in np.linspace(0, 0.08, 9):
            self.assertLess(np.abs(tr.position(t) - path(t)).max(), 1e-6)
        self.assertLess(np.abs(tr.velocity(0.05)
                               - f.basis() @ (u + 2 * w * 0.05)).max(), 1e-6)

    def test_fit_points_matches_fit_track(self):
        f = self.floor
        path = self._rolling(np.array([0.3, 1.2]), np.array([0.1, -0.5]))
        ts = np.arange(8) * PERIOD
        pts = np.array([path(t) for t in ts])
        a = bt.fit_points(ts, pts, "rolling", 0.0, f)
        b = bt.fit_track(self.rays(path), "rolling", 0.0, f)
        self.assertLess(np.abs(a.params - b.params).max(), 1e-6)
        pf = lambda t: np.array([0.0, 0.0, 0.5]) + np.array([1, 2, 3.]) * t \
            - 0.5 * bt.G_MPS2 * f.up * t * t
        a = bt.fit_points(ts, [pf(t) for t in ts], "flight", 0.0, f)
        self.assertLess(np.abs(a.params[:3] - [0, 0, 0.5]).max(), 1e-9)

    def test_loo_flags_a_displaced_ray(self):
        f = self.floor
        path = self._rolling(np.array([0.3, 1.2]), np.array([0.1, -0.5]))
        obs = self.rays(path)
        bad = 5
        o = obs[bad]
        dist = np.linalg.norm(path(o.t) - o.origin)
        axis = np.cross(o.direction, [0.3, 0.9, 0.1])
        axis /= np.linalg.norm(axis)
        ang = 1.5e-3 / dist
        d = o.direction * np.cos(ang) + axis * np.sin(ang)
        obs[bad] = bt.Obs(o.t, o.cam, o.origin, d)
        loo = bt.loo_across_m(obs, "rolling", 0.0, f)
        self.assertGreater(loo[bad], 1.2e-3)
        others = np.delete(loo, bad)
        # the other rays feel the bad one through the 6 free parameters
        # (leverage); 0.1 mm is out of reach with 16 rays, 0.3 mm is a
        # 4x gap to the flagged one
        self.assertLess(others.max(), 3e-4)

    def test_loo_follows_r5_on_the_size_term(self):
        # R17: with both cameras the size term stays out of each refit, so
        # ranges 15 % long (Hough radii read small) cannot move the LOO
        # residuals of exact rays; with one camera it is in, as in the fit.
        f = self.floor
        path = self._rolling(np.array([0.3, 1.2]), np.array([0.1, -0.5]))
        obs = self.rays(path, ranges=1.15)
        self.assertLess(bt.loo_across_m(obs, "rolling", 0.0, f).max(), 1e-7)
        cam1 = [o for o in obs if o.cam == 1]
        self.assertGreater(bt.loo_across_m(cam1, "rolling", 0.0, f).max(), 1e-6)


class TestRankGuard(SyntheticBase):
    def test_too_few_independent_rows_raise(self):
        f = self.floor
        p = np.array([0.0, 0.0, 0.5])
        obs = [bt.Obs(0.0, 1, np.zeros(3), p),
               bt.Obs(0.0, 2, self.c2, p - self.c2)]
        with self.assertRaises(ValueError):
            bt.fit_track(obs, "flight", 0.0, f)
        with self.assertRaises(ValueError):
            bt.fit_points([0.0], [p], "flight", 0.0, f)


class AssocBase(SyntheticBase):
    def setUp(self):
        self.rng = np.random.RandomState(1)
        f = self.floor
        self.B = f.basis()
        self.rest = f.roll_plane_point() + self.B @ np.array([0.02, 0.45])

    def ob(self, p, cam, t, k, ref="ball", noise=0.0):
        origin = np.zeros(3) if cam == 1 else self.c2
        r = p - origin
        rng = float(np.linalg.norm(r)) * (1 + noise * self.rng.randn())
        return bt.Obs(t, cam, origin, r / np.linalg.norm(r), range_m=rng,
                      k=k, ref=ref)

    def chip(self, v=None):
        f = self.floor
        v = v if v is not None else (0.8 * self.B[:, 0] + 0.5 * self.B[:, 1]
                                     + 2.0 * f.up)
        return lambda t: self.rest + v * t - 0.5 * bt.G_MPS2 * f.up * t * t

    def ball_obs(self, path, ks, cams=(1, 2), noise=0.0):
        out = []
        for k in ks:
            for cam in cams:
                t = k * PERIOD + (0.0 if cam == 1 else 0.001)
                out.append(self.ob(path(t), cam, t, k, "ball", noise))
        return out

    def clutter(self, points, ks):
        out = []
        for k in ks:
            for cam in (1, 2):
                t = k * PERIOD + (0.0 if cam == 1 else 0.001)
                for j, q in enumerate(points):
                    out.append(self.ob(q, cam, t, k, "clutter%d" % j))
        return out


class TestAssociate(AssocBase):
    def test_clutter_and_a_second_object_are_left_out(self):
        f = self.floor
        path = self.chip()
        ks = range(1, 9)
        obs = self.ball_obs(path, ks)
        obs += self.clutter([self.rest + np.array([-0.15, 0.0, 0.2]),
                             self.rest + np.array([0.2, -0.05, 0.1])], ks)
        e1 = self.B[:, 0]
        for k in ks:  # second object, 300 mm away, 0.5 m/s
            for cam in (1, 2):
                t = k * PERIOD + (0.0 if cam == 1 else 0.001)
                q = self.rest - 0.3 * e1 + 0.5 * self.B[:, 1] * t
                obs.append(self.ob(q, cam, t, k, "second"))
        tr, kept, info = bt.associate(obs, self.rest, 0.0, f)
        self.assertEqual(sorted(set(o.ref for o in kept)), ["ball"])
        self.assertEqual(len(kept), 16)
        self.assertEqual(info["model"], "flight")
        self.assertEqual(info["cameras"], {"cam1", "cam2"})
        self.assertLess(np.abs(tr.velocity(0.0) - (0.8 * e1
                        + 0.5 * self.B[:, 1] + 2 * f.up)).max(), 1e-3)

    def test_late_clutter_does_not_extend_the_track(self):
        f = self.floor
        path = self.chip()
        obs = self.ball_obs(path, range(1, 7))
        # clutter at the place the ball passes in period 3, present in all
        # periods, plus a static highlight
        obs += self.clutter([path(3 * PERIOD),
                             self.rest + np.array([-0.1, 0.0, 0.25])],
                            range(1, 12))
        tr, kept, info = bt.associate(obs, self.rest, 0.0, f)
        self.assertLessEqual(max(o.k for o in kept), 6)
        self.assertTrue(all(o.ref == "ball" for o in kept))

    def test_one_camera_only(self):
        f = self.floor
        v = 0.8 * self.B[:, 0] + 0.5 * self.B[:, 1] + 2.0 * f.up
        path = self.chip(v)
        obs = self.ball_obs(path, range(1, 9), cams=(1,), noise=0.02)
        tr, kept, info = bt.associate(obs, self.rest, 0.0, f)
        self.assertEqual(info["cameras"], {"cam1"})
        L = bt.launch(tr, self.rest)
        vt = v - bt.G_MPS2 * f.up * L["t_s"]
        self.assertLess(abs(L["speed_mps"] / np.linalg.norm(vt) - 1), 0.03)

    def test_a_uniform_range_bias_does_not_matter(self):
        f = self.floor
        e1 = self.B[:, 0]
        v = 0.8 * e1 + 0.5 * self.B[:, 1] + 2.0 * f.up
        ks = range(1, 9)
        obs = self.ball_obs(self.chip(v), ks)
        obs += self.clutter([self.rest + np.array([-0.15, 0.0, 0.2]),
                             self.rest + np.array([0.2, -0.05, 0.1])], ks)
        for bias in (1.05, 1.15):
            for o in obs:
                o.range_m *= bias
            tr, kept, info = bt.associate(obs, self.rest, 0.0, f)
            for o in obs:
                o.range_m /= bias
            self.assertEqual(sorted(set(o.ref for o in kept)), ["ball"])
            self.assertEqual(len(kept), 16)
            L = bt.launch(tr, self.rest)
            vt = v - bt.G_MPS2 * f.up * L["t_s"]
            self.assertLess(abs(L["speed_mps"] / np.linalg.norm(vt) - 1),
                            0.01)

    def test_a_landing_chip_is_cut_at_the_floor(self):
        f = self.floor
        vz = 1.2
        vh = 0.6 * self.B[:, 0] + 0.5 * self.B[:, 1]
        v = vh + vz * f.up
        t_land = 2 * vz / bt.G_MPS2
        flight = self.chip(v)

        def path(t):
            if t <= t_land:
                return flight(t)
            return self.rest + vh * t_land + 0.7 * vh * (t - t_land)
        obs = self.ball_obs(path, range(1, 34))
        tr, kept, info = bt.associate(obs, self.rest, 0.0, f)
        self.assertEqual(info["model"], "flight")
        self.assertIsNotNone(info["landed_at"])
        self.assertLess(abs(info["landed_at"] - t_land), PERIOD)
        self.assertLessEqual(max(o.t for o in kept), info["landed_at"])
        self.assertLess(np.abs(tr.velocity(0.0) - v).max(), 0.02)


class TestFitTracked(AssocBase):
    """fit_tracked: associate's result without the consensus (fast live
    analysis design 2026-12-01), for rays a tracker already picked."""

    def test_matches_associate_on_clean_rays(self):
        path = self.chip()
        obs = self.ball_obs(path, range(1, 9))
        ta, ka, ia = bt.associate(obs, self.rest, 0.0, self.floor)
        tf, kf, inf = bt.fit_tracked(obs, self.rest, 0.0, self.floor)
        self.assertEqual(inf["model"], ia["model"])
        self.assertEqual(inf["n_hyp"], 0)
        la, lf = bt.launch(ta, self.rest), bt.launch(tf, self.rest)
        self.assertLess(abs(lf["speed_mps"] / la["speed_mps"] - 1.0), 0.001)
        self.assertLess(abs(lf["launch_deg"] - la["launch_deg"]), 0.05)
        self.assertEqual(len(kf), len(ka))

    def test_rolling_rays_give_a_rolling_track(self):
        f = self.floor
        v = 0.9 * self.B[:, 0] + 0.2 * self.B[:, 1]
        obs = self.ball_obs(lambda t: self.rest + v * t, range(1, 12))
        tf, kf, inf = bt.fit_tracked(obs, self.rest, 0.0, f)
        self.assertEqual(inf["model"], "rolling")

    def test_too_few_rays_raise(self):
        obs = self.ball_obs(self.chip(), [1])
        with self.assertRaises(ValueError):
            bt.fit_tracked(obs, self.rest, 0.0, self.floor)


class TestRollingPlaneFromRest(AssocBase):
    """2026-11-23, putt of 2026-11-18: the rest ball sat 3.5 mm off the plane
    of the 2026-11-11 floor attitude, and the rolling fit, held to that plane,
    put the putt 20-40 mm short in depth (4 mm of height is ~5x in depth this
    flat). The rolling plane is the one through the rest ball."""

    def test_floor_through_a_point(self):
        f = self.floor
        p = self.rest + 0.004 * f.up
        g = f.through(p)
        self.assertLess(np.abs(g.up - f.up).max(), 1e-15)
        self.assertAlmostEqual(float(g.roll_plane_point() @ g.up), float(p @ f.up),
                               places=12)

    def test_a_putt_off_the_default_plane_is_found_at_its_depth(self):
        f = self.floor
        rest = self.rest - 0.004 * f.up         # 4 mm lower than the plane
        u = 1.4 * self.B[:, 0] + 0.1 * self.B[:, 1]

        def path(t):
            return rest + u * t - 0.3 * u * t * t
        obs = self.ball_obs(path, range(1, 21))
        tr, kept, info = bt.associate(obs, rest, 0.0, f)
        self.assertEqual(info["model"], "rolling")
        self.assertEqual(len(kept), 40)
        for t in (0.01, 0.1, 0.2):
            self.assertLess(np.abs(tr.position(t) - path(t)).max(), 1e-6)
        self.assertLess(np.abs(bt.across_residuals_m(tr, kept)).max(), 1e-6)


class TestSlidingThenRolling(AssocBase):
    """2026-11-23, putt 3 of 2026-11-18: the ball braked ~3.7 m/s^2 for the
    first ~60 ms and ~2 m/s^2 after (sliding, then rolling); one constant
    deceleration left the first images up to 8 mm off. The rolling model
    has two phases, the switch found by a scan."""

    def putt(self, t_s, a1, a2):
        f = self.floor
        d = self.B[:, 0] * 0.99 + self.B[:, 1] * 0.141
        d /= np.linalg.norm(d)
        v0 = 1.53

        def s(t):
            if t <= t_s:
                return v0 * t - 0.5 * a1 * t * t
            vs = v0 - a1 * t_s
            return v0 * t_s - 0.5 * a1 * t_s * t_s + vs * (t - t_s) \
                - 0.5 * a2 * (t - t_s) ** 2
        return lambda t: self.rest + d * s(t), d

    def test_two_phases_are_recovered(self):
        path, d = self.putt(0.06, 3.7, 2.0)
        obs = self.ball_obs(path, range(0, 25))
        tr = bt.fit_rolling(obs, 0.0, self.floor)
        self.assertIsNotNone(tr.t_switch)
        self.assertLess(abs(tr.t_switch - 0.06), 0.005)
        self.assertLess(bt.across_residuals_m(tr, obs).max(), 1e-4)
        self.assertLess(abs(float(tr.velocity(0.0) @ d) - 1.53), 0.02)
        one = bt.fit_track(obs, "rolling", 0.0, self.floor, 0.0)
        self.assertGreater(bt.across_residuals_m(one, obs).max(), 5e-4)

    def test_a_plain_roll_is_unchanged(self):
        path, d = self.putt(1.0, 2.0, 2.0)          # one phase only
        obs = self.ball_obs(path, range(0, 25))
        tr = bt.fit_rolling(obs, 0.0, self.floor)
        self.assertLess(bt.across_residuals_m(tr, obs).max(), 1e-7)
        for t in (0.0, 0.1, 0.2):
            self.assertLess(np.abs(tr.position(t) - path(t)).max(), 1e-6)

    def noisy_obs(self, path, ks, sigma, seed):
        """Rays to the path's points displaced by isotropic noise sigma (m),
        both cameras, ranges to the displaced points."""
        rng = np.random.RandomState(seed)
        out = []
        for k in ks:
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, self.c2, 0.001)):
                t = k * PERIOD + dt
                x = path(t) + rng.normal(0.0, sigma, 3)
                out.append(bt.Obs(t, cam, origin, x - origin,
                                  range_m=float(np.linalg.norm(x - origin)),
                                  k=k))
        return out

    def test_a_plain_roll_has_no_switch(self):
        # I2 / R33: the two-phase model nests the one-phase one, so a switch
        # always lowers the residual; on a plain roll it must not be kept
        path, d = self.putt(1.0, 2.0, 2.0)          # one phase only
        tr = bt.fit_rolling(self.ball_obs(path, range(0, 25)), 0.0, self.floor)
        self.assertIsNone(tr.t_switch)               # noise-free
        for seed in range(5):
            obs = self.noisy_obs(path, range(0, 25), 0.0003, seed)
            tr = bt.fit_rolling(obs, 0.0, self.floor, 0.0)
            self.assertIsNone(tr.t_switch, "seed %d: switch at %s" % (
                seed, tr.t_switch))
            self.assertEqual(len(tr.params), 6)

    def test_a_real_slide_is_found_through_noise(self):
        path, d = self.putt(0.06, 3.7, 2.0)
        for seed in range(5):
            obs = self.noisy_obs(path, range(0, 25), 0.0003, seed)
            tr = bt.fit_rolling(obs, 0.0, self.floor, 0.0)
            self.assertIsNotNone(tr.t_switch, "seed %d" % seed)
            self.assertLess(abs(tr.t_switch - 0.06), 2 * PERIOD)

    def test_too_few_periods_for_two_phases(self):
        path, d = self.putt(0.02, 3.7, 2.0)
        obs = self.ball_obs(path, range(0, 5))
        tr = bt.fit_rolling(obs, 0.0, self.floor)
        self.assertIsNone(tr.t_switch)
        self.assertEqual(len(tr.params), 6)

    def test_loo_keeps_the_switch(self):
        path, d = self.putt(0.06, 3.7, 2.0)
        obs = self.ball_obs(path, range(0, 25))
        tr = bt.fit_rolling(obs, 0.0, self.floor)
        loo = bt.loo_across_m(obs, "rolling", 0.0, self.floor, t_switch=tr.t_switch)
        self.assertLess(loo.max(), 2e-4)

    # the batched fits (2026-12-02, a putt's finish was ~1400 lstsq calls)
    # must give what one fit per set gives
    def _loo_one_by_one(self, obs, model, t_switch=None, free=False):
        out = []
        for i, o in enumerate(obs):
            rest = obs[:i] + obs[i + 1:]
            tr = bt.fit_track(rest, model, 0.0, self.floor, bt._size_weight(rest),
                              t_switch, free)
            out.append(bt.across_residuals_m(tr, [o])[0])
        return np.array(out)

    def test_batched_loo_equals_one_refit_per_ray(self):
        path, d = self.putt(0.06, 3.7, 2.0)
        obs = self.noisy_obs(path, range(0, 25), 0.0003, 1)
        cam1 = [o for o in obs if o.cam == 1]           # the size term in
        lone2 = cam1 + [obs[11]]                        # one cam-2 ray: its refit has the term
        for o_set, model, ts, free in ((obs, "rolling", 0.06, False),
                                       (obs, "rolling", None, True),
                                       (obs, "rolling", 0.07, True),
                                       (obs, "flight", None, False),
                                       (cam1, "rolling", 0.06, False),
                                       (lone2, "rolling", None, False)):
            got = bt.loo_across_m(o_set, model, 0.0, self.floor, ts, free)
            want = self._loo_one_by_one(o_set, model, ts, free)
            self.assertLess(np.abs(got - want).max(), 1e-10, (model, ts, free))

    def test_batched_loo_raises_on_a_rank_deficient_refit(self):
        p = self.rest + np.array([0.0, 0.0, 0.0])
        obs = [bt.Obs(0.0, 1, np.zeros(3), p), bt.Obs(0.0, 2, self.c2, p - self.c2),
               bt.Obs(0.01, 1, np.zeros(3), p + 0.01), bt.Obs(0.01, 2, self.c2, p + 0.01 - self.c2)]
        with self.assertRaises(ValueError):
            bt.loo_across_m(obs, "flight", 0.0, self.floor)

    def test_batched_switch_scan_equals_one_fit_per_switch(self):
        path, d = self.putt(0.06, 3.7, 2.0)
        for seed, free in ((0, False), (1, True), (2, False)):
            obs = self.noisy_obs(path, range(0, 25), 0.0003, seed)
            got = bt.fit_rolling(obs, 0.0, self.floor, 0.0, free=free)
            first = {}
            for o in sorted(obs, key=lambda o: o.t):
                first.setdefault(bt._period(o), o.t)
            per = sorted(first, key=lambda p: first[p])
            best = None
            for ts in np.arange(first[per[bt.MIN_PHASE_PERIODS - 1]],
                                first[per[-bt.MIN_PHASE_PERIODS]], bt.SWITCH_STEP_S):
                tr = bt.fit_track(obs, "rolling", 0.0, self.floor, 0.0, float(ts), free)
                rss = float(np.sum(bt.across_residuals_m(tr, obs) ** 2))
                if best is None or rss < best[0]:
                    best = (rss, tr)
            self.assertIsNotNone(got.t_switch, seed)
            self.assertEqual(got.t_switch, best[1].t_switch)
            self.assertLess(np.abs(got.params - best[1].params).max(), 1e-10)


class TestSharedSolves(unittest.TestCase):
    """2026-12-04: the switch scan and the leave-one-out refits were one
    batched SVD of every full system - 0.6 of a slow putt's 0.8 s finish on
    the Jetson. They share most of their system, so one QR serves them all;
    each must give lstsq's answer."""

    def system(self, m=60, p=8, seed=0):
        rng = np.random.RandomState(seed)
        return rng.normal(size=(m, p)), rng.normal(size=m)

    def test_leave_out_solutions_are_lstsq_without_those_rows(self):
        A, b = self.system()
        sets = [np.arange(3 * i, 3 * i + 3) for i in range(20)] + [np.array([0, 1, 2, 59])]
        X, full = bt._loo_solve(A, b, sets)
        self.assertTrue(full.all())
        for x, rows in zip(X, sets):
            keep = np.setdiff1d(np.arange(len(b)), rows)
            want = np.linalg.lstsq(A[keep], b[keep], rcond=None)[0]
            self.assertLess(np.abs(x - want).max(), 1e-10)

    def test_a_leave_out_set_that_loses_the_rank_is_flagged(self):
        A, b = self.system()
        A[:, 7] = 0.0
        A[5, 7] = 1.0          # only row 5 sees the last unknown
        X, full = bt._loo_solve(A, b, [np.array([3, 4, 5]), np.array([6, 7, 8])])
        self.assertEqual(list(full), [False, True])

    def test_switch_solutions_are_lstsq_of_each_system(self):
        A0, b = self.system(p=6)
        rng = np.random.RandomState(1)
        Aqs = rng.normal(size=(5, len(b), 2))
        Aqs[2, 40:] = 0.0      # a switch late in the path: rows without the term
        X, full = bt._switch_solve(A0, Aqs, b)
        self.assertTrue(full.all())
        for x, Aq in zip(X, Aqs):
            want = np.linalg.lstsq(np.hstack([A0, Aq]), b, rcond=None)[0]
            self.assertLess(np.abs(x - want).max(), 1e-10)

    def test_a_switch_without_its_term_is_flagged(self):
        A0, b = self.system(p=6)
        Aqs = np.zeros((2, len(b), 2))
        Aqs[1] = np.random.RandomState(2).normal(size=(len(b), 2))
        X, full = bt._switch_solve(A0, Aqs, b)
        self.assertEqual(list(full), [False, True])


class TestFreeRolling(AssocBase):
    """Owner ruling 2026-11-24: where both cameras see the ball the rolling
    path is not pinned to the floor plane; a floor 1-2 mm off the plane
    moved the depth 3-10 mm and the direction 3-6 deg."""

    def sunk_putt(self, drop_m=0.002, t_end=0.24):
        # a decelerating, curving putt whose floor falls drop_m below the
        # plane through the rest ball over t_end, not linearly
        f = self.floor
        d = self.B[:, 0] * 0.99 + self.B[:, 1] * 0.141
        d /= np.linalg.norm(d)
        n = np.cross(f.up, d)

        def path(t):
            s = 1.2 * t - 0.5 * 2.5 * t * t
            h = -drop_m * (t / t_end) ** 2
            return self.rest + d * s + n * 0.2 * t * t + f.up * h
        return path

    def test_free_follows_a_floor_off_the_plane(self):
        path = self.sunk_putt()
        obs = self.ball_obs(path, range(0, 25))
        tr = bt.fit_rolling(obs, 0.0, self.floor, 0.0, free=True)
        self.assertTrue(tr.free)
        self.assertEqual(len(tr.params), 9)
        self.assertIsNone(tr.t_switch)
        for t in (0.0, 0.1, 0.2):
            self.assertLess(np.abs(tr.position(t) - path(t)).max(), 1e-6)
        h = 1e-6
        v_true = (path(0.1 + h) - path(0.1 - h)) / (2 * h)
        self.assertLess(np.abs(tr.velocity(0.1) - v_true).max(), 1e-5)
        # pinned to the plane the same rays miss by millimetres
        pinned = bt.fit_rolling(obs, 0.0, self.floor, 0.0)
        self.assertFalse(pinned.free)
        self.assertGreater(max(np.linalg.norm(pinned.position(t) - path(t))
                               for t in (0.0, 0.1, 0.2)), 0.001)

    def test_free_keeps_the_switch_rule(self):
        path, d = TestSlidingThenRolling.putt(self, 0.06, 3.7, 2.0)
        obs = self.ball_obs(path, range(0, 25))
        tr = bt.fit_rolling(obs, 0.0, self.floor, 0.0, free=True)
        self.assertIsNotNone(tr.t_switch)
        self.assertLess(abs(tr.t_switch - 0.06), 0.005)
        self.assertEqual(len(tr.params), 12)
        self.assertLess(bt.across_residuals_m(tr, obs).max(), 1e-4)
        path, d = TestSlidingThenRolling.putt(self, 1.0, 2.0, 2.0)
        for seed in range(5):
            obs = TestSlidingThenRolling.noisy_obs(self, path, range(0, 25), 0.0003, seed)
            tr = bt.fit_rolling(obs, 0.0, self.floor, 0.0, free=True)
            self.assertIsNone(tr.t_switch, "seed %d: switch at %s" % (seed, tr.t_switch))
            self.assertEqual(len(tr.params), 9)

    def test_free_needs_both_cameras_in_enough_periods(self):
        path = self.sunk_putt()
        self.assertTrue(bt.free_rolling(self.ball_obs(path, range(0, 25))))
        self.assertFalse(bt.free_rolling(self.ball_obs(path, range(0, 25), cams=(1,))))
        few = self.ball_obs(path, range(0, bt.FREE_MIN_PERIODS - 1))
        few += self.ball_obs(path, range(10, 25), cams=(1,))
        self.assertFalse(bt.free_rolling(few))
        enough = self.ball_obs(path, range(0, bt.FREE_MIN_PERIODS))
        enough += self.ball_obs(path, range(10, 25), cams=(1,))
        self.assertTrue(bt.free_rolling(enough))

    def test_points_loo_and_launch_on_a_free_track(self):
        f = self.floor
        path = self.sunk_putt()
        ks = range(0, 25)
        obs = self.ball_obs(path, ks)
        a = bt.fit_track(obs, "rolling", 0.0, f, 0.0, free=True)
        ts = [k * PERIOD for k in ks]
        b = bt.fit_points(ts, [path(t) for t in ts], "rolling", 0.0, f, free=True)
        self.assertTrue(b.free)
        self.assertLess(np.abs(a.params - b.params).max(), 1e-6)
        self.assertLess(bt.loo_across_m(obs, "rolling", 0.0, f, free=True).max(), 1e-7)
        L = bt.launch(a, self.rest)
        self.assertLess(abs(L["t_s"]), 0.0005)
        self.assertAlmostEqual(L["speed_mps"], 1.2, delta=0.002)

    def test_free_is_rolling_only(self):
        f = self.floor
        with self.assertRaises(ValueError):
            bt.Track("flight", np.zeros(9), 0.0, f, free=True)
        with self.assertRaises(ValueError):
            bt.Track("rolling", np.zeros(6), 0.0, f, free=True)
        bt.Track("rolling", np.zeros(12), 0.0, f, t_switch=0.05, free=True)


class TestChooseModel(AssocBase):
    def test_putt_is_rolling_chip_is_flight(self):
        f = self.floor
        ts = np.arange(1, 9) * PERIOD
        c = f.roll_plane_point()
        putt = [self.rest + self.B @ (np.array([0.3, 1.2]) * t) for t in ts]
        self.assertEqual(bt.choose_model(putt, ts, f), "rolling")
        chip = self.chip()
        self.assertEqual(bt.choose_model([chip(t) for t in ts], ts, f),
                         "flight")
        # a slow lob in the plane's height band still has vertical speed
        lob = [self.rest + (0.5 * t) * f.up for t in ts]
        self.assertEqual(bt.choose_model(lob, ts, f), "flight")


class TestLaunch(AssocBase):
    def _track(self, v):
        f = self.floor
        params = np.concatenate([self.rest, v])
        return bt.Track("flight", params, 0.0, f)

    def _horiz(self, sign_x, deg_towards_unit):
        f = self.floor
        z = np.array([0.0, 0.0, 1.0])
        z = z - (z @ f.up) * f.up
        z /= np.linalg.norm(z)
        a = np.radians(deg_towards_unit)
        return sign_x * np.cos(a) * self.B[:, 0] - np.sin(a) * z

    def test_launch_signs(self):
        f = self.floor
        s = 30.0
        vh = self.B[:, 0]
        v = 5.0 * (np.cos(np.radians(s)) * vh + np.sin(np.radians(s)) * f.up)
        L = bt.launch(self._track(v), self.rest)
        self.assertAlmostEqual(L["launch_deg"], 30.0, delta=0.5)
        self.assertAlmostEqual(L["direction_deg"], 0.0, delta=0.5)
        for sign, want in ((1, 5.0), (-1, -5.0)):
            v = 5.0 * (np.cos(np.radians(30)) * self._horiz(sign, 5.0)
                       + np.sin(np.radians(30)) * f.up)
            L = bt.launch(self._track(v), self.rest)
            self.assertAlmostEqual(L["direction_deg"], want, delta=0.3)
            self.assertAlmostEqual(L["launch_deg"], 30.0, delta=0.5)
        # the start: the path leaves the rest position at tau 0
        self.assertLess(abs(L["t_s"]), 0.001)

    def test_slow_two_phase_putt(self):
        # I1: a slow putt's sliding quadratic, extrapolated past the switch,
        # turns round and passes the rest ball again ~2v/a later; launch must
        # follow the switch and stay near the impact. The path misses the
        # rest ball by 1 mm and curves slightly (the sign that failed).
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        v0, a1, a2, ts, lat0, lat_w = 0.7, 3.7, 2.0, 0.08, 0.001, -0.01
        params = np.array([qr[0], qr[1] + lat0, v0, 0.0, -0.5 * a1, lat_w,
                           0.5 * (a1 - a2), 0.0])
        tr = bt.Track("rolling", params, 0.0, f, t_switch=ts)

        def true(t):        # the same putt written out, not through the module
            s = v0 * t - 0.5 * a1 * t * t
            if t > ts:
                s += 0.5 * (a1 - a2) * (t - ts) ** 2
            return self.rest + self.B @ np.array([s, lat0 + lat_w * t * t])
        L = bt.launch(tr, self.rest)
        # the start, where true(t) is closest to the rest ball, not the
        # return ~2 v0 / a1 = 0.38 s later
        t_true = min(np.arange(-0.01, 0.2, 1e-5),
                     key=lambda t: np.linalg.norm(true(t) - self.rest))
        self.assertLess(abs(L["t_s"] - t_true), 0.001)
        self.assertAlmostEqual(L["speed_mps"], v0, delta=0.005)

    def test_putt_speed_is_read_at_the_start(self):
        # owner ruling 2026-11-24 (review M2): a putt braking 3.7 m/s^2 read
        # at the sphere exit gave 0.918 for 1.0 m/s; the start gives 1.0
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        v0, a1, tl = 1.0, 3.7, 0.004
        d = np.array([0.96, 0.28])
        # s(tau) = v0 (tau - tl) - a1/2 (tau - tl)^2 along d, written in tau
        q0 = qr + d * (-v0 * tl - 0.5 * a1 * tl * tl)
        u = d * (v0 + a1 * tl)
        w = d * (-0.5 * a1)
        tr = bt.Track("rolling", np.concatenate([q0, u, w]), 0.0, f)
        L = bt.launch(tr, self.rest)
        self.assertLess(abs(L["t_s"] - tl), 0.0005)
        self.assertAlmostEqual(L["speed_mps"], v0, delta=0.003)
        self.assertAlmostEqual(L["launch_deg"], 0.0, delta=0.01)

    def test_a_motionless_track_does_not_divide_by_zero(self):
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        tr = bt.Track("rolling", np.concatenate([qr, np.zeros(4)]), 0.0, f)
        L = bt.launch(tr, self.rest)
        self.assertEqual(L["speed_mps"], 0.0)
        self.assertEqual(L["launch_deg"], 0.0)

    def _curving_putt(self, lat_w):
        # leaves the rest ball along B[:,0] at 0.5 m/s, braking 1 m/s^2
        # (stops 125 mm on, past the chord), and drifts sideways
        # lat_w * tau^2 (the fitted sliding phase)
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        params = np.array([qr[0], qr[1], 0.5, 0.0, -0.5, lat_w])
        return bt.Track("rolling", params, 0.0, f)

    def _chord_deg(self, tr, chord_m):
        # independent: the first sample at chord_m in the floor, its angle
        for t in np.arange(0.0, 1.0, 1e-5):
            h = self.B.T @ (tr.position(t) - self.rest)
            if np.hypot(*h) >= chord_m:
                return -np.degrees(np.arctan2(h[1], h[0]))
        raise AssertionError("never reached")

    def test_rolling_direction_is_the_chord_from_the_rest_ball(self):
        # 2026-11-27c: the start direction of a slow putt read from the
        # fitted velocity at the start swung by 4-13 deg between plane and
        # free fits; the line from the rest ball through the path a few cm
        # on does not depend on how the fit extrapolates before the first
        # image. Owner 2026-11-27: "mach die erste".
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest)
        want = self._chord_deg(tr, bt.LAUNCH_CHORD_M)
        self.assertAlmostEqual(L["direction_deg"], want, delta=0.05)
        # and not the velocity at the start (heading 0 there)
        self.assertGreater(abs(want), 1.0)

    def test_the_chord_reaches_80_mm(self):
        # 2026-12-02 (owner: "alles was uns voran bringt"): over 40 mm the
        # fast path and the reference read putts up to 1.34 deg apart from
        # rays 0.1-0.2 mm apart, and the reference itself moved up to 1 deg
        # between 40 and 80 mm; over 80 mm the two agree within 0.39 deg
        # (13 bench putts), and a 0.4 m/s putt still covers it in 0.3 s
        self.assertEqual(bt.LAUNCH_CHORD_M, 0.08)
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest)
        self.assertAlmostEqual(L["direction_deg"], self._chord_deg(tr, 0.08), delta=0.05)

    def test_rolling_velocity_points_along_the_chord(self):
        tr = self._curving_putt(-0.2)
        L = bt.launch(tr, self.rest)
        v = L["velocity"]
        self.assertAlmostEqual(float(np.linalg.norm(v)), L["speed_mps"], places=9)
        h = self.B.T @ v
        # against the independent chord, not against direction_deg (review M10)
        self.assertAlmostEqual(-np.degrees(np.arctan2(h[1], h[0])),
                               self._chord_deg(tr, bt.LAUNCH_CHORD_M), delta=0.05)
        self.assertEqual(L["direction_from"], "chord")

    def test_a_straight_putt_keeps_its_direction(self):
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        d = np.array([np.cos(np.radians(4.0)), np.sin(np.radians(4.0))])
        tr = bt.Track("rolling", np.concatenate([qr, 0.6 * d, -1.0 * d]), 0.0, f)
        L = bt.launch(tr, self.rest)
        self.assertAlmostEqual(L["direction_deg"], -4.0, delta=0.05)
        self.assertAlmostEqual(L["speed_mps"], 0.6, delta=0.002)

    def test_a_putt_too_slow_to_reach_the_chord_keeps_the_velocity(self):
        # 0.05 m/s braking 0.5 m/s^2 stops after 2.5 mm and curves; the
        # quadratic then runs back past the rest ball - not a chord. Curved,
        # so a chord taken on the way back differs from the start velocity
        # (review I4: a straight path could not tell them apart)
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        tr = bt.Track("rolling", np.array([qr[0], qr[1], 0.05, 0.0, -0.25, 0.05]), 0.0, f)
        L = bt.launch(tr, self.rest)
        np.testing.assert_allclose(L["velocity"], tr.velocity(L["t_s"]), atol=1e-9)
        self.assertEqual(L["direction_from"], "velocity")

    def test_no_chord_when_the_rest_ball_was_not_refined(self):
        # review I2: from the coarse Hough rest (up to 10 mm off sideways)
        # the chord takes the whole error; the caller says so
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest, chord=False)
        np.testing.assert_allclose(L["velocity"], tr.velocity(L["t_s"]), atol=1e-9)
        self.assertEqual(L["direction_from"], "velocity")

    def test_no_chord_from_a_rest_ball_the_path_misses(self):
        # review I2: a path 10 mm beside the rest ball read -14.5 deg for a
        # putt at 0; 45 mm beside, -89.5 deg
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        for miss in (0.010, 0.045):
            # 1 m/s, so the path does reach LAUNCH_CHORD_M (at 0.5 m/s it
            # stopped at 62 mm and this test could not fail - 2026-12-03)
            tr = bt.Track("rolling", np.array([qr[0], qr[1] + miss, 1.0, 0.0, -1.0, 0.0]), 0.0, f)
            self.assertIsNotNone(bt._rolling_chord(tr, self.rest, 0.0, tr.velocity(0.0)))
            L = bt.launch(tr, self.rest)
            self.assertAlmostEqual(L["direction_deg"], 0.0, delta=0.05)
            self.assertEqual(L["direction_from"], "velocity")

    def test_a_path_a_few_mm_beside_the_rest_ball_takes_the_chord(self):
        # 2026-12-03 putts_fast 12.200 / 55.112: when the first image at the
        # rest ball failed the centre check, the fast fit passed the (correct,
        # refined) rest ball 3.1-4.7 mm away and switched to the velocity,
        # +5.1..+5.9 deg against the chord's 3.0 / 1.6 the reference read;
        # with the right rest ball the paths passed 0.0-4.7 mm away
        self.assertEqual(bt.CHORD_MAX_MISS_M, 0.006)
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        tr = bt.Track("rolling", np.array([qr[0], qr[1] + 0.0045, 1.0, 0.0, -1.0, 0.0]), 0.0, f)
        L = bt.launch(tr, self.rest)
        self.assertEqual(L["direction_from"], "chord")
        self.assertAlmostEqual(L["direction_deg"], self._chord_deg(tr, bt.LAUNCH_CHORD_M), delta=0.05)

    def _path_deg(self, tr, t_a, t_b):
        # independent: the floor-plane line from the path at t_a to it at t_b
        h = self.B.T @ (tr.position(t_b) - tr.position(t_a))
        return -np.degrees(np.arctan2(h[1], h[0]))

    def test_the_whole_path_comes_first_where_its_end_is_known(self):
        # 2026-12-06 A/B: 2-6 px of circle moved the chord's direction by
        # 0.9-4.8 deg (the 80 mm chord rests on the rest ball's depth, which
        # wanders up to 6.6 mm between refinements) while the whole path's
        # moved at most 0.2; against the tape (16 putts) the path read
        # 1.5 deg rms, the chord 1.7
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest, t_end=0.3)
        self.assertEqual(L["direction_from"], "path")
        self.assertAlmostEqual(L["direction_deg"], self._path_deg(tr, L["t_s"], 0.3), delta=0.05)

    def test_without_a_known_end_the_chord_is_taken(self):
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest)
        self.assertEqual(L["direction_from"], "chord")
        self.assertAlmostEqual(L["direction_deg"], self._chord_deg(tr, bt.LAUNCH_CHORD_M), delta=0.05)

    def test_a_short_path_falls_back_to_the_chord(self):
        tr = self._curving_putt(0.2)
        t_end = 0.09        # under PATH_MIN_M of track
        self.assertLess(np.linalg.norm(tr.position(t_end) - tr.position(0.0)), bt.PATH_MIN_M)
        self.assertEqual(bt.launch(tr, self.rest, t_end=t_end)["direction_from"], "chord")

    def test_without_the_chord_the_whole_path_replaces_the_velocity(self):
        # 2026-12-06, 63 putts: those that fell back to the fitted velocity at
        # the start read 2.4-4.8 deg off the line of the whole tracked path;
        # where the chord is not taken (coarse rest ball here) the path is
        tr = self._curving_putt(0.2)
        L = bt.launch(tr, self.rest, chord=False, t_end=0.3)
        self.assertEqual(L["direction_from"], "path")
        self.assertAlmostEqual(L["direction_deg"], self._path_deg(tr, L["t_s"], 0.3), delta=0.05)
        self.assertGreater(abs(self._path_deg(tr, L["t_s"], 0.3)), 1.0)    # not the start heading 0
        h = self.B.T @ L["velocity"]
        self.assertAlmostEqual(-np.degrees(np.arctan2(h[1], h[0])), L["direction_deg"], delta=0.05)
        self.assertAlmostEqual(float(np.linalg.norm(L["velocity"])), L["speed_mps"], places=9)

    def test_a_path_beside_the_rest_ball_takes_the_whole_path(self):
        # the review I2 case (path 10 mm beside the rest ball, no chord) with
        # the tracked end known: the path's own line, not the velocity
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        d = np.array([np.cos(np.radians(4.0)), np.sin(np.radians(4.0))])
        p0 = qr + 0.010 * np.array([-d[1], d[0]])
        tr = bt.Track("rolling", np.concatenate([p0, 1.0 * d, -1.0 * d + [0.0, 0.3]]), 0.0, f)
        L = bt.launch(tr, self.rest, t_end=0.3)
        self.assertEqual(L["direction_from"], "path")
        self.assertAlmostEqual(L["direction_deg"], self._path_deg(tr, L["t_s"], 0.3), delta=0.05)

    def test_a_path_shorter_than_the_minimum_keeps_the_velocity(self):
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        tr = bt.Track("rolling", np.array([qr[0], qr[1], 1.0, 0.0, -1.0, 0.0]), 0.0, f)
        t_end = 0.09        # 81.9 mm: short of PATH_MIN_M
        self.assertLess(np.linalg.norm(tr.position(t_end) - tr.position(0.0)), bt.PATH_MIN_M)
        self.assertEqual(bt.launch(tr, self.rest, chord=False, t_end=t_end)["direction_from"],
                         "velocity")

    def test_a_path_that_turns_back_keeps_the_old_rule(self):
        # the quadratic of a putt that stopped runs back: no line to take
        f = self.floor
        qr = self.B.T @ (self.rest - f.roll_plane_point())
        tr = bt.Track("rolling", np.array([qr[0], qr[1], 1.0, 0.0, -1.0, 0.0]), 0.0, f)
        # stops at 0.5 s 250 mm on; by 0.9 s it has come back to 90 mm
        self.assertEqual(bt.launch(tr, self.rest, chord=False, t_end=0.9)["direction_from"],
                         "velocity")

    def test_a_flight_keeps_the_velocity_direction(self):
        f = self.floor
        v = 3.0 * (np.cos(np.radians(30)) * self._horiz(1, 5.0) + np.sin(np.radians(30)) * f.up)
        L = bt.launch(self._track(v), self.rest)
        np.testing.assert_allclose(L["velocity"], v, atol=1e-6)


class TestPairSampling(unittest.TestCase):
    """2026-11-23: the Jetson ran out of memory on a window with thousands of
    candidates, because every ray pair was listed before 600 were drawn."""

    def test_small_sets_keep_the_exhaustive_draw(self):
        periods = [k // 2 for k in range(40)]
        rng = np.random.RandomState(0)
        got = bt._sample_pairs(periods, rng, bt.MAX_PAIRS)
        rng = np.random.RandomState(0)
        allp = [(i, j) for i in range(40) for j in range(i + 1, 40)
                if periods[i] != periods[j]]
        sel = rng.choice(len(allp), bt.MAX_PAIRS, replace=False)
        self.assertEqual(got, [allp[s] for s in sorted(sel)])

    def test_huge_sets_are_drawn_without_listing_every_pair(self):
        n = 30000                     # 450 million pairs if listed
        periods = [k // 4 for k in range(n)]
        got = bt._sample_pairs(periods, np.random.RandomState(1), bt.MAX_PAIRS)
        self.assertEqual(len(got), bt.MAX_PAIRS)
        self.assertEqual(len(set(got)), bt.MAX_PAIRS)
        for i, j in got:
            self.assertLess(i, j)
            self.assertLess(j, n)
            self.assertNotEqual(periods[i], periods[j])

    def test_a_single_period_has_no_pairs(self):
        self.assertEqual(bt._sample_pairs([3] * 5000, np.random.RandomState(0),
                                          bt.MAX_PAIRS), [])


if __name__ == "__main__":
    unittest.main()
