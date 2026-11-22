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
        self.assertGreater(L["t_s"], 0.0)


if __name__ == "__main__":
    unittest.main()
