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


if __name__ == "__main__":
    unittest.main()
