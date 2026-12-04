"""cone_native: sphere_fit.refine_ball_cone compiled (sp1_vision/native).

2026-12-04: a cone fit cost ~19 ms on the Jetson, two per tracked period,
nearly all numpy's per-call overhead on small arrays. The C++ port must give
the Python circle seed (to 1e-6 px; a few sums round in another order), the
Python first-pass outline exactly, and the Python cone fit or the same
refusal; the module must fall back to Python when the library is not built.

Why the cone fit is compared to TOL_CONE_PX and not to 1e-6 (2026-12-05):
the Python fit itself is discontinuous in its seed. Its samples move with
the seed, and the peak and trimming choices are discrete, so a 1e-9 px
nudge of the seed moves the Python result by 0.007-0.07 px on these cases
(on 309 real balls: p95 0.45 px, max 1.6 px). The native seed differs from
the Python one by ~1e-9 px (SVD vs LAPACK rounding), so a few cases land on
the neighbouring branch: 0.003-0.016 px here; on the real balls 301 of 305
fits agree to 1e-9 px, max 1.0 px. The exact checks are the seed and the
first-pass outline, where a porting error would show.
"""

import unittest
from unittest import mock

import cv2
import numpy as np

from sp1_vision import cone_native, frame_analysis, mark_map, sphere_fit, stereo_geometry
from sp1_vision.mark_map import BALL_RADIUS_MM
from sp1_vision.tests.render_ball import render_ball
from sp1_vision.tests.test_sphere_fit import _direction

R_M = BALL_RADIUS_MM / 1000.0
TOL_PX = 1e-6
TOL_CONE_PX = 0.05   # module docstring
TOL_OUTLINE_PX = 1e-9


def _rotation(rs):
    q = rs.normal(size=4)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Cases(object):
    @classmethod
    def setUpClass(cls):
        cls.m = mark_map.load_map()
        rig = stereo_geometry.load_rig()
        cls.k, cls.d = rig.k1, rig.d1

    def seed(self, centre, off=(0.0, 0.0)):
        p, _ = cv2.projectPoints(centre.reshape(1, 1, 3), np.zeros(3), np.zeros(3), self.k, self.d)
        u, v = p.reshape(2) + np.asarray(off)
        return float(u), float(v), float(self.k[0, 0] * R_M / centre[2])

    def cases(self):
        """(name, frame, u, v, r): plain, marked with a dim lower limb, a seed
        off, cut by the edge, mostly off the image (refused), a low-contrast
        ball on a light floor (the Canny seed fails: the contrast seed)."""
        out = []
        for deg in (0.0, 10.0, 20.0, 30.0):
            c = _direction(deg) * 0.44
            out.append(("plain %g" % deg, render_ball(self.m, self.k, self.d, c, np.eye(3),
                                                       ball_grey=200, ink_grey=200, background=15,
                                                       oversample=4), *self.seed(c)))
        rs = np.random.RandomState(9)
        for i in range(4):
            c = _direction(8.0 + 3 * i, 100.0 + 40 * i) * 0.44
            img = render_ball(self.m, self.k, self.d, c, _rotation(rs), ball_grey=200, ink_grey=40,
                              background=15, oversample=4, gradient=((0.0, 1.0), 0.3))
            out.append(("marked %d" % i, img, *self.seed(c)))
            out.append(("marked %d seed off" % i, img, *self.seed(c, (4.0, -3.0))))
        z = 0.44
        for name, px in (("cut", (1259.0, self.k[1, 2])), ("corner", (5.0, 5.0)),
                         ("far corner", (1275.0, 795.0))):
            und = cv2.undistortPoints(np.array([[px]]), self.k, self.d).reshape(2)
            c = np.array([und[0] * z, und[1] * z, z])
            out.append((name, render_ball(self.m, self.k, self.d, c, np.eye(3), ball_grey=200,
                                          ink_grey=200, background=15, oversample=4), *self.seed(c)))
        c = _direction(6.0) * 0.55
        out.append(("low contrast", render_ball(self.m, self.k, self.d, c, np.eye(3), ball_grey=150,
                                                ink_grey=150, background=110, oversample=4),
                    *self.seed(c)))
        return out


class Fallback(Cases, unittest.TestCase):
    def test_without_the_library_it_is_the_python_fit(self):
        name, img, u, v, r = self.cases()[1]
        with mock.patch.object(cone_native, "_lib", lambda: None):
            got = cone_native.refine_ball_cone(img, u, v, r, self.k, self.d)
        self.assertEqual(got, sphere_fit.refine_ball_cone(img, u, v, r, self.k, self.d))

    def test_describe_says_which_fit_runs(self):
        with mock.patch.object(cone_native, "_lib", lambda: None):
            self.assertTrue(cone_native.describe().startswith("python"), cone_native.describe())
        with mock.patch.object(cone_native, "_lib", lambda: object()):
            self.assertTrue(cone_native.describe().startswith("native"), cone_native.describe())


@unittest.skipUnless(cone_native.available(), "native cone fit not built (sp1_vision/native/build.sh)")
class NativeEqualsPython(Cases, unittest.TestCase):
    def assert_same(self, got, want, name, tol=TOL_PX):
        if want is None or got is None:
            self.assertEqual((got is None), (want is None), name)
            return
        self.assertLess(max(abs(a - b) for a, b in zip(got, want)), tol, (name, got, want))

    def test_the_canny_seed_is_frame_analysis_refine_ball(self):
        for name, img, u, v, r in self.cases():
            with self.subTest(name):
                self.assert_same(cone_native.refine_ball(img, u, v, r),
                                 frame_analysis.refine_ball(img, u, v, r), name)

    def test_the_cone_fit_is_sphere_fits(self):
        seen = set()
        for name, img, u, v, r in self.cases():
            with self.subTest(name):
                want = sphere_fit.refine_ball_cone(img, u, v, r, self.k, self.d)
                self.assert_same(cone_native.refine_ball_cone(img, u, v, r, self.k, self.d), want, name,
                                 TOL_CONE_PX)
                seen.add(want is None)
        self.assertEqual(seen, {True, False})   # the cases hold refusals and fits

    def test_the_first_pass_outline_is_limb_rays(self):
        lib = cone_native._lib()
        for name, img, u, v, r in self.cases():
            circle = frame_analysis.refine_ball(img, u, v, r)
            if circle is None:
                continue
            ou, ov, rr = circle
            with self.subTest(name):
                want = sphere_fit.limb_rays(img, self.k, self.d, ou, ov, rr, sphere_fit.FIRST_BAND * rr)
                gray, args = cone_native._gray_args(img)
                radii = np.full(sphere_fit.ANGULAR_RAYS, rr)
                K9 = np.ascontiguousarray(self.k, np.float64).reshape(9)
                D = np.ascontiguousarray(self.d, np.float64).reshape(-1)
                out = np.zeros(2 * 4 * sphere_fit.ANGULAR_RAYS)
                n = lib.jlm_limb_pixels(*args, ou, ov, cone_native._dptr(radii), sphere_fit.FIRST_BAND * rr,
                                        cone_native._dptr(K9), cone_native._dptr(D), len(D),
                                        cone_native._dptr(out), len(out) // 2)
                if want is None:
                    self.assertEqual(n, -1, name)
                    continue
                self.assertEqual(n, len(want[1]), name)
                self.assertLess(np.abs(out[:2 * n].reshape(-1, 2) - want[1]).max(), TOL_OUTLINE_PX, name)

    def test_a_crop_with_a_row_stride_is_read_as_its_pixels(self):
        name, img, u, v, r = self.cases()[4]
        x0, y0 = int(u) - 90, int(v) - 90
        crop = img[y0:y0 + 180, x0:x0 + 180]          # a view: rows 1280 apart
        K = self.k.copy()
        K[0, 2] -= x0
        K[1, 2] -= y0
        self.assert_same(cone_native.refine_ball_cone(crop, u - x0, v - y0, r, K, self.d),
                         sphere_fit.refine_ball_cone(crop, u - x0, v - y0, r, K, self.d), name)

    def test_the_compiled_constants_are_the_modules(self):
        self.assertTrue(cone_native.constants_match())


if __name__ == "__main__":
    unittest.main()
