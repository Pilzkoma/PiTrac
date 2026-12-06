"""fast_track.CropReference.positive: the box's positive image compiled
(native_lib, sp1_vision/native/positive.cpp) must be the Python one bit for
bit - the Hough circles that follow see the same pixels - and without the
library it is the Python computation.

2026-12-05: the positive image was 60 % of a crop on the Jetson (tracking
box 2.0 of 3.4 ms, seeking box 11 of 18 ms), all numpy passes.
"""

import unittest
from unittest import mock

import numpy as np

from sp1_vision import fast_track, native_lib, strobe_event


def _old_positive(ref, img, box):
    """CropReference.positive as it was before the native path (2026-12-05)."""
    x0, y0, x1, y1 = box
    a = ref.a[y0:y1, x0:x1]
    b = ref.b[y0:y1, x0:x1]
    f = img[y0:y1, x0:x1].astype(np.float32)
    aa, ab, bb = (ref._box_sum(ii, box) for ii in ref._integrals())
    inv = np.linalg.pinv(np.array([[aa, ab], [ab, bb]], dtype=np.float64))
    fr = f.ravel()
    ca, cb = inv @ np.array([float(fr @ a.ravel()), float(fr @ b.ravel())])
    d = f - np.float32(ca) * a
    d -= np.float32(cb) * b
    np.maximum(d, 0, out=d)
    top = max(float(np.percentile(d[::2, ::2], 99.9)), strobe_event.POSITIVE_MIN_TOP)
    d *= np.float32(220.0 / top)
    np.minimum(d, 255, out=d)
    return d.astype(np.uint8)


def _reference(rs):
    ref = fast_track.CropReference.__new__(fast_track.CropReference)
    yy, xx = np.mgrid[0:800, 0:1280]
    base = 20.0 + 15.0 * np.sin(xx / 97.0) * np.cos(yy / 53.0)
    ref.a = (base + rs.uniform(0, 4, base.shape)).astype(np.float32)
    ref.b = (base * 1.3 + 6.0 + rs.uniform(0, 4, base.shape)).astype(np.float32)
    ref._ii = None
    return ref


def _frame(rs, ref, balls):
    """A frame of the still scene with bright discs (u, v, r, grey) and noise."""
    yy, xx = np.mgrid[0:800, 0:1280]
    img = 0.6 * ref.a + 0.4 * ref.b + rs.normal(0, 2.0, ref.a.shape)
    for u, v, r, grey in balls:
        img[np.hypot(xx - u, yy - v) <= r] = grey
    return np.clip(img, 0, 255).astype(np.uint8)


BOXES = ((533, 293, 747, 507),       # a tracking box
         (101, 57, 316, 272),        # odd sizes: the percentile's every-second sample
         (340, 100, 940, 700),       # a seeking box
         (1065, 669, 1280, 800),     # at the image corner
         (0, 0, 3, 5))               # tiny


class PositiveNativeCases(object):
    @classmethod
    def setUpClass(cls):
        rs = np.random.RandomState(4)
        cls.ref = _reference(rs)
        cls.frames = [("balls", _frame(rs, cls.ref, [(640, 400, 44, 230), (210, 160, 40, 180),
                                                      (1200, 760, 45, 250)])),
                      ("still scene: the floor of the scale", _frame(rs, cls.ref, [])),
                      ("saturated", _frame(rs, cls.ref, [(640, 400, 120, 255), (640, 400, 60, 0)]))]


# a wide putt seek box round a rest ball and its fit box (fast_track.SEEK_FIT_HALF_PX)
WIDE, FIT = (0, 100, 1280, 800), (340, 150, 940, 750)


def _cluttered(img):
    """img with a bright foot and putter outside FIT: moved the fit and the
    scale of the whole wide box (2026-12-06 A/B)."""
    out = img.copy()
    out[120:400, 980:1200] = 250
    out[600:640, 40:300] = 200
    return out


class FitBoxCases(object):
    def check_fit_box_pixels_are_the_fit_boxes_own(self):
        for name, img in self.frames:
            for frame in (img, _cluttered(img)):
                with self.subTest(name=name):
                    wide = self.ref.positive(frame, WIDE, FIT)
                    own = self.ref.positive(frame, FIT)
                    x0, y0, x1, y1 = FIT
                    inner = wide[y0 - WIDE[1]:y1 - WIDE[1], x0 - WIDE[0]:x1 - WIDE[0]]
                    self.assertEqual(int(np.count_nonzero(inner != own)), 0)

    def check_clutter_outside_does_not_move_the_fit_box(self):
        img = self.frames[0][1]
        a = self.ref.positive(img, WIDE, FIT)
        b = self.ref.positive(_cluttered(img), WIDE, FIT)
        x0, y0, x1, y1 = FIT
        sl = (slice(y0 - WIDE[1], y1 - WIDE[1]), slice(x0 - WIDE[0], x1 - WIDE[0]))
        self.assertEqual(int(np.count_nonzero(a[sl] != b[sl])), 0)
        # ...while without the fit box the clutter does move it (the defect)
        c = self.ref.positive(img, WIDE)[sl]
        d = self.ref.positive(_cluttered(img), WIDE)[sl]
        self.assertGreater(int(np.count_nonzero(c != d)), 0)


class FitBoxFallback(PositiveNativeCases, FitBoxCases, unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(native_lib, "lib", lambda: None)
        p.start()
        self.addCleanup(p.stop)

    def test_fit_box_pixels_are_the_fit_boxes_own(self):
        self.check_fit_box_pixels_are_the_fit_boxes_own()

    def test_clutter_outside_does_not_move_the_fit_box(self):
        self.check_clutter_outside_does_not_move_the_fit_box()


@unittest.skipUnless(native_lib.lib() is not None, "native library not built (sp1_vision/native/build.sh)")
class FitBoxNative(PositiveNativeCases, FitBoxCases, unittest.TestCase):
    def test_fit_box_pixels_are_the_fit_boxes_own(self):
        self.check_fit_box_pixels_are_the_fit_boxes_own()

    def test_clutter_outside_does_not_move_the_fit_box(self):
        self.check_clutter_outside_does_not_move_the_fit_box()

    def test_the_native_fit_box_image_is_pythons_bit_for_bit(self):
        for name, img in self.frames:
            for frame in (img, _cluttered(img)):
                with self.subTest(name=name):
                    got = self.ref.positive(frame, WIDE, FIT)
                    with mock.patch.object(native_lib, "lib", lambda: None):
                        want = self.ref.positive(frame, WIDE, FIT)
                    self.assertEqual(int(np.count_nonzero(got != want)), 0)


class Fallback(PositiveNativeCases, unittest.TestCase):
    def test_without_the_library_it_is_the_python_image(self):
        with mock.patch.object(native_lib, "lib", lambda: None):
            for name, img in self.frames:
                for box in BOXES:
                    with self.subTest(name=name, box=box):
                        self.assertTrue(np.array_equal(self.ref.positive(img, box),
                                                       _old_positive(self.ref, img, box)))


@unittest.skipUnless(native_lib.lib() is not None, "native library not built (sp1_vision/native/build.sh)")
class NativeEqualsPython(PositiveNativeCases, unittest.TestCase):
    def test_the_native_image_is_pythons_bit_for_bit(self):
        for name, img in self.frames:
            for box in BOXES:
                with self.subTest(name=name, box=box):
                    got = self.ref.positive(img, box)
                    want = _old_positive(self.ref, img, box)
                    self.assertEqual(got.dtype, np.uint8)
                    self.assertEqual(got.shape, want.shape)
                    self.assertEqual(int(np.count_nonzero(got != want)), 0)

    def test_the_native_path_runs(self):
        with mock.patch.object(fast_track, "_scaled_positive", side_effect=AssertionError("python path")):
            self.ref.positive(self.frames[0][1], BOXES[0])


if __name__ == "__main__":
    unittest.main()
