"""Mark reading fast enough for live spin, with the results unchanged.

fixtures/m1_marks/: four M1 frames (strobe_runs/2026-12-06_m1_short_pulse/,
8 ms exposure, one 30 / 100 us flash, marked ball at rest, room light on)
and golden.json, orient_image's results on them recorded on the Jetson
BEFORE the speed-up (record_golden.py there), with K, dist and the fixed
ball centre per camera stored alongside.

The speed gate runs on the Jetson only: 60 ms median per image, the
full-swing design's budget (~20 poses inside the 2 s to the simulator).
"""
import hashlib
import json
import os
import platform
import time
import unittest

import cv2
import numpy as np

from sp1_vision import ball_orientation, ball_unwrap, mark_detect, mark_map
from sp1_vision.ball_unwrap import BALL_RADIUS_MM, CENTRE_PX, MAX_DEG, R_OUT_PX

FIX = os.path.join(os.path.dirname(__file__), "fixtures", "m1_marks")
ROT_TOL_DEG = 0.05
RMS_TOL_DEG = 0.05
SPEED_GATE_MS = 60.0
SPEED_RUNS = 10


def _golden():
    with open(os.path.join(FIX, "golden.json")) as fh:
        return json.load(fh)


def _gray(name):
    img = cv2.imread(os.path.join(FIX, name), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise IOError("fixture missing: " + name)
    return img


def _inputs(rec):
    return (_gray(rec["image"]), np.array(rec["K"], float), np.array(rec["dist"], float),
            np.array(rec["centre_cam_m"], float))


def _map_sha1():
    with open(mark_map.MAP_PATH) as fh:
        data = json.load(fh)
    return hashlib.sha1(json.dumps(data, sort_keys=True).encode("utf-8")).hexdigest()


# --- reference copies of the code before the speed-up (2026-12-06) ----------

_MARGIN_PX = 2.0
_SIZE = 2 * CENTRE_PX + 1


def _reference_normals(basis, x, y):
    theta = np.hypot(x, y) / R_OUT_PX
    phi = np.arctan2(y, x)
    w, e1, e2 = basis
    st = np.sin(theta)
    return (np.cos(theta)[..., None] * w
            + (st * np.cos(phi))[..., None] * e1
            + (st * np.sin(phi))[..., None] * e2), theta


def reference_unwrap(gray, K, dist, centre_cam_m):
    """ball_unwrap.unwrap as it was before the speed-up: the whole grid
    through cv2.projectPoints on every call."""
    centre = np.asarray(centre_cam_m, float).reshape(3)
    basis = ball_unwrap._basis(centre)
    c = float(CENTRE_PX)
    ys, xs = np.mgrid[0:_SIZE, 0:_SIZE].astype(np.float64)
    n, theta = _reference_normals(basis, xs - c, ys - c)
    pts = centre + (BALL_RADIUS_MM / 1000.0) * n.reshape(-1, 3)
    uv, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                              np.asarray(K, float), np.asarray(dist, float))
    uv = uv.reshape(_SIZE, _SIZE, 2)
    mx = uv[..., 0].astype(np.float32)
    my = uv[..., 1].astype(np.float32)
    img = cv2.remap(gray, mx, my, cv2.INTER_CUBIC,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    h, w = gray.shape[:2]
    inside = ((uv[..., 0] >= _MARGIN_PX) & (uv[..., 0] <= w - 1 - _MARGIN_PX)
              & (uv[..., 1] >= _MARGIN_PX) & (uv[..., 1] <= h - 1 - _MARGIN_PX))
    theta_deg = np.degrees(theta)
    valid = (theta_deg <= MAX_DEG) & inside
    img = np.where(valid, img, 0).astype(np.uint8)
    return ball_unwrap.Unwrapped(img, valid, theta_deg, basis, centre,
                                 ball_unwrap.black_level(gray))


def reference_fill_invalid_locally(img, valid, reach_px):
    """mark_detect._fill_invalid_locally as it was before the speed-up."""
    out = img.copy()
    known = valid.copy()
    ker = np.ones((3, 3), np.uint8)
    for _ in range(int(reach_px)):
        if known.all():
            break
        grown = cv2.dilate(np.where(known, out, 0).astype(np.uint8), ker)
        new = cv2.dilate(known.astype(np.uint8), ker).astype(bool) & ~known
        if not new.any():
            break
        out[new] = grown[new]
        known |= new
    out[~known] = img[valid].max()
    return out


# Ball centres (cam1 frame) whose cap the frame cuts: right edge, lower
# left corner, top edge. They exercise the `inside` part of the valid mask.
_EDGE_CENTRES_M = ((0.305, 0.0, 0.45), (-0.30, 0.185, 0.45), (0.02, -0.19, 0.45))


class OrientationSpeedTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = _golden()
        cls.mmap = mark_map.load_map()

    def test_golden_was_recorded_against_this_map(self):
        self.assertEqual(_map_sha1(), self.golden["mark_map_sha1"],
                         "ball_mark_map.json changed since golden.json was recorded")

    def test_results_match_golden(self):
        for rec in self.golden["images"]:
            with self.subTest(image=rec["image"]):
                gray, K, dist, ctr = _inputs(rec)
                o, u, _ = ball_orientation.orient_image(gray, K, dist, ctr, self.mmap)
                got_sha = hashlib.sha1(
                    np.ascontiguousarray(u.valid, dtype=np.uint8).tobytes()).hexdigest()
                self.assertEqual(got_sha, rec["valid_sha1"])
                if "refusal" in rec:
                    self.assertIsInstance(o, ball_orientation.Refusal, repr(o))
                    self.assertEqual(o.reason, rec["refusal"])
                    continue
                self.assertIsInstance(o, ball_orientation.Orientation, repr(o))
                self.assertEqual([list(m) for m in o.matched], rec["matched"])
                ang = ball_orientation.rotation_angle_deg(o.R, np.array(rec["R"]))
                self.assertLessEqual(ang, ROT_TOL_DEG)
                self.assertLessEqual(abs(o.rms_deg - rec["rms_deg"]), RMS_TOL_DEG)

    def _assert_unwrap_equal(self, gray, K, dist, ctr):
        new = ball_unwrap.unwrap(gray, K, dist, ctr)
        ref = reference_unwrap(gray, K, dist, ctr)
        self.assertTrue(np.array_equal(new.valid, ref.valid),
                        "valid masks differ in %d pixels"
                        % int(np.count_nonzero(new.valid != ref.valid)))
        diff = np.abs(new.image.astype(int) - ref.image.astype(int))
        self.assertLessEqual(int(diff[ref.valid].max()), 1)
        self.assertEqual(int(new.image[~new.valid].max(initial=0)), 0)
        self.assertTrue(np.allclose(new.theta_deg, ref.theta_deg, rtol=0, atol=1e-9))
        self.assertTrue(np.allclose(new.basis, ref.basis, rtol=0, atol=1e-12))
        self.assertTrue(np.allclose(new.centre_cam_m, ref.centre_cam_m, rtol=0, atol=0))
        self.assertEqual(new.black, ref.black)
        self.assertEqual(new.centre_px, ref.centre_px)
        return ref

    def test_unwrap_matches_reference(self):
        for rec in self.golden["images"]:
            with self.subTest(image=rec["image"]):
                self._assert_unwrap_equal(*_inputs(rec))

    def test_unwrap_matches_reference_where_the_frame_cuts_the_cap(self):
        rec = self.golden["images"][0]
        gray, K, dist, _ = _inputs(rec)
        for ctr in _EDGE_CENTRES_M:
            with self.subTest(centre=ctr):
                ref = self._assert_unwrap_equal(gray, K, dist, np.array(ctr))
                cap = ref.theta_deg <= MAX_DEG
                self.assertTrue((cap & ~ref.valid).any(), "the frame should cut this cap")

    def test_fill_matches_reference(self):
        rng = np.random.RandomState(7)
        reach = mark_detect._disc(mark_detect.BRIGHTNESS_DISC_MM * ball_unwrap.PX_PER_MM)
        reach = reach.shape[0] + 2
        cases = []
        rec = self.golden["images"][0]
        gray, K, dist, ctr = _inputs(rec)
        cases.append(reference_unwrap(gray, K, dist, ctr))
        for c in _EDGE_CENTRES_M:
            cases.append(reference_unwrap(gray, K, dist, np.array(c)))
        for u in cases:
            for r in (reach, 3, 200):
                with self.subTest(valid=int(u.valid.sum()), reach=r):
                    want = reference_fill_invalid_locally(u.image, u.valid, r)
                    got = mark_detect._fill_invalid_locally(u.image, u.valid, r)
                    self.assertTrue(np.array_equal(got, want))
        # small random masks and images, with holes and image-border contact
        for _ in range(20):
            h, w = rng.randint(5, 40, size=2)
            img = rng.randint(0, 256, size=(h, w)).astype(np.uint8)
            valid = rng.rand(h, w) < rng.uniform(0.02, 0.6)
            if not valid.any():
                valid[rng.randint(h), rng.randint(w)] = True
            r = int(rng.randint(1, 12))
            want = reference_fill_invalid_locally(img, valid, r)
            got = mark_detect._fill_invalid_locally(img, valid, r)
            self.assertTrue(np.array_equal(got, want))

    @unittest.skipIf(platform.machine() != "aarch64", "speed gate is for the Jetson")
    def test_speed(self):
        inputs = [_inputs(rec) for rec in self.golden["images"]]
        for args in inputs:                          # warm-up (imports, caches)
            ball_orientation.orient_image(*(args + (self.mmap,)))
        per_image = []
        for _ in range(SPEED_RUNS):
            for args in inputs:
                t0 = time.perf_counter()
                ball_orientation.orient_image(*(args + (self.mmap,)))
                per_image.append((time.perf_counter() - t0) * 1e3)
        med = float(np.median(per_image))
        self.assertLessEqual(med, SPEED_GATE_MS,
                             "orient_image median %.1f ms per image (min %.1f, max %.1f), "
                             "gate %.0f ms" % (med, min(per_image), max(per_image),
                                               SPEED_GATE_MS))


if __name__ == "__main__":
    unittest.main()
