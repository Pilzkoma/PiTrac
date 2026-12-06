"""Time the spin chain's two Python stages on the M1 frames (no gate here;
the gate is test_orientation_speed.test_speed, 60 ms per image on the Jetson).

    python3 -m sp1_vision.bench_orientation [--runs N]

1. orient_image (unwrap, mark detection, identification) per image, on the
   four frames in sp1_vision/tests/fixtures/m1_marks/ with the ball centre
   held fixed as in golden.json; median, min and max over N runs of each.
2. spin_fit.fit_spin over 20 poses: golden.json's first pose turned at
   SPIN_RPM about SPIN_AXIS, no noise - the full-swing train's pose count.
   Two schedules, each with the fit's result:
   - one pose every 1.5 ms, alternating cam1 / cam2 (a period = one cam1
     and one cam2 pose, dt_pair_s 1.5 ms). Evenly spaced poses cannot pin
     the rate (a turn by phi each step is also a turn by 2 pi - phi the
     other way), so fit_spin rightly refuses as ambiguous: this times the
     whole search including the alias check;
   - cam2 1.0 ms after cam1, periods 3.3 ms apart (gaps 1.0 and 2.3 ms, no
     whole-turn rate fits both; with 1.0 / 2.0 ms one would), where the
     fit returns SPIN_RPM.

Run from the repo root (mark map and fixtures are read by relative path).
"""
import argparse
import json
import os
import time

import cv2
import numpy as np

from sp1_vision import ball_orientation, mark_map, spin_fit

FIX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests", "fixtures", "m1_marks")
N_POSES = 20
STEP_S = 0.0015
SPIN_RPM = 3000.0
SPIN_AXIS = (0.2, -0.3, 0.93)


def _stats(ms):
    return "median %6.1f ms   min %6.1f   max %6.1f   (%d runs)" % (
        float(np.median(ms)), min(ms), max(ms), len(ms))


def _golden():
    with open(os.path.join(FIX, "golden.json")) as fh:
        return json.load(fh)


def bench_orient(golden, mmap, runs):
    inputs = []
    for rec in golden["images"]:
        gray = cv2.imread(os.path.join(FIX, rec["image"]), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise IOError("fixture missing: " + rec["image"])
        inputs.append((rec["image"], gray, np.array(rec["K"], float),
                       np.array(rec["dist"], float), np.array(rec["centre_cam_m"], float)))
    for _, gray, K, dist, ctr in inputs:                 # warm-up
        ball_orientation.orient_image(gray, K, dist, ctr, mmap)
    every = []
    for name, gray, K, dist, ctr in inputs:
        ms = []
        for _ in range(runs):
            t0 = time.perf_counter()
            o, _, _ = ball_orientation.orient_image(gray, K, dist, ctr, mmap)
            ms.append((time.perf_counter() - t0) * 1e3)
        every += ms
        print("  %-18s %s   %r" % (name, _stats(ms), o))
    print("orient_image, all images: " + _stats(every))


def synthetic_poses(R0, pair_s, period_s):
    """N_POSES poses: cam1 at k * period_s, cam2 pair_s after it."""
    axis = np.asarray(SPIN_AXIS, float)
    axis /= np.linalg.norm(axis)
    omega = axis * SPIN_RPM * spin_fit.RAD_S_PER_RPM
    poses = []
    for i in range(N_POSES):
        k, cam = i // 2, 1 + i % 2
        t = k * period_s + (pair_s if cam == 2 else 0.0)
        poses.append(spin_fit.Pose(t, cam, k, spin_fit.exp_so3(omega * t) @ R0))
    return poses


def bench_spin(golden, runs):
    R0 = np.array(golden["images"][0]["R"], float)
    for label, pair_s, period_s in (("every %.1f ms" % (STEP_S * 1e3), STEP_S, 2 * STEP_S),
                                    ("pairs 1.0 ms, periods 3.3 ms", 0.001, 0.0033)):
        poses = synthetic_poses(R0, pair_s, period_s)
        res = spin_fit.fit_spin(poses, model="flight", dt_pair_s=pair_s)    # warm-up
        ms = []
        for _ in range(runs):
            t0 = time.perf_counter()
            res = spin_fit.fit_spin(poses, model="flight", dt_pair_s=pair_s)
            ms.append((time.perf_counter() - t0) * 1e3)
        print("fit_spin, %d poses, %s: %s" % (N_POSES, label, _stats(ms)))
        print("  %r (true %.0f rpm)" % (res, SPIN_RPM))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--runs", type=int, default=10, help="runs per image / of the fit (10)")
    args = ap.parse_args(argv)
    golden = _golden()
    mmap = mark_map.load_map()
    bench_orient(golden, mmap, args.runs)
    bench_spin(golden, args.runs)


if __name__ == "__main__":
    main()
