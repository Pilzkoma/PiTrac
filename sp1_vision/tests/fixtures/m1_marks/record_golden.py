#!/usr/bin/env python3
"""Record golden.json: orient_image's results on the four M1 frames.

Run once on the Jetson with the mark-reading code as it was BEFORE the
speed-up (Task 7 of the flash-pattern plan), from the repo root:

    python3 sp1_vision/tests/fixtures/m1_marks/record_golden.py

The frames are copies of strobe_runs/2026-12-06_m1_short_pulse/frames/
p030_raw_cam*.png and p100_raw_cam*.png (8 ms exposure, one 30 / 100 us
flash, marked ball at rest, room light on). The ball centre is held fixed,
as m1d_fixed.py did: the stereo centre found once on the 100 us pair, in
cam1's frame; cam2's is rig.r @ c + rig.t_m. K, dist and the centre per
camera are stored with the results, so test_orientation_speed does not
depend on the calibration files staying as they are.
"""
import hashlib
import json
import os
import platform
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, ROOT)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from sp1_vision import ball_orientation, mark_map, stereo_geometry  # noqa: E402

CENTRE_CAM1_M = (-0.06358375, 0.10333521, 0.43795466)
FRAMES = ("p030_raw_cam1.png", "p030_raw_cam2.png", "p100_raw_cam1.png", "p100_raw_cam2.png")


def map_sha1(mmap_path):
    """SHA-1 of the map's parsed content (line endings do not count)."""
    with open(mmap_path) as fh:
        data = json.load(fh)
    return hashlib.sha1(json.dumps(data, sort_keys=True).encode("utf-8")).hexdigest()


def valid_sha1(u):
    return hashlib.sha1(np.ascontiguousarray(u.valid, dtype=np.uint8).tobytes()).hexdigest()


def main():
    os.chdir(ROOT)
    rig = stereo_geometry.load_rig()
    mmap = mark_map.load_map()
    c1 = np.array(CENTRE_CAM1_M, float)
    c2 = rig.r @ c1 + rig.t_m
    cams = {1: (rig.k1, rig.d1, c1), 2: (rig.k2, rig.d2, c2)}
    images = []
    for name in FRAMES:
        cam = int(name[-5])
        K, dist, ctr = cams[cam]
        gray = cv2.imread(os.path.join(HERE, name), cv2.IMREAD_GRAYSCALE)
        o, u, blobs = ball_orientation.orient_image(gray, K, dist, ctr, mmap)
        rec = {
            "image": name,
            "camera": cam,
            "K": np.asarray(K, float).tolist(),
            "dist": np.asarray(dist, float).ravel().tolist(),
            "centre_cam_m": np.asarray(ctr, float).tolist(),
            "valid_sha1": valid_sha1(u),
            "valid_pixels": int(u.valid.sum()),
            "n_blobs": len(blobs),
        }
        if isinstance(o, ball_orientation.Refusal):
            rec["refusal"] = o.reason
        else:
            rec["matched"] = [[int(b), int(s)] for b, s in o.matched]
            rec["R"] = np.asarray(o.R, float).tolist()
            rec["rms_deg"] = float(o.rms_deg)
        images.append(rec)
        print(name, repr(o), "valid", rec["valid_pixels"], "blobs", len(blobs))
    out = {
        "note": "orient_image on the M1 frames with the ball centre held fixed, "
                "recorded with the code before the Task-7 speed-up",
        "recorded_on": "%s, Python %s, numpy %s, OpenCV %s" % (
            platform.machine(), platform.python_version(), np.__version__, cv2.__version__),
        "centre_cam1_m": list(CENTRE_CAM1_M),
        "mark_map_sha1": map_sha1(mark_map.MAP_PATH),
        "images": images,
    }
    with open(os.path.join(HERE, "golden.json"), "w") as fh:
        json.dump(out, fh, indent=1)
        fh.write("\n")


if __name__ == "__main__":
    main()
