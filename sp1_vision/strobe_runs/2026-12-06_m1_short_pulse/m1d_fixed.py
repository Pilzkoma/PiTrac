#!/usr/bin/env python3
"""M1d (offline on m1c's PNGs): mark reading with the ball centre held fixed
(found once on the 100 us raw pair), so pulse width is tested, not the
whole-frame ball search. Then a cProfile of orient_image on one image.

    cd ~/JetsonLM && python3 /tmp/m1d_fixed.py /tmp/m1c_2026-12-06
"""
import cProfile
import io
import os
import pstats
import sys
import time

import cv2

sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import stereo_geometry, mark_map, ball_orientation  # noqa: E402
from sp1_vision import orientation_check as oc  # noqa: E402

d = sys.argv[1]
rig = stereo_geometry.load_rig()
mmap = mark_map.load_map()


def load(p, kind):
    return [cv2.imread(os.path.join(d, "p%03d_%s_cam%d.png" % (p, kind, c)), 0) for c in (1, 2)]


g1, g2 = load(100, "raw")
ball, reason = oc.find_ball(rig, g1, g2)
print("ball:", None if ball is None else (ball.xyz_m, reason))
ref = None
for kind in ("raw", "diff"):
    for p in (100, 50, 30, 20):
        i1, i2 = load(p, kind)
        res = {}
        for cam, g, K, dd, ctr in (("cam1", i1, rig.k1, rig.d1, ball.xyz_m),
                                   ("cam2", i2, rig.k2, rig.d2, rig.r @ ball.xyz_m + rig.t_m)):
            t0 = time.perf_counter()
            o, u, blobs = ball_orientation.orient_image(g, K, dd, ctr, mmap)
            res[cam] = (o, (time.perf_counter() - t0) * 1e3, len(blobs) if blobs is not None else -1)
        o1 = res["cam1"][0]
        dev = "-"
        if isinstance(o1, ball_orientation.Orientation):
            if ref is None:
                ref = o1.R
            dev = "%.2f" % ball_orientation.rotation_angle_deg(o1.R, ref)
        print("%-4s %3d us  cam1 %-48s %4.0f ms %2d blobs | cam2 %-48s %4.0f ms %2d blobs | cam1 vs first %s"
              % (kind, p, repr(res["cam1"][0])[:48], res["cam1"][1], res["cam1"][2],
                 repr(res["cam2"][0])[:48], res["cam2"][1], res["cam2"][2], dev), flush=True)

i1, _ = load(100, "raw")
pr = cProfile.Profile()
pr.enable()
for _ in range(3):
    ball_orientation.orient_image(i1, rig.k1, rig.d1, ball.xyz_m, mmap)
pr.disable()
s = io.StringIO()
pstats.Stats(pr, stream=s).sort_stats("cumulative").print_stats(18)
print(s.getvalue()[:4000])
