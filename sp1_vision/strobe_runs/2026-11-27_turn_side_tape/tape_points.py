"""Tape points, second pass (2026-11-27b): cone fit per camera on N frames
seeded at a given pixel with r 39, then a size gate: triangulate the
medians, keep only cones whose radius is within GATE_PX of the radius the
ball must have at that range (ball_pair.apparent_radius_px), re-median,
re-triangulate (twice). The double outline in cam1 at p1/p2 otherwise
pulls the median to a 46 px circle. Then the line as tape_points.py.

    PYTHONPATH=. python3 tape_points2.py ROOT name:u1,v1,u2,v2 ...
"""
import os, sys
import numpy as np
from sp1_vision import ball_track as bt, ball_pair, sphere_fit
from sp1_vision import stereo_geometry, strobe_spin as sp, triangulate
from sp1_vision import turn_series as ts
N, GATE_PX = 60, 1.5
rig = stereo_geometry.load_rig()
root = sys.argv[1]
pts = {}
for arg in sys.argv[2:]:
    name, seed = arg.split(":")
    s = [float(x) for x in seed.split(",")]
    pairs = ts._frame_pairs(os.path.join(root, name), 0.5, 1)[:N]
    allc = {}
    for cam, (su, sv) in ((1, s[0:2]), (2, s[2:4])):
        K, dist = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
        allc[cam] = np.array([c for c in (sphere_fit.refine_ball_cone(ts._read(pr[cam]), su, sv, 39.0, K, dist)
                                          for pr in pairs) if c is not None])
    keep = {cam: allc[cam] for cam in (1, 2)}
    for it in range(3):
        m = {cam: np.median(keep[cam], axis=0) for cam in (1, 2)}
        x = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
        exp = {1: ball_pair.apparent_radius_px(rig.k1[0, 0], float(np.linalg.norm(x))),
               2: ball_pair.apparent_radius_px(rig.k2[0, 0], float(np.linalg.norm(rig.r @ x + rig.t_m)))}
        keep = {cam: allc[cam][np.abs(allc[cam][:, 2] - exp[cam]) <= GATE_PX] for cam in (1, 2)}
        if min(len(keep[1]), len(keep[2])) == 0:
            break
    if min(len(keep[1]), len(keep[2])) == 0:
        print("%-5s size gate left nothing" % name)
        continue
    m = {cam: np.median(keep[cam], axis=0) for cam in (1, 2)}
    x = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
    for cam in (1, 2):
        mad = np.median(np.abs(keep[cam] - m[cam]), axis=0)
        print("%-5s cam%d %2d of %2d cones kept  u %7.2f v %6.2f r %5.2f (expected %5.2f)  MAD %.2f %.2f px" % (
            name, cam, len(keep[cam]), len(allc[cam]), m[cam][0], m[cam][1], m[cam][2], exp[cam], mad[0], mad[1]))
    pts[name] = x
    print("%-5s X %+7.1f Y %+7.1f Z %6.1f mm" % (name, *(1000 * x)))

def line(names):
    P = np.array([pts[n] for n in names])
    c = P.mean(axis=0)
    floor = bt.Floor.default().through(c)
    up = floor.up
    Q = P - c
    Qh = Q - np.outer(Q @ up, up)
    u = np.linalg.svd(Qh)[2][0]
    if u @ (P[-1] - P[0]) < 0:
        u = -u
    side = np.cross(up, u)
    s = Q @ u
    print("line through %s: direction %+.2f deg (camera 1 X on the floor, + right; from %s to %s)" % (
        ",".join(names), sp.heading(u, floor)["direction_deg"], names[0], names[-1]))
    for n, q, si in zip(names, Q, s):
        print("  %-5s along %+7.1f  across %+6.2f  height %+6.2f mm" % (n, 1000 * si, 1000 * (q @ side), 1000 * (q @ up)))
    acr = Q @ side
    sig = np.std(acr, ddof=2) if len(names) > 2 else float("nan")
    print("  across rms %.2f mm -> direction +- %.2f deg (1 sigma, from the scatter)" % (
        1000 * sig, np.degrees(sig / np.sqrt(np.sum(s ** 2)))))
    hs = Q @ up
    fit = np.polyfit(s, hs, 1)
    print("  height slope %+.2f mm/m (%+.3f deg against the default floor), rms about it %.2f mm" % (
        1000 * fit[0], np.degrees(np.arctan(fit[0])), 1000 * np.std(hs - np.polyval(fit, s))))
    return c, u

names = list(pts)
if len(names) >= 2:
    line(names)
    good = [n for n in names if n not in ("p6",)]
    if len(good) != len(names) and len(good) >= 2:
        line(good)
    mid = np.array([-30.2, 104.2, 452.4]) / 1000.0     # 2026-11-26 band_mitte
    c, u = line(names) if False else (None, None)
    P = np.array([pts[n] for n in names]); cc = P.mean(axis=0)
    floor = bt.Floor.default().through(cc); up = floor.up
    Qh = (P - cc) - np.outer((P - cc) @ up, up); uu = np.linalg.svd(Qh)[2][0]
    r = mid - cc
    print("2026-11-26 band_mitte against this line: across %+.1f mm, height %+.1f mm" % (
        1000 * (r @ np.cross(up, uu)), 1000 * (r @ up)))
