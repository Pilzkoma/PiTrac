"""Spike: precise rest ball (cone fit on the frames before the impact, size
gated, median, triangulated) vs strobe_spin's rest_xyz (one Hough pair), and
the start direction as chords from the rest ball, both rests, plane and free.

    python rest_spike.py
"""
import glob, json, os, sys, types
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, r"D:\Users\lasse\Documents\JetsonLM-trajectory-spin")
from sp1_vision import ball_pair, ball_track as bt, sphere_fit, stereo_geometry, triangulate
from sp1_vision import strobe_spin as sp

GATE_PX = 1.5
TAPE_U = np.array([-0.999876, 0.007467, -0.013861])
TAPE_C = np.array([-41.3, 125.6, 462.9]) / 1000
rig = stereo_geometry.load_rig()


def project(cam, x):
    if cam == 1:
        K, d, xc = rig.k1, rig.d1, x
    else:
        K, d, xc = rig.k2, rig.d2, rig.r @ x + rig.t_m
    p, _ = cv2.projectPoints(xc.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, d)
    return p.reshape(2)


def precise_rest(t_rec, rest0):
    allc = {}
    for cam in (1, 2):
        K, d = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
        u, v = project(cam, rest0)
        fs = [f for f in sorted(glob.glob(os.path.join(HERE, "rest_frames", "raw", "cam%d" % cam, "*.jpg")))
              if t_rec - 1.0 <= float(os.path.basename(f)[1:-4]) <= t_rec - 0.1]
        got = [sphere_fit.refine_ball_cone(cv2.imread(f, 0), u, v, 39.0, K, d) for f in fs]
        allc[cam] = np.array([g for g in got if g is not None])
    keep = allc
    for _ in range(3):
        m = {c: np.median(keep[c], axis=0) for c in (1, 2)}
        x = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
        exp = {1: ball_pair.apparent_radius_px(rig.k1[0, 0], float(np.linalg.norm(x))),
               2: ball_pair.apparent_radius_px(rig.k2[0, 0], float(np.linalg.norm(rig.r @ x + rig.t_m)))}
        keep = {c: allc[c][np.abs(allc[c][:, 2] - exp[c]) <= GATE_PX] for c in (1, 2)}
    m = {c: np.median(keep[c], axis=0) for c in (1, 2)}
    x = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
    mad = {c: np.median(np.abs(keep[c][:, :2] - m[c][:2]), axis=0) for c in (1, 2)}
    return x, {c: (len(keep[c]), len(allc[c]), mad[c]) for c in (1, 2)}


def chords(path, rest, free):
    d = json.load(open(path)); tr = d["track"]
    f0 = bt.Floor.default().through(rest); up = f0.up
    images, rays = [], []
    for im in d["images"]:
        if not im["cone_px"]:
            continue
        r = bt.obs_from_pixel(rig, im["cam"], im["cone_px"][:2], im["cone_px"][2], im["t"], k=im["k"])
        images.append({"_ray": r, "status": None}); rays.append(r)
    stub = types.SimpleNamespace(model=tr["model"], t0=tr["t0"], floor=f0)
    fine, passing, rms, nf = sp.trajectory(images, rays, stub, f0)
    passing = passing or rays
    full = bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=free)
    ts = sorted(o.t for o in passing)
    u = TAPE_U - (TAPE_U @ up) * up; u /= np.linalg.norm(u)
    if u @ full.velocity(ts[0]) < 0:
        u = -u
    w = np.cross(up, u)
    if w @ (-TAPE_C) < 0:
        w = -w
    tt = np.linspace(ts[0], ts[-1], 3000)
    hs = np.array([full.position(t) - rest for t in tt])
    hs = hs - np.outer(hs @ up, up)
    dist = np.linalg.norm(hs, axis=1)
    out = []
    for D in (0.02, 0.03, 0.05, 0.08, 0.12):
        i = int(np.argmax(dist >= D))
        h = hs[i]
        out.append("%3.0f:%+6.2f" % (1000 * D, np.degrees(np.arctan2(h @ w, h @ u))))
    # offset of the path start from the rest ball across the roll
    h0 = hs[0]
    return "  ".join(out), 1000 * (h0 @ w), 1000 * np.sqrt(np.mean(bt.across_residuals_m(full, passing) ** 2)), 1000 * dist[0]


for s in (1, 6, 8, 11):
    path = os.path.join(HERE, "putts_c", "spin_shot%d.json" % s)
    d = json.load(open(path))
    rest0 = np.array(d["rest_xyz"])
    rest1, st = precise_rest(d["t_impact_recording_s"], rest0)
    print("shot %d  json rest %s  precise %s  diff %s mm   kept cam1 %d/%d MAD %s  cam2 %d/%d MAD %s" % (
        s, np.round(1000 * rest0, 1), np.round(1000 * rest1, 1), np.round(1000 * (rest1 - rest0), 1),
        st[1][0], st[1][1], np.round(st[1][2], 2), st[2][0], st[2][1], np.round(st[2][2], 2)))
    for name, rest in (("json rest", rest0), ("precise", rest1)):
        for free in (False, True):
            c, off, rms, d0 = chords(path, rest, free)
            print("   %-9s %-5s chords %s   path start %.1f mm from rest, %+.1f mm across   rms %.3f" % (
                name, "free" if free else "plane", c, d0, off, rms))
