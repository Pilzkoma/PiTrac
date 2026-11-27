"""Putt direction against the tape (2026-11-27c), plane vs free rolling fit.
The tape is the mean of its four edge lines on the floor (tape_edges.py on
2026-11-27c_tape_empty): -0.78 deg, edges spread 0.45 deg. Angle in the
floor between the fitted horizontal velocity and the tape (oriented along
the roll), + = towards the cameras, at the reported launch instant and at
0/25/50/75/100 % of the ray span. Rays rebuilt from the json's cone_px."""
import json, sys, types
import numpy as np
from sp1_vision import ball_track as bt, stereo_geometry, strobe_spin as sp
rig = stereo_geometry.load_rig()
TAPE_U = np.array([-0.999876, 0.007467, -0.013861])
TAPE_C = np.array([-41.3, 125.6, 462.9]) / 1000
for path in sys.argv[1:]:
    d = json.load(open(path)); tr = d["track"]; rest = np.array(d["rest_xyz"])
    f0 = bt.Floor.default().through(rest); up = f0.up
    images, rays = [], []
    for im in d["images"]:
        if not im["cone_px"]: continue
        r = bt.obs_from_pixel(rig, im["cam"], im["cone_px"][:2], im["cone_px"][2], im["t"], k=im["k"])
        images.append({"_ray": r, "status": None}); rays.append(r)
    if tr["model"] != "rolling" or len(rays) < 6:
        print(path.split("/")[-1], "model", tr["model"], "- not a rolling track, %d rays" % len(rays)); continue
    stub = types.SimpleNamespace(model=tr["model"], t0=tr["t0"], floor=f0)
    fine, passing, rms, nf = sp.trajectory(images, rays, stub, f0)
    if not passing:
        print(path, "no passing rays; all rays used"); passing = rays
    ts = sorted(o.t for o in passing)
    print("%s: rest X %+.1f Z %.1f mm (%.1f mm off the tape centre line), %d rays, t %+.0f..%+.0f ms after impact" % (
        path.split("/")[-1], 1000 * rest[0], 1000 * rest[2],
        1000 * float(np.cross(up, TAPE_U) @ (rest - TAPE_C)) * (1 if np.cross(up, TAPE_U) @ (-TAPE_C) > 0 else -1),
        len(passing), 1000 * (ts[0] - d["t_imp"]), 1000 * (ts[-1] - d["t_imp"])))
    for free in (False, True):
        full = bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=free)
        la = bt.launch(full, rest)
        v0 = full.velocity(ts[0])
        u = TAPE_U - (TAPE_U @ up) * up; u /= np.linalg.norm(u)
        if u @ v0 < 0: u = -u
        w = np.cross(up, u)
        if w @ (-TAPE_C) < 0: w = -w
        def ang(t):
            v = full.velocity(t); v = v - (v @ up) * up
            return np.degrees(np.arctan2(v @ w, v @ u))
        samples = [ts[0] + f * (ts[-1] - ts[0]) for f in (0.0, 0.25, 0.5, 0.75, 1.0)]
        print("  %s launch %+4.0fms %+6.2f | %s | |v| mid %.2f m/s | rms %.3f mm" % (
            "free " if free else "plane", 1000 * (la.get("t_s", ts[0]) - d["t_imp"]), ang(la.get("t_s", ts[0])),
            "  ".join("%+4.0fms %+6.2f" % (1000 * (t - d["t_imp"]), ang(t)) for t in samples),
            float(np.linalg.norm(full.velocity(0.5 * (ts[0] + ts[-1])))),
            1000 * np.sqrt(np.mean(bt.across_residuals_m(full, passing) ** 2))))
        tt = np.linspace(ts[0], ts[-1], 2000)
        hs = []
        for t in tt:
            p = full.position(t) - rest; hs.append(p - (p @ up) * up)
        hs = np.array(hs); dist = np.linalg.norm(hs, axis=1)
        out = []
        for D in (0.02, 0.03, 0.05, 0.08, 0.12):
            i = np.argmax(dist >= D)
            if dist[i] < D: continue
            h = hs[i]; out.append("%3.0fmm %+6.2f" % (1000 * D, np.degrees(np.arctan2(h @ w, h @ u))))
        print("        rest->path chord:  " + "  ".join(out) + "   (first ray at %.1f mm from rest)" % (1000 * dist[0]))
