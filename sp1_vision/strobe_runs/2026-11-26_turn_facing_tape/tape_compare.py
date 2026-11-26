"""Putt direction against the tape, plane vs free rolling fit, along the track.
Angle in the floor plane between the fitted velocity and the tape (oriented
along the roll), + = towards the cameras. Tape points from band_one_cam.py
(ray of the camera that sees the ball whole, met with the floor through mitte)."""
import json, sys, types
import numpy as np
from sp1_vision import ball_track as bt, stereo_geometry, strobe_spin as sp
rig = stereo_geometry.load_rig()
MID = np.array([-30.2, 104.2, 452.4]) / 1000
LINKS = np.array([234.6, 102.7, 458.1]) / 1000   # band_links (X+)
RECHTS = np.array([-289.9, 106.0, 457.0]) / 1000  # band_rechts (X-)
for path in sys.argv[1:]:
    d = json.load(open(path)); tr = d["track"]; rest = np.array(d["rest_xyz"])
    f0 = bt.Floor.default().through(rest); up = f0.up
    images, rays = [], []
    for im in d["images"]:
        if not im["cone_px"]: continue
        r = bt.obs_from_pixel(rig, im["cam"], im["cone_px"][:2], im["cone_px"][2], im["t"], k=im["k"])
        images.append({"_ray": r, "status": None}); rays.append(r)
    if tr["model"] != "rolling" or len(rays) < 6:
        print(path, "not a rolling track"); continue
    stub = types.SimpleNamespace(model=tr["model"], t0=tr["t0"], floor=f0)
    fine, passing, rms, nf = sp.trajectory(images, rays, stub, f0)
    if not passing:
        print(path, "no passing rays; all rays used"); passing = rays
    ts = sorted(o.t for o in passing)
    print("%s: rest X %+.1f Z %.1f mm, %d rays, t %+.0f..%+.0f ms after impact" % (
        path.split("/")[-1], 1000 * rest[0], 1000 * rest[2], len(passing),
        1000 * (ts[0] - d["t_imp"]), 1000 * (ts[-1] - d["t_imp"])))
    for free in (False, True):
        full = bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=free)
        la = bt.launch(full, rest)
        v0 = full.velocity(la["t_s"]) if "t_s" in la else full.velocity(ts[0])
        end = RECHTS if v0[0] < 0 else LINKS
        for name, tp in (("half", end - MID), ("whole", LINKS - RECHTS)):
            u = tp - (tp @ up) * up; u /= np.linalg.norm(u)
            if u @ v0 < 0: u = -u
            w = np.cross(up, u)
            if w @ (-MID) < 0: w = -w             # towards the cameras
            def ang(t):
                v = full.velocity(t); v = v - (v @ up) * up
                return np.degrees(np.arctan2(v @ w, v @ u))
            samples = [la.get("t_s", ts[0])] + [ts[0] + f * (ts[-1] - ts[0]) for f in (0.25, 0.5, 0.75, 1.0)]
            print("  %s tape %-5s %s | rms %.3f mm" % (
                "free " if free else "plane", name,
                "  ".join("%+4.0fms %+6.2f" % (1000 * (t - d["t_imp"]), ang(t)) for t in samples),
                1000 * np.sqrt(np.mean(bt.across_residuals_m(full, passing) ** 2))))
