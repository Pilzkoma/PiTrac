"""Plane vs free rolling fit on strobe_spin result jsons (spin_shotK.json): direction
with a jackknife over periods, across-ray rms and switch, on the passing rays.
Run from the repo root: PYTHONPATH=. python3 plane_vs_free.py RUNDIR/spin_shot*.json
Written for the taped-line putts (2026-11-24 results.txt, section 3)."""
import json, sys, types
import numpy as np
from sp1_vision import ball_track as bt, stereo_geometry, strobe_spin as sp
rig = stereo_geometry.load_rig()
for path in sys.argv[1:]:
    d = json.load(open(path)); tr = d["track"]; rest = np.array(d["rest_xyz"])
    f0 = bt.Floor.default().through(rest)
    images, rays = [], []
    for im in d["images"]:
        if not im["cone_px"]: continue
        r = bt.obs_from_pixel(rig, im["cam"], im["cone_px"][:2], im["cone_px"][2], im["t"], k=im["k"])
        images.append({"_ray": r, "status": None}); rays.append(r)
    stub = types.SimpleNamespace(model=tr["model"], t0=tr["t0"], floor=f0)
    fine, passing, rms, nf = sp.trajectory(images, rays, stub, f0)
    if not passing:
        print(path.split("/")[-1], "no passing; using all rays")
        passing = rays
    ts = [o.t for o in passing]; tm = 0.5 * (min(ts) + max(ts))
    ks = sorted(set(o.k for o in passing))
    out = {}
    for free in (False, True):
        full = bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=free)
        h = sp.heading(full.velocity(tm), f0)["direction_deg"]
        jk = []
        for k in ks:
            sub = [o for o in passing if o.k != k]
            try:
                t1 = bt.fit_track(sub, "rolling", tr["t0"], f0, 0.0, full.t_switch, free)
            except ValueError:
                continue
            jk.append(sp.heading(t1.velocity(tm), f0)["direction_deg"])
        jk = np.array(jk); n = len(jk)
        se = np.sqrt((n - 1) / n * np.sum((jk - jk.mean()) ** 2))
        rr = 1000 * np.sqrt(np.mean(bt.across_residuals_m(full, passing) ** 2))
        out[free] = "%s dir %+6.2f +- %.2f (jackknife, %d periods) rms %.3f switch %s" % (
            "free " if free else "plane", h, se, n, rr, "-" if full.t_switch is None else "%+.0f" % (1000 * (full.t_switch - d["t_imp"])))
    print("%-20s %d rays | %s | %s" % (path.split("/")[-1], len(passing), out[False], out[True]))
