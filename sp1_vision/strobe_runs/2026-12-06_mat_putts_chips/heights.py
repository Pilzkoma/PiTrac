import json, os, sys, numpy as np
sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import stereo_geometry, triangulate, ball_track
rig = stereo_geometry.load_rig()
fl = ball_track.Floor.default()
for d in sys.argv[1:]:
    r = json.load(open(os.path.expanduser(d) + "/result.json"))
    by = {}
    for im in r["images"]:
        by.setdefault(im["k"], {})[im["cam"]] = im
    rest = np.array(r["rest_xyz"])
    print(os.path.basename(d), r["status"][:40], "rest h %.1f mm" % (1000 * (fl.height_m + rest @ fl.up)))
    prev = None
    for k in sorted(by):
        p = by[k]
        if 1 not in p or 2 not in p:
            continue
        x = triangulate.triangulate_point(rig, p[1]["circle_px"][:2], p[2]["circle_px"][:2])
        h = 1000 * (fl.height_m + x @ fl.up)
        e = fl.basis().T @ (x - rest) * 1000
        fl1 = "F" if p[1]["status"] == "centre flagged" else "."
        fl2 = "F" if p[2]["status"] == "centre flagged" else "."
        print("  k%2d t=%.3f h=%5.1f mm  floor(%6.1f, %6.1f) mm  %s%s  loo %.1f/%.1f" % (
            k, p[1]["t"], h, e[0], e[1], fl1, fl2, p[1]["loo_mm"] or -1, p[2]["loo_mm"] or -1))
