import json, glob, os, sys, math, numpy as np
sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import ball_track as bt, stereo_geometry, triangulate
rig = stereo_geometry.load_rig()
fl0 = bt.Floor.default(); up = fl0.up
def flat(p): return p - (p @ up) * up
def dirdeg(vh):
    f = fl0.basis()[:, 0]
    if f @ vh < 0: f = -f
    return -math.degrees(math.atan2(float(np.cross(f, vh) @ up), float(f @ vh)))
def load(pat):
    return [(os.path.basename(d)[:6], json.load(open(d + "/result.json"))) for d in sorted(glob.glob(os.path.expanduser(pat)))]
old = load("~/shots/2026-12-06/19*_putt")
B = [r for n, r in old if n < "190700"]; A = [r for n, r in old if n > "190700"]
tape = flat(np.mean([r["rest_xyz"] for r in B], 0) - np.mean([r["rest_xyz"] for r in A], 0))
tape_dir = dirdeg(tape)
recs = [(n, r) for n, r in old if n > "190700"] + load("~/shots/2026-12-06/212*_putt")
cols = {"chord(sent)": [], "line": [], "curve@rest": [], "curvature": []}
for n, r in recs:
    rest = np.array(r["rest_xyz"]); v = np.array(r["launch"]["velocity"])
    e_al = flat(v); e_al /= np.linalg.norm(e_al); e_lat = np.cross(up, e_al)
    ims = [im for im in r["images"] if im["status"] is None]
    by_k = {}
    for im in ims: by_k.setdefault(im["k"], {})[im["cam"]] = im
    pts = []
    for k, d in sorted(by_k.items()):
        if 1 in d and 2 in d:
            X = np.asarray(triangulate.triangulate_point(rig, d[1]["circle_px"][:2], d[2]["circle_px"][:2]), float)
            pts.append(X - rest)
    P = np.array(pts)
    s = P @ e_al; q = P @ e_lat
    keep = s > 0.02          # off the rest spot
    s, q = s[keep], q[keep]
    b1 = np.polyfit(s, q, 1); b2 = np.polyfit(s, q, 2)
    base = dirdeg(e_al)
    line = base - math.degrees(math.atan(b1[0]))
    curve = base - math.degrees(math.atan(b2[1]))      # slope at s = 0 (the rest)
    vals = {"chord(sent)": r["launch"]["direction_deg"], "line": line, "curve@rest": curve}
    for k_, v_ in vals.items(): cols[k_].append(v_ - tape_dir)
    cols["curvature"].append(b2[0])
    print("%s v %.2f n %2d len %3.0f mm  " % (n, r["launch"]["speed_mps"], len(s), 1000 * (s.max() - s.min())) +
          "  ".join("%s %+5.2f" % (k_, v_ - tape_dir) for k_, v_ in vals.items()) + "  bend %+.3f/m" % b2[0])
for k_ in ("chord(sent)", "line", "curve@rest"):
    a = np.array(cols[k_]); print("%-12s vs tape: mean %+5.2f  sd %4.2f  rms %4.2f  max %4.2f" % (k_, a.mean(), a.std(), np.sqrt((a**2).mean()), abs(a).max()))
