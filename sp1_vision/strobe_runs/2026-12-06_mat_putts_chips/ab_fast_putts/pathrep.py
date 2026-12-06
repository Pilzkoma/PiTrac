import sys, os, io, math, contextlib, numpy as np
sys.path.insert(0, os.getcwd())
from sp1_vision import live_replay, ball_track as bt
fl0 = bt.Floor.default(); up = fl0.up
def flat(p): return p - (p @ up) * up
def dirdeg(vh):
    f = fl0.basis()[:, 0]
    if f @ vh < 0: f = -f
    return -math.degrees(math.atan2(float(np.cross(f, vh) @ up), float(f @ vh)))
for d in sys.argv[1:]:
    d = os.path.expanduser(d)
    with contextlib.redirect_stdout(io.StringIO()):
        shots = live_replay.fast_replay(d, None, out=lambda s: None)
    for s in shots:
        r = s["result"]; la = r.get("launch")
        if not la or not r.get("track"): continue
        T = r["track"]; ok = [im["t"] for im in r["images"] if im["status"] is None]
        P = [flat(T.position(t)) for t in (la["t_s"], max(ok))]
        v = flat(np.asarray(la.get("velocity", [0, 0, 0]), float))
        print("%-12s %s sent %+6.2f (%s)  path %+6.2f  velocity %+6.2f  len %3.0f mm" % (
            os.path.basename(d), os.path.basename(os.getcwd()), la["direction_deg"], la["direction_from"], dirdeg(P[1] - P[0]),
            dirdeg(v) if np.linalg.norm(v) > 0 else float("nan"), 1000 * np.linalg.norm(P[1] - P[0])), flush=True)
