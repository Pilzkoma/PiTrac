"""Tape direction from its two long edges in an empty recording
(2026-11-27c_tape_empty). The tape lies almost parallel to the baseline, so
stereo cannot place it in depth; instead each camera's edge pixels are
undistorted, their rays met with the floor (the plane through the six
tape-point ball centres, one ball radius lower, tilted along the tape by the
slope those centres show), and a 3D line fitted per edge and camera.

Edge per column: mean of FRAMES frames, Gaussian smoothed, vertical Sobel;
the strip located as the darkest row (blurred along the
tape, at least MIN_DARK below its surroundings), then within 22 px above and
below it the strongest negative (top edge, light -> dark going
down) and positive (bottom edge) gradient, parabolic subpixel. Columns kept
where both edges exceed MIN_GRAD and lie 8-40 px apart; line fit in the
undistorted image with one 3-sigma rejection pass.

    PYTHONPATH=. python3 tape_edges.py DIR
"""
import glob, os, sys
import cv2, numpy as np
from sp1_vision import ball_track as bt, stereo_geometry, strobe_spin as sp
FRAMES, MIN_GRAD, MIN_DARK = 160, 1.0, 5.0
R_BALL = 0.042672 / 2
rig = stereo_geometry.load_rig()
d = sys.argv[1]
# ball centres of 2026-11-27b_tape_points p1_2, p2_2, p3..p6 (tape_points.txt)
P = np.array([(179.6, 102.4, 468.4), (89.6, 103.2, 466.2), (-7.0, 104.5, 468.0),
              (-89.2, 104.7, 460.2), (-192.9, 105.5, 470.2), (-266.4, 105.8, 462.7)]) / 1000
c = P.mean(axis=0)
up0 = bt.Floor.default().through(c).up
Q = P - c
Qh = Q - np.outer(Q @ up0, up0)
ut = np.linalg.svd(Qh)[2][0]
slope = np.polyfit(Q @ ut, Q @ up0, 1)[0]
n = up0 - slope * ut
n /= np.linalg.norm(n)                    # floor normal tilted along the tape
p0 = c - R_BALL * n                        # a point on the floor (tape surface)
floor_ref = bt.Floor.default().through(c)

def edges(cam):
    fs = sorted(glob.glob(os.path.join(d, "raw", "cam%d" % cam, "*.jpg")))[20:20 + FRAMES]
    a = np.mean([cv2.imread(f, 0).astype(np.float32) for f in fs], axis=0)
    a = cv2.GaussianBlur(a, (0, 0), 1.5)
    gy = cv2.Sobel(a, cv2.CV_32F, 0, 1, ksize=3) / 8.0
    y0, y1 = 590, 690
    sm = cv2.blur(a, (15, 1))               # along the tape, for locating the strip
    out = {"top": [], "bot": []}
    for x in range(0, a.shape[1]):
        ym = y0 + int(np.argmin(sm[y0:y1, x]))
        around = np.r_[sm[max(y0, ym - 30):ym - 15, x], sm[ym + 15:min(y1, ym + 30), x]]
        if len(around) < 10 or np.median(around) - sm[ym, x] < MIN_DARK:
            continue
        for key, sgn, lo, hi in (("top", -1, ym - 22, ym), ("bot", 1, ym, ym + 22)):
            g = sgn * gy[lo:hi, x]
            i = int(np.argmax(g))
            if g[i] < MIN_GRAD or i == 0 or i == len(g) - 1:
                continue
            den = g[i - 1] - 2 * g[i] + g[i + 1]
            off = 0.5 * (g[i - 1] - g[i + 1]) / den if den != 0 else 0.0
            out[key].append((x, lo + i + off))
    top = dict(out["top"]); bot = dict(out["bot"])
    xs = [x for x in top if x in bot and 8 <= bot[x] - top[x] <= 40]
    return {k: np.array([(x, dct[x]) for x in xs], float) for k, dct in (("top", top), ("bot", bot))}

def to_floor(cam, pix):
    K, dist = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
    und = cv2.undistortPoints(pix.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    ray = np.column_stack([und, np.ones(len(und))])
    if cam == 1:
        o = np.zeros(3); dirs = ray
    else:                                   # cam2 -> cam1 frame: x1 = R^T (x2 - t)
        o = -rig.r.T @ rig.t_m; dirs = ray @ rig.r   # rows: R^T ray
    s = ((p0 - o) @ n) / (dirs @ n)
    return und, o + s[:, None] * dirs

res = {}
for cam in (1, 2):
    e = edges(cam)
    for key in ("top", "bot"):
        pix = e[key]
        if len(pix) < 50:
            print("cam%d %s edge: only %d columns" % (cam, key, len(pix)))
            continue
        und, X = to_floor(cam, pix)
        keep = np.ones(len(und), bool)
        for _ in range(2):
            A = np.column_stack([und[keep, 0], np.ones(keep.sum())])
            coef = np.linalg.lstsq(A, und[keep, 1], rcond=None)[0]
            r = und[:, 1] - (coef[0] * und[:, 0] + coef[1])
            sd = np.std(r[keep])
            keep = np.abs(r) < 3 * sd
        fx = rig.k1[0, 0] if cam == 1 else rig.k2[0, 0]
        Xk = X[keep]
        cm = Xk.mean(axis=0)
        u = np.linalg.svd(Xk - cm)[2][0]
        if u[0] > 0:
            u = -u                          # oriented like p1 -> p6 (towards -X)
        h = sp.heading(u, floor_ref)["direction_deg"]
        res[cam, key] = (h, cm, u)
        print("cam%d %s edge: %4d of %4d columns, x %4.0f..%4.0f px, line rms %.3f px, "
              "on the floor X %+6.1f..%+6.1f mm Z %.1f mm, direction %+.2f deg" % (
                  cam, key, keep.sum(), len(pix), pix[keep, 0].min(), pix[keep, 0].max(),
                  fx * np.std(r[keep]), 1000 * Xk[:, 0].min(), 1000 * Xk[:, 0].max(),
                  1000 * cm[2], h))
if res:
    hs = [v[0] for v in res.values()]
    um = np.mean([v[2] for v in res.values()], axis=0); um /= np.linalg.norm(um)
    cmean = np.mean([v[1] for v in res.values()], axis=0)
    print("TAPE_U = (%.6f, %.6f, %.6f)  TAPE_C_MM = (%.1f, %.1f, %.1f)  (mean edge direction, towards -X; centre)" % (
        *um, *(1000 * cmean)))
    print("mean of %d edge lines: direction %+.2f deg, spread %.2f deg" % (len(hs), np.mean(hs), np.ptp(hs)))
    for cam in (1, 2):
        if (cam, "top") in res and (cam, "bot") in res:
            print("cam%d tape width on the floor (centroid Z difference) %.1f mm" % (
                cam, 1000 * abs(res[cam, "top"][1][2] - res[cam, "bot"][1][2])))
    # sensitivity: floor slope along the tape 1 mm/m steeper
    print("floor slope used along the tape %+.2f mm/m; ball line from the points %+.2f deg" % (
        1000 * slope, sp.heading(-ut if ut[0] > 0 else ut, floor_ref)["direction_deg"]))
