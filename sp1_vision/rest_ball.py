"""The rest ball's position from cone fits on the frames before the impact.

strobe_event.find_rest_balls finds the rest ball from one Hough pair per
sampled moment: whole-pixel disparity, about +-5 mm in depth (setup check),
and on 2026-11-27c up to 10 mm. Seen from the cameras a putt along the
baseline moves across the line of sight, so that depth error lies sideways
to the putt: the fitted path started 2-11 mm beside the rest ball and the
start direction from the rest ball swung -20..+2 deg. The rolling plane
passes through the rest ball too (Floor.through), so its height came from
the same coarse point.

Here: up to MAX_FRAMES frames per camera from WINDOW_S before the impact,
sphere_fit.refine_ball_cone on each, seeded at the projection of the coarse
position; cones whose radius is more than GATE_PX from the radius the ball
must have at the triangulated range are dropped (the double outline of
2026-11-27b locked some fits on a 43-47 px circle), the rest median per
camera, triangulated, the gate applied again from that range (GATE_ROUNDS).
On the 2026-11-27 tape points and putts: 0.1-0.2 px MAD per camera; more
than MAX_MAD_PX means the ball was not lying still and nothing is refined.
"""

import cv2
import numpy as np

from sp1_vision import ball_pair, sphere_fit, strobe_capture as sc, triangulate

WINDOW_S = (1.0, 0.1)     # frames from t_imp - 1.0 s to t_imp - 0.1 s
MAX_FRAMES = 40           # per camera
MIN_FRAMES = 3            # cones kept per camera, or the seed stays
GATE_PX = 1.5
GATE_ROUNDS = 3
# A ball lying still gives 0.1-0.2 px; 2026-11-28 a ball being put down left
# 4 cones at 7.5 px that moved the "rest" 39 mm.
MAX_MAD_PX = 1.0


def _project(rig, cam, xyz):
    if cam == 1:
        K, d, x = rig.k1, rig.d1, xyz
    else:
        K, d, x = rig.k2, rig.d2, rig.r @ xyz + np.asarray(rig.t_m, float).reshape(3)
    p, _ = cv2.projectPoints(np.asarray(x, float).reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                             np.asarray(K, float), np.asarray(d, float))
    return p.reshape(2), float(np.linalg.norm(x))


def _expected_radius(rig, xyz):
    r2 = rig.r @ xyz + np.asarray(rig.t_m, float).reshape(3)
    return {1: ball_pair.apparent_radius_px(rig.k1[0, 0], float(np.linalg.norm(xyz))),
            2: ball_pair.apparent_radius_px(rig.k2[0, 0], float(np.linalg.norm(r2)))}


def refine_rest(rig, frames1, frames2, seed_xyz):
    """(xyz, info) with xyz the refined rest position in camera 1's frame
    (metres) and info {"kept": {1: n, 2: n}, "fitted": {...}, "mad_px":
    {cam: (du, dv)}}; or (None, why) when either camera keeps fewer than
    MIN_FRAMES cones. frames1/frames2: grey images of the ball lying still."""
    seed = np.asarray(seed_xyz, float).reshape(3)
    exp = _expected_radius(rig, seed)
    allc = {}
    for cam, frames in ((1, frames1), (2, frames2)):
        K, d = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
        (u, v), _ = _project(rig, cam, seed)
        cones = [sphere_fit.refine_ball_cone(f, u, v, exp[cam], K, d) for f in frames]
        allc[cam] = np.array([c for c in cones if c is not None], float).reshape(-1, 3)
        if len(allc[cam]) < MIN_FRAMES:
            return None, "cam%d: %d of %d frames gave a cone (need %d)" % (
                cam, len(allc[cam]), len(frames), MIN_FRAMES)
    keep = allc
    xyz = None
    for _ in range(GATE_ROUNDS):
        m = {cam: np.median(keep[cam], axis=0) for cam in (1, 2)}
        xyz = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
        exp = _expected_radius(rig, xyz)
        keep = {cam: allc[cam][np.abs(allc[cam][:, 2] - exp[cam]) <= GATE_PX] for cam in (1, 2)}
        for cam in (1, 2):
            if len(keep[cam]) < MIN_FRAMES:
                return None, "cam%d: %d of %d cones within %.1f px of the ball's size" % (
                    cam, len(keep[cam]), len(allc[cam]), GATE_PX)
    m = {cam: np.median(keep[cam], axis=0) for cam in (1, 2)}
    mad = {cam: np.median(np.abs(keep[cam][:, :2] - m[cam][:2]), axis=0) for cam in (1, 2)}
    for cam in (1, 2):
        if float(mad[cam].max()) > MAX_MAD_PX:
            return None, "cam%d: cone centres scatter, MAD %.2f px (at most %.1f)" % (
                cam, float(mad[cam].max()), MAX_MAD_PX)
    xyz = np.asarray(triangulate.triangulate_point(rig, m[1][:2], m[2][:2]), float)
    info = {"kept": {cam: len(keep[cam]) for cam in (1, 2)},
            "fitted": {cam: len(allc[cam]) for cam in (1, 2)},
            "mad_px": {cam: tuple(float(x) for x in mad[cam]) for cam in (1, 2)}}
    return xyz, info


def frames_before(frames, t_imp, n=MAX_FRAMES):
    """[(t, grey)] of up to n frames spread evenly over the WINDOW_S before
    t_imp, from strobe_shot's [(t, buf)] (decoded)."""
    lo, hi = t_imp - WINDOW_S[0], t_imp - WINDOW_S[1]
    sel = [(t, b) for t, b in frames if lo <= t <= hi]
    if len(sel) > n:
        idx = np.round(np.linspace(0, len(sel) - 1, n)).astype(int)
        sel = [sel[i] for i in idx]
    return [(t, sc.decode(b)) for t, b in sel]


def rest_position(rig, got, t_imp, seed_xyz):
    """(xyz, note): the refined rest position, or seed_xyz unchanged when
    refine_rest refuses; note says which, for the shot report."""
    seed = np.asarray(seed_xyz, float).reshape(3)
    f1 = [g for _, g in frames_before(got[1], t_imp)]
    f2 = [g for _, g in frames_before(got[2], t_imp)]
    if not f1 or not f2:
        return seed, "not refined: no frames in the %.1f-%.1f s before the impact" % WINDOW_S
    xyz, info = refine_rest(rig, f1, f2, seed)
    if xyz is None:
        return seed, "not refined: %s" % info
    d = 1000 * (xyz - seed)
    return xyz, ("refined from %d/%d + %d/%d cones, MAD %.2f/%.2f px, moved X %+.1f Y %+.1f "
                 "Z %+.1f mm" % (info["kept"][1], info["fitted"][1], info["kept"][2],
                                 info["fitted"][2], max(info["mad_px"][1]),
                                 max(info["mad_px"][2]), d[0], d[1], d[2]))
