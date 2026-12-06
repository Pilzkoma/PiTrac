#!/usr/bin/env python3
"""A recorded shot from frames to trajectory and spin (ball marks, part 4).

    python -m sp1_vision.strobe_spin RECDIR [--max-rpm N] [--shot K] [--sheet]
                                            [--compare-stereo]

Works on what `strobe_shot --trigger` saved (RECDIR/raw/cam1|cam2/*.jpg and,
from 2026-11-21 on, RECDIR/trigger.json). With the offset trigger the two
cameras never see the same instant (cam2 1 ms after cam1), so there are no
stereo pairs to triangulate; instead (spec 2026-11-22-trajectory-spin):

1. Rest ball and impact as strobe_event finds them (the ball is still, the
   offset does not matter); flight window and positive images as
   strobe_event.flight, before its stereo step.
2. Every frame on the trigger grid at its flash centre (shot_times): image
   times, not arrival times.
3. Circle candidates per camera and frame on the positive image, each one a
   ray at its own time (ball_track.obs_from_pixel); ball_track.associate
   keeps the ones one path through the rest ball explains (flight or
   rolling).
4. Each kept image: the cone fit (sphere_fit.refine_ball_cone) on the plain
   image gives the precise ray; the fine trajectory is fitted to those rays
   (a rolling one free of the floor plane where both cameras see the ball,
   ball_track.free_rolling; owner ruling 2026-11-24).
   Its centre for orienting is the point on its own ray at the track's
   depth for its time - across from the image, along from the fit (10 mm
   along ~0.8 deg). The leave-one-out across residual gates it: above
   orientation_check.CENTRE_FLAG_MM the image is listed, not oriented (1 mm
   across ~3.7 deg of pose), and the track is refitted without it (R21) -
   orientation, launch and the gate below use that track and its rays.
   A track is a shot only with at least MIN_TRACK_OBS images, an across-ray
   rms of its cone rays of at most MAX_TRACK_RMS_MM, a launch faster than
   strobe_event.MIN_SPEED_MPS and a launch not at the edge of the window
   associate scans (rulings R16, R20: on the 2026-11-12 chips, clutter near
   the rest ball made "rolling" tracks); otherwise it is listed as
   rejected, with no orientation and no spin.
5. orient_image per gated image, poses into camera 1's frame (a putt's
   sliding phase, before the track's switch, left out: rolling_phase), spin_fit over
   them with dt_pair_s = cam2's flash minus cam1's (0 without trigger.json
   or without an offset: then only --max-rpm gives a rate, and the result
   names that assumption).

Prints per shot the trajectory table, the image table, launch and spin
(coarse and fine side by side, or the refusal) and writes
RECDIR/spin_shotK.json; --sheet adds RECDIR/spin_shotK_sheet.jpg, the
unwrapped caps of the oriented images. --compare-stereo (acceptance 1)
compares the ray track at the window midpoint with the passing cone centres
of both cameras triangulated pairwise (simultaneous recordings only; the
judged reference, owner 2026-11-24) and, for the record, with
strobe_event.flight's Hough-circle stereo (fit_motion's inliers, R18), each
reference fitted with the same model (fit_points), each method's across
residual about its own track. A shot that fails with an unexpected error is
reported and the run goes on (R19).

Direction zero is provisional: camera 1's X axis on the floor, positive to
the right seen from behind the ball (spec section 3).
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sp1_vision import ball_orientation, ball_pair, ball_track  # noqa: E402
from sp1_vision import frame_analysis, mark_map, orientation_check  # noqa: E402
from sp1_vision import rest_ball, shot_times, sphere_fit, spin_fit, stereo_geometry  # noqa: E402
from sp1_vision import strobe_event, strobe_shot, triangulate  # noqa: E402

FLIGHT_FROM_S = 0.02        # window starts this long before impact (as flight)
SYMMETRY_DEG = (72.0, 120.0, 144.0, 180.0)   # the mark set's symmetry misses
SYMMETRY_TOL_DEG = 6.0
# Shot gate (controller ruling R16), today's strobe_event thresholds.
MIN_TRACK_OBS = strobe_event.MIN_INLIERS
LAUNCH_EDGE_S = ball_track.LAUNCH_WINDOW_S - 0.001
MAX_TRACK_RMS_MM = 0.8      # R20: kept rays' across rms, the scale of CENTRE_FLAG_MM
MAX_FLAGGED_SHARE = 0.25    # R21: share of a track's images its fit may leave out
# 2026-12-06 mat putts: an instant whose two images are both off the track
# the same way is the ball off its path (a hop while a hard putt slides),
# not two bad centres. Agreeing to this across the rays, the pair leaves the
# fit as "off path", outside MAX_FLAGGED_SHARE; bad images and off-path
# pairs together at most MAX_REMOVED_SHARE.
PAIR_AGREE_MM = 0.8         # the scale of CENTRE_FLAG_MM
MAX_REMOVED_SHARE = 0.5


# ---- analysis ---------------------------------------------------------------

def period_s(info):
    if info and info.get("period_us"):
        return info["period_us"] * 1e-6
    return shot_times.DEFAULT_PERIOD_S


def _camera(rig, cam):
    return (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)


def observations(rig, frames, grid, info):
    """Every circle candidate on the positive images as an Obs at its image
    time; ref = (cam, frame index, (u, v, r)). Returns (obs, noise frames):
    a frame with more than strobe_event.MAX_CANDIDATES circles is a noise
    image and skipped, as strobe_event does."""
    low, high = ball_pair.radius_bounds_px(rig)
    per = period_s(info)
    obs, noisy = [], 0
    for k, i1, i2 in grid:
        for cam, idx in ((1, i1), (2, i2)):
            if idx is None:
                continue
            cands = frame_analysis.ball_candidates(frames["cam%d" % cam][idx][1], low, high)
            if len(cands) > strobe_event.MAX_CANDIDATES:
                noisy += 1
                continue
            t = shot_times.frame_time_s(k, cam, info, per)
            for c in cands:
                obs.append(ball_track.obs_from_pixel(rig, cam, c[:2], c[2], t, k=k,
                                                     ref=(cam, idx, c)))
    return obs, noisy


def centre_on_ray(o, track):
    """The point on o's ray closest to the track's position at o.t (cam1)."""
    p = track.position(o.t)
    return o.origin + float((p - o.origin) @ o.direction) * o.direction


def _in_camera(rig, cam, x1):
    return x1 if cam == 1 else rig.r @ x1 + rig.t_m


def _cone_rays(rig, frames, kept):
    """The kept images with their cone rays: (images, rays); images in time
    order, each with "_ray" (its cone Obs, or None and status "cone
    refused")."""
    images, rays = [], []
    for o in sorted(kept, key=lambda o: (o.t, o.cam)):
        cam, idx, circle = o.ref
        gray = frames["cam%d" % cam][idx][0]
        K, dist = _camera(rig, cam)
        cone = sphere_fit.refine_ball_cone(gray, circle[0], circle[1], circle[2], K, dist)
        im = {"t": o.t, "cam": cam, "k": o.k, "circle_px": [float(x) for x in circle],
              "cone_px": None, "loo_mm": None, "across_mm": None, "status": None,
              "orientation": None, "spin": None, "_ray": None, "_frame": (cam, idx)}
        if cone is None:
            im["status"] = "cone refused"
        else:
            im["cone_px"] = [float(x) for x in cone]
            ray = ball_track.obs_from_pixel(rig, cam, cone[:2], cone[2], o.t, k=o.k, ref=o.ref)
            im["_ray"] = ray
            rays.append(ray)
        images.append(im)
    return images, rays


def _fit(rays, model, t0, floor):
    # R5's rule for the size term, as associate applies it; a putt slides,
    # then rolls (ball_track.fit_rolling, 2026-11-23); free of the plane
    # where both cameras fix the depth (owner ruling 2026-11-24)
    w = ball_track._size_weight(rays)
    if model == "rolling":
        return ball_track.fit_rolling(rays, t0, floor, w,
                                      free=ball_track.free_rolling(rays))
    return ball_track.fit_track(rays, model, t0, floor, w)


def path_end(rays):
    """The last instant the track rests on (ball_track.launch's t_end), None
    without rays."""
    return max(o.t for o in rays) if rays else None


def launch_track(track, rays):
    """The track the launch is read from. A rolling track fitted free of the
    floor plane is refitted on the plane from the same rays (owner
    2026-11-28, "nehmen wir Ebene": the free start carried ~2 deg of vertical
    noise, putts starting into the floor, and as much sideways, where depth
    is stereo's weak direction; the floor is flat to 0.5 mm, 2026-11-27c).
    Anything else, or a refit that fails, is returned as it is."""
    if (track.model != "rolling" or not getattr(track, "free", False)
            or len(rays) < ball_track.MIN_KEPT):
        return track
    try:
        return ball_track.fit_rolling(rays, track.t0, track.floor,
                                      ball_track._size_weight(rays), free=False)
    except ValueError:
        return track


def _off_path_mate(rays, loo, i, fit, flag_m):
    """Index of the other camera's ray of ray i's instant (same k) when it is
    flagged too and both lie off the fit the same way (across vectors within
    PAIR_AGREE_MM): the ball off its path, not two bad centres. Else None."""
    o = rays[i]
    if o.k is None:
        return None
    for j, r in enumerate(rays):
        if j != i and r.k == o.k and r.cam != o.cam and loo[j] > flag_m:
            e = ball_track.across_vectors_m(fit, [o, r])
            if 1000.0 * float(np.linalg.norm(e[0] - e[1])) <= PAIR_AGREE_MM:
                return j
            return None
    return None


def trajectory(images, rays, track, floor):
    """The fine track and the rays it rests on (controller ruling R21).

    All cone rays are fitted, each one's leave-one-out across residual is
    taken, and the track is refitted without the rays whose residual
    exceeds CENTRE_FLAG_MM. Why: one bad image (a wrong centre within
    associate's 4 mm) otherwise pulls the fit and the shot's rms, and a
    good shot would be lost to an image the leave-one-out check already
    flags.

    Worst first: while a bad ray is in every other ray's leave-one-out fit
    it pulls them too (a clean neighbour of a 3 mm miss read 0.87 mm on a
    synthetic chip), so only the worst ray above the flag goes per pass and
    the rest are measured again without it. At most MAX_FLAGGED_SHARE of the
    rays may go: peeled without a limit, a set scattered 1.6 mm throughout
    (clutter) shrank to 18 of 98 rays at 0.36 mm rms and passed R20. When
    the limit is reached, or fewer than MIN_KEPT would remain, passing is
    empty and the shot fails the gate.

    An instant whose two images are both above the flag and off the fit the
    same way (_off_path_mate) goes as one, the ball off its path ("off
    path", 2026-12-06): outside MAX_FLAGGED_SHARE and n_flagged, with the
    bad images at most MAX_REMOVED_SHARE of the rays.

    The flagged images stay listed ("centre flagged"); images without a
    residual are "centre unchecked" (too few cone rays, or a rank-deficient
    refit); neither is in the fit. Fills loo_mm, across_mm (about the
    returned track) and those statuses in images. Returns (track, passing
    rays, their across rms in mm about it or None, number of rays flagged);
    the track is the association's when there are fewer than MIN_KEPT cone
    rays."""
    fine, passing, loo_of = track, [], {}
    flag_m = orientation_check.CENTRE_FLAG_MM / 1000.0
    budget = int(MAX_FLAGGED_SHARE * len(rays))
    removable = int(MAX_REMOVED_SHARE * len(rays))
    current, n_bad, off_path = list(rays), 0, set()
    while len(current) >= ball_track.MIN_KEPT:
        try:
            fit = _fit(current, track.model, track.t0, floor)
            loo = ball_track.loo_across_m(current, track.model, track.t0, floor,
                                          fit.t_switch, fit.free)
        except ValueError:      # a fit or a leave-one-out set rank-deficient
            break
        fine = fit
        loo_of.update(zip((id(r) for r in current), loo))
        worst = int(np.argmax(loo))
        if loo[worst] <= flag_m:
            passing = current
            break
        mate = _off_path_mate(current, loo, worst, fit, flag_m)
        gone = (worst,) if mate is None else (worst, mate)
        if mate is None and n_bad >= budget:
            break               # the limit: not one track with a bad image
        if len(rays) - len(current) + len(gone) > removable:
            break               # nor one the ball leaves at most instants
        if mate is None:
            n_bad += 1
        else:
            off_path.update(id(current[i]) for i in gone)
        current = [r for i, r in enumerate(current) if i not in gone]
    n_flagged = 0
    for im in images:
        ray = im["_ray"]
        if ray is None:
            continue
        im["across_mm"] = 1000.0 * float(ball_track.across_residuals_m(fine, [ray])[0])
        if id(ray) not in loo_of:
            im["status"] = "centre unchecked"
            continue
        im["loo_mm"] = 1000.0 * float(loo_of[id(ray)])
        if id(ray) in off_path:
            im["status"] = "off path"
        elif im["loo_mm"] > orientation_check.CENTRE_FLAG_MM:
            im["status"] = "centre flagged"
            n_flagged += 1
    rms = None
    if passing:
        rms = 1000.0 * float(np.sqrt(np.mean(
            ball_track.across_residuals_m(fine, passing) ** 2)))
    return fine, passing, rms, n_flagged


def _orient(rig, mmap, frames, images, fine):
    """orient_image for every image still without a status; returns the poses
    (camera 1's frame) with the image each came from."""
    poses = []
    for im in images:
        if im["status"] is not None:
            continue
        cam, idx = im["_frame"]
        K, dist = _camera(rig, cam)
        centre = _in_camera(rig, cam, centre_on_ray(im["_ray"], fine))
        got, unwrapped, blobs = ball_orientation.orient_image(
            frames["cam%d" % cam][idx][0], K, dist, centre, mmap)
        im["_unwrapped"], im["_blobs"], im["_orientation"] = unwrapped, blobs, got
        if isinstance(got, ball_orientation.Orientation):
            im["status"] = "oriented"
            im["orientation"] = "%d marks, rms %.2f deg" % (len(got.matched), got.rms_deg)
            R1 = orientation_check.cam1_rotation(rig, "cam%d" % cam, got.R)
            poses.append((spin_fit.Pose(im["t"], cam, im["k"], R1), im))
        else:
            im["status"] = "orientation refused: %s" % got.reason
    return poses


def rolling_phase(posed, track):
    """(fitted, sliding): the [(Pose, image)] the spin fit gets and the ones
    before the track's slide -> roll switch it leaves out (all fitted without
    a switch). While it slides the ball spins up from about nothing; the
    spin model's one constant deceleration cannot follow that and the
    rolling part at once - on 2026-11-18 putt 3 it overshot v/r by 12 % at
    the last pose (owner ruling 2026-11-24)."""
    ts = getattr(track, "t_switch", None)
    if ts is None:
        return list(posed), []
    return ([x for x in posed if x[0].t >= ts], [x for x in posed if x[0].t < ts])


def symmetry_label(miss_deg):
    """' (symmetry 72)' when a dropped pose misses by one of the mark set's
    symmetry angles, else ''."""
    if miss_deg is None:
        return ""
    for s in SYMMETRY_DEG:
        if abs(miss_deg - s) <= SYMMETRY_TOL_DEG:
            return " (symmetry %.0f)" % s
    return ""


def shot_rejection(n_kept, launch, t_imp, across_rms_mm, n_flagged=0, n_rays=None):
    """Why a ray track is not a shot (controller rulings R16, R20), or None:
    fewer than MIN_TRACK_OBS images whose cone rays pass the centre check
    (trajectory, R21), those rays' across rms about the track refitted on
    them above MAX_TRACK_RMS_MM (or none to measure it: None), a launch
    speed not above strobe_event.MIN_SPEED_MPS, or a launch at the edge of
    the window associate scans (a clutter path pinned to the
    window's end, 2026-11-12 chips impact 5). The rms is what told the
    clutter "rolling" tracks of that recording (1.1-1.6 mm) from its chips
    (0.2-0.35 mm). Checked first: more than MAX_FLAGGED_SHARE of the n_rays
    cone rays flagged by the centre check (trajectory's limit)."""
    if n_rays and n_flagged > MAX_FLAGGED_SHARE * n_rays:
        return "%d of %d images fail the centre check (at most %.0f %%)" % (
            n_flagged, n_rays, 100 * MAX_FLAGGED_SHARE)
    if n_kept < MIN_TRACK_OBS:
        return "%d images on the track pass the centre check (need %d)" % (
            n_kept, MIN_TRACK_OBS)
    if across_rms_mm is None:
        return "no cone-fitted image to measure the track's across rms"
    if across_rms_mm > MAX_TRACK_RMS_MM:
        return "across rms %.2f mm > %.1f" % (across_rms_mm, MAX_TRACK_RMS_MM)
    if launch["speed_mps"] <= strobe_event.MIN_SPEED_MPS:
        return "launch speed %.2f m/s (need > %.2f)" % (launch["speed_mps"],
                                                        strobe_event.MIN_SPEED_MPS)
    if abs(launch["t_s"] - t_imp) > LAUNCH_EDGE_S:
        return "launch %+.1f ms from the impact, at the edge of the +-%.0f ms window" % (
            (launch["t_s"] - t_imp) * 1000, ball_track.LAUNCH_WINDOW_S * 1000)
    return None


def analyse_shot(rig, mmap, frames, grid, info, rest_xyz, t_imp, floor, max_rpm=None,
                 rest_refined=True, putt_spin=False):
    """One shot from its frames to trajectory and spin (module docstring).

    frames = {"cam1": [(gray, positive)], "cam2": [...]} indexed as grid
    [(k, i1, i2)] refers to them; times are grid times (shot_times), t_imp in
    the same base. Returns {"track", "info", "launch", "images", "spin",
    "components", "status", ...}; track None and status "no track: ..." when
    no path through the rest ball is supported; status "rejected: ..." (track
    and launch kept for the report, nothing oriented, spin None) when the
    track fails shot_rejection."""
    out = {"t_imp": float(t_imp), "rest_xyz": np.asarray(rest_xyz, float).reshape(3),
           "track": None, "info": None, "launch": None, "images": [], "spin": None,
           "components": None, "coarse_components": None, "status": None,
           "across_rms_mm": None, "_rays": []}
    obs, noisy = observations(rig, frames, grid, info)
    out["n_obs"], out["noise_frames"] = len(obs), noisy
    try:
        track, kept, ainfo = ball_track.associate(obs, rest_xyz, t_imp, floor)
    except ValueError as e:
        out["status"] = "no track: %s" % e
        return out
    images, rays = _cone_rays(rig, frames, kept)
    fine, passing, rms, n_flagged = trajectory(images, rays, track, track.floor)
    out.update(track=fine, info=ainfo, images=images, _rays=passing,
               launch=ball_track.launch(launch_track(fine, passing), rest_xyz,
                                        chord=rest_refined, t_end=path_end(passing)),
               across_rms_mm=rms,
               fine_fit=fine is not track, n_track_rays=len(passing))
    why = shot_rejection(len(passing), out["launch"], t_imp, rms, n_flagged, len(rays))
    if why:
        out["status"] = "rejected: %s" % why
        for im in images:
            im["status"] = im["status"] or "shot rejected"
        return out

    if fine.model == "rolling" and not putt_spin:
        # owner 2026-11-29: a putt's spin plays no part, the simulator takes
        # speed and direction; orienting its ~120 images is skipped
        # (--putt-spin still fits it, for the rolling acceptance checks)
        out["status"] = "rolling: no spin for a rolling ball (--putt-spin to fit it)"
        return out

    posed, sliding = rolling_phase(_orient(rig, mmap, frames, images, fine), fine)
    for _, im in sliding:
        im["spin"] = "sliding, not fitted"
    f1, f2 = shot_times.flash_times_s(info)
    spin = spin_fit.fit_spin([p for p, _ in posed], fine.model, dt_pair_s=max(0.0, f2 - f1),
                             max_rpm=max_rpm)
    by_pose = dict((id(p), im) for p, im in posed)
    for p in spin.used:
        by_pose[id(p)]["spin"] = "used"
    for p, miss in spin.dropped:
        by_pose[id(p)]["spin"] = ("not fitted" if miss is None else
                                  "dropped, miss %.1f deg%s" % (miss, symmetry_label(miss)))
    out["spin"] = spin
    out["status"] = "spin" if spin.refusal is None else "no spin: %s" % spin.refusal
    v = out["launch"]["velocity"]
    if spin.omega is not None:
        out["components"] = spin_fit.spin_components(spin.omega, v, floor.up)
    if spin.coarse is not None:
        out["coarse_components"] = spin_fit.spin_components(spin.coarse, v, floor.up)
    return out


def heading(v, floor):
    """speed, launch angle and direction of a velocity, as ball_track.launch
    reports them (direction against camera 1's X on the floor, + right)."""
    v = np.asarray(v, float)
    speed = float(np.linalg.norm(v))
    up = floor.up
    vh = v - (v @ up) * up
    f = floor.basis()[:, 0]
    if f @ vh < 0:
        f = -f
    return {"speed_mps": speed,
            "launch_deg": math.degrees(math.asin(float(v @ up) / speed)),
            "direction_deg": -math.degrees(math.atan2(float(np.cross(f, vh) @ up),
                                                      float(f @ vh)))}


class _Stereo(object):
    """What strobe_event.fit_motion reads of a BallPair."""

    def __init__(self, xyz):
        self.xyz_m = xyz


SAME_INSTANT_S = 1e-4      # cone pairs: both images at one flash


def cone_stereo_points(rig, res):
    """Acceptance 1's judged reference (owner, 2026-11-24): the passing cone
    centres of both cameras at one instant, triangulated pairwise -
    classical stereo on the same centres the ray fit rests on. Why: on the
    2026-11-18 chips the Hough circles strobe_event triangulates scatter
    4-11 mm and carried the whole disagreement; with the cone centres the
    two methods agreed within 1 %. It is therefore not independent of the
    centres; it tests the ray method (one model through all rays) against
    pairwise triangulation, not the centres. [(t, k, xyz)] in period order;
    empty for an offset recording (no two images at one instant)."""
    passing = set(id(r) for r in res["_rays"])
    by_k = {}
    for im in res["images"]:
        if im.get("_ray") is not None and id(im["_ray"]) in passing:
            by_k.setdefault(im["k"], {})[im["cam"]] = im
    out = []
    for k in sorted(by_k):
        m = by_k[k]
        if 1 in m and 2 in m and abs(m[1]["t"] - m[2]["t"]) <= SAME_INSTANT_S:
            x = triangulate.triangulate_point(rig, m[1]["cone_px"][:2], m[2]["cone_px"][:2])
            out.append((m[1]["t"], k, np.asarray(x, float)))
    return out


def _reference_fit(track, pts, t_mid, floor):
    """Reference points [(t, k, xyz)] fitted with the ray track's model
    (fit_points, same t0, switch and freedom from the plane): (heading at t_mid, rms of each point's
    offset from that fit across camera 1's line of sight in mm, per point
    the distance from either track). fit_points' ValueError propagates."""
    st = ball_track.fit_points([t for t, _, _ in pts], [x for _, _, x in pts],
                               track.model, track.t0, track.floor, track.t_switch,
                               track.free)
    across = []
    for t, _k, x in pts:
        d = x - st.position(t)
        los = x / np.linalg.norm(x)
        across.append(float(np.linalg.norm(d - (d @ los) * los)))
    points = [{"t": t, "k": k, "xyz_m": x,
               "from_rays_mm": 1000.0 * float(np.linalg.norm(track.position(t) - x)),
               "from_stereo_fit_mm": 1000.0 * float(np.linalg.norm(st.position(t) - x))}
              for t, k, x in pts]
    return (heading(st.velocity(t_mid), floor),
            1000.0 * float(np.sqrt(np.mean(np.square(across)))), points)


def compare_stereo(res, stereo, floor, cone=()):
    """Acceptance 1: the ray track against two references, both fitted with
    the ray fit's model and compared at the midpoint of the ray fit's image
    times.

    cone = cone_stereo_points: the judged reference (owner, 2026-11-24),
    returned under "cone" = {n_pairs, refusal, heading, across_rms_mm,
    points}.

    stereo = [(t, k, xyz)]: strobe_event.flight's positions at their cam1
    frames' grid times, kept for the record (top-level keys, as before).
    Only the inliers of strobe_event.fit_motion count (controller ruling
    R18; one wrong find_ball_pair hit would otherwise pull the stereo
    velocity), of those the ones at the ray fit's periods.

    Each residual is about its OWN track, as rms: rays - the kept cone rays'
    across distance from the ray track; references - the part of each
    point's offset from its fit across camera 1's line of sight."""
    track, rays = res["track"], res["_rays"]
    out = {"n_stereo": len(stereo), "n_outliers": 0, "n_used": 0, "refusal": None,
           "cone": {"n_pairs": len(cone), "refusal": None}}
    if not rays:
        out["refusal"] = out["cone"]["refusal"] = "no ray track"
        return out
    ts = [im["t"] for im in res["images"]]
    t_mid = 0.5 * (min(ts) + max(ts))
    ray_res = ball_track.across_residuals_m(track, rays)
    out.update(t_mid=t_mid, rays=heading(track.velocity(t_mid), floor),
               rays_across_rms_mm=1000.0 * float(np.sqrt(np.mean(ray_res ** 2))))

    c = out["cone"]
    if len(cone) < ball_track.MIN_KEPT:
        c["refusal"] = "too few cone pairs at one instant (%d)" % len(cone)
    else:
        try:
            c["heading"], c["across_rms_mm"], c["points"] = _reference_fit(
                track, cone, t_mid, floor)
        except ValueError as e:
            c["refusal"] = "cone fit: %s" % e

    if len(stereo) < ball_track.MIN_KEPT:
        out["refusal"] = "too few stereo positions (%d)" % len(stereo)
        return out
    inl, _v, _rms = strobe_event.fit_motion([(t, _Stereo(np.asarray(x, float)))
                                             for t, _k, x in stereo])
    out["n_outliers"] = int(len(stereo) - inl.sum())
    periods = set(im["k"] for im in res["images"])
    pts = [(t, k, np.asarray(x, float)) for (t, k, x), ok in zip(stereo, inl)
           if ok and k in periods]
    out["n_used"] = len(pts)
    if len(pts) < ball_track.MIN_KEPT:
        out["refusal"] = "too few stereo inliers at the ray fit's periods (%d)" % len(pts)
        return out
    try:
        out["stereo"], out["stereo_across_rms_mm"], out["points"] = _reference_fit(
            track, pts, t_mid, floor)
    except ValueError as e:
        out["refusal"] = "stereo fit: %s" % e
    return out


# ---- output -----------------------------------------------------------------

def _plain(x):
    if isinstance(x, dict):
        return dict((str(k), _plain(v)) for k, v in x.items() if not str(k).startswith("_"))
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, set):
        return sorted(_plain(v) for v in x)
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, np.generic):
        return x.item()
    return x


def _pose_ref(p):
    return {"t": p.t, "cam": p.cam, "k": p.k}


def _spin_json(s):
    if s is None:
        return None
    rpm = spin_fit.RAD_S_PER_RPM
    return {"model": s.model, "refusal": s.refusal, "assumption": s.assumption,
            "omega_rad_s": s.omega,
            "rpm": None if s.omega is None else float(np.linalg.norm(s.omega)) / rpm,
            "coarse_rad_s": s.coarse,
            "coarse_rpm": None if s.coarse is None else float(np.linalg.norm(s.coarse)) / rpm,
            "coarse_spread_rpm": s.coarse_spread_rpm, "rms_deg": s.rms_deg,
            "alpha_rad_s2": s.alpha, "t0": s.t0,
            "used": [_pose_ref(p) for p in s.used],
            "dropped": [dict(_pose_ref(p), miss_deg=m) for p, m in s.dropped]}


def result_json(res):
    """The analyse_shot dict as plain JSON-able data."""
    out = _plain(dict((k, v) for k, v in res.items() if k not in ("track", "spin")))
    tr = res["track"]
    out["track"] = None if tr is None else {"model": tr.model, "t0": tr.t0,
                                            "params": tr.params.tolist(),
                                            "t_switch": tr.t_switch,
                                            "free": tr.free}
    out["spin"] = _plain(_spin_json(res["spin"]))
    return out


def write_sheet(res, mmap, path):
    """The unwrapped caps of the oriented images, one column per period in
    time order, cam1 above cam2 (orientation_check._sheet's tiles). False
    when no image was oriented (nothing written)."""
    recs = {}
    for im in res["images"]:
        if im["status"] != "oriented":
            continue
        cam = "cam%d" % im["cam"]
        r = recs.setdefault(im["k"], {"t": im["t"] - res["t_imp"], "detail": {},
                                      "cam1": None, "cam2": None})
        r["detail"][cam] = (im["_unwrapped"], im["_blobs"])
        r[cam] = im["_orientation"]
    if not recs:
        return False
    orientation_check._sheet([recs[k] for k in sorted(recs)], mmap, path)
    return True


def _rpm_line(label, c, spread=None):
    extra = "" if spread is None else " +- %.0f" % spread
    return ("  %-6s %6.0f rpm%s  back %+6.0f  side %+6.0f  tilt %+5.1f deg  rifle %+5.0f"
            % (label, c["total_rpm"], extra, c["backspin_rpm"], c["sidespin_rpm"],
               c["axis_tilt_deg"], c["rifle_rpm"]))


def print_shot(n, res):
    t0 = res["t_imp"]
    rest = res["rest_xyz"] * 1000
    t_rec = res.get("t_impact_recording_s")
    print("\nshot %d%s, ball at rest X %+.0f Y %+.0f Z %.0f mm: %d candidates%s" % (
        n, "" if t_rec is None else " at %.3f s" % t_rec, rest[0], rest[1], rest[2],
        res["n_obs"],
        ", %d noise frames skipped" % res["noise_frames"] if res["noise_frames"] else ""))
    if res.get("rest_note"):
        print("  rest ball %s" % res["rest_note"])
    if res["track"] is None:
        print("  %s" % res["status"])
        return
    tr, info = res["track"], res["info"]
    print("  trajectory: %s, %s, %d images (%d in the fit), across-ray rms %s mm%s%s" % (
        tr.model + (" free of the floor plane" if tr.free else ""),
        " + ".join(sorted(info["cameras"])), len(res["images"]),
        res["n_track_rays"],
        "-" if res["across_rms_mm"] is None else "%.2f" % res["across_rms_mm"],
        "" if res.get("fine_fit") else " (association fit: too few cone rays)",
        "" if info["landed_at"] is None else ", landed at %+.1f ms" % (
            (info["landed_at"] - t0) * 1000)))
    if tr.t_switch is not None:
        print("  sliding until %+.1f ms, rolling after" % ((tr.t_switch - t0) * 1000))
    print("     t ms  cam   k     X mm     Y mm     Z mm   across mm")
    for im in res["images"]:
        p = tr.position(im["t"]) * 1000
        print("  %+7.2f  %d  %3d  %+7.1f  %+7.1f  %7.1f   %s" % (
            (im["t"] - t0) * 1000, im["cam"], im["k"], p[0], p[1], p[2],
            "-" if im["across_mm"] is None else "%.2f" % im["across_mm"]))
    la = res["launch"]
    print("  launch at %+.1f ms: %.2f m/s (%.1f km/h), launch angle %+.1f deg, "
          "direction %+.1f deg (provisional zero: camera 1 X on the floor, + right)" % (
              (la["t_s"] - t0) * 1000, la["speed_mps"], la["speed_mps"] * 3.6,
              la["launch_deg"], la["direction_deg"]))
    tr_ = res["track"]
    if tr_.model == "rolling":
        print("    (rolling: launch read from the %s fit, direction from the %s)" % (
            "plane" if getattr(tr_, "free", False) else "track's",
            {"chord": "line from the rest ball %.0f mm on" % (1000 * ball_track.LAUNCH_CHORD_M),
             "path": "line of the whole tracked path"}.get(la.get("direction_from"), "fitted velocity")))
    print("     t ms  cam   k  LOO mm  image                               spin")
    for im in res["images"]:
        print("  %+7.2f  %d  %3d  %6s  %-34s  %s" % (
            (im["t"] - t0) * 1000, im["cam"], im["k"],
            "-" if im["loo_mm"] is None else "%.2f" % im["loo_mm"],
            im["status"] if im["orientation"] is None
            else "oriented (%s)" % im["orientation"], im["spin"] or ""))
    n_or = sum(1 for im in res["images"] if im["status"] == "oriented")
    n_flag = sum(1 for im in res["images"] if im["status"] == "centre flagged")
    print("  %d of %d images oriented, %d not oriented for their centre (LOO > %.1f mm)" % (
        n_or, len(res["images"]), n_flag, orientation_check.CENTRE_FLAG_MM))
    if res["status"].startswith("rejected"):
        print("  REJECTED: %s - not oriented, no spin" % res["status"][len("rejected: "):])
        return
    spin = res["spin"]
    if spin is None:
        print("  %s" % res["status"])
        return
    if spin.assumption:
        print("  assumption: %s" % spin.assumption)
    if spin.refusal:
        print("  NO SPIN: %s" % spin.refusal)
        return
    print("  spin (%s model, %d poses, rms %.2f deg, %d dropped), against the launch direction:"
          % (spin.model, len(spin.used), spin.rms_deg, len(spin.dropped)))
    print(_rpm_line("fine", res["components"]))
    print(_rpm_line("coarse", res["coarse_components"], spin.coarse_spread_rpm))


def _heading_line(name, h, rms):
    print("    %-6s %.3f m/s  angle %+.2f deg  direction %+.2f deg  across rms %.2f mm"
          % (name, h["speed_mps"], h["launch_deg"], h["direction_deg"], rms))


def _difference(r, s):
    return "speed %+.2f %%, angle %+.2f deg, direction %+.2f deg" % (
        100.0 * (r["speed_mps"] / s["speed_mps"] - 1.0), r["launch_deg"] - s["launch_deg"],
        r["direction_deg"] - s["direction_deg"])


def _point_table(points, t_imp, label):
    print("     t ms   k   %s point from: ray track mm  own fit mm" % label)
    for p in points:
        print("  %+7.2f  %3d  %28.1f  %10.1f" % ((p["t"] - t_imp) * 1000, p["k"],
                                                p["from_rays_mm"], p["from_stereo_fit_mm"]))


def print_compare(cmp, t_imp):
    c = cmp["cone"]
    if "rays" not in cmp:
        print("  compare: %s" % cmp["refusal"])
        return
    print("  compare at the window midpoint %+.1f ms (across rms: each about its own track, "
          "references across camera 1's line of sight):" % ((cmp["t_mid"] - t_imp) * 1000))
    _heading_line("rays", cmp["rays"], cmp["rays_across_rms_mm"])
    print("  cone centres triangulated pairwise: %d pairs" % c["n_pairs"])
    if c["refusal"]:
        print("    %s" % c["refusal"])
    else:
        _heading_line("cone", c["heading"], c["across_rms_mm"])
        print("    difference, judged against the cone centres: %s"
              % _difference(cmp["rays"], c["heading"]))
    print("  stereo for the record (strobe_event.flight, Hough circles): %d positions, "
          "%d dropped by fit_motion, %d inliers at the ray fit's periods"
          % (cmp["n_stereo"], cmp["n_outliers"], cmp["n_used"]))
    if cmp["refusal"]:
        print("    %s" % cmp["refusal"])
    else:
        _heading_line("stereo", cmp["stereo"], cmp["stereo_across_rms_mm"])
        print("    difference against the Hough stereo: %s"
              % _difference(cmp["rays"], cmp["stereo"]))
    if not c["refusal"]:
        _point_table(c["points"], t_imp, "cone")
    if not cmp["refusal"]:
        _point_table(cmp["points"], t_imp, "stereo")


# ---- recording I/O -----------------------------------------------------------

def shot_window(got, info, t_imp, flight_s=strobe_event.FLIGHT_S):
    """frames, grid and time base of one impact's flight window (flight_s
    after the impact; the live service uses a shorter one, live_analysis).
    Grid times are shifted so cam1's first window frame sits at its arrival
    time (base + frame_time_s); t_imp - base is the impact in grid time."""
    refs = dict((n, strobe_event.PositiveReference(
        [(t, b) for t, b in got[n]
         if t_imp - strobe_event.REF_FROM_S <= t < t_imp - strobe_event.REF_TO_S]))
        for n in (1, 2))
    win = dict((n, [(t, b) for t, b in got[n]
                    if t_imp - FLIGHT_FROM_S <= t < t_imp + flight_s])
               for n in (1, 2))
    if not win[1]:
        return None
    per = period_s(info)
    grid = shot_times.period_grid([t for t, _ in win[1]], [t for t, _ in win[2]], per)
    frames = dict(("cam%d" % n, [refs[n].positive(b) for _, b in win[n]]) for n in (1, 2))
    base = win[1][0][0] - shot_times.flash_times_s(info)[0]
    return {"frames": frames, "grid": grid, "base": base, "arrivals1": [t for t, _ in win[1]]}


def stereo_points(rig, got, t_imp, window, info):
    """strobe_event.flight's positions as [(grid time, k, xyz)]: each at its
    cam1 frame's grid time (flight stamps the arrival mid time)."""
    track, _ = strobe_event.flight(rig, got, t_imp)
    k_of = dict((i1, k) for k, i1, _ in window["grid"] if i1 is not None)
    arr = window["arrivals1"]
    mids = []
    for i, t1 in enumerate(arr):
        t2, _ = strobe_event.nearest(got[2], t1)
        if abs(t2 - t1) <= strobe_event.PAIR_MAX_DT_S:
            mids.append((0.5 * (t1 + t2), i))
    out = []
    per = period_s(info)
    for tm, ball in track:
        if not mids:
            break
        _, i = min(mids, key=lambda m: abs(m[0] - tm))
        if i in k_of:
            out.append((shot_times.frame_time_s(k_of[i], 1, info, per), k_of[i],
                        np.asarray(ball.xyz_m, float)))
    return out


def analyse_recorded_shot(args, rec, rig, mmap, floor, info, got, n, t_imp, ball0):
    """One impact of main: window, analysis, printing, results file, sheet."""
    window = shot_window(got, info, t_imp)
    if window is None:
        print("\nshot %d at %.3f s: no cam1 frames in the flight window" % (n, t_imp))
        return
    t_grid = t_imp - window["base"]
    # the Hough pair's rest ball is +-5 mm in depth; the shot starts from the
    # cone fits on the frames before the impact (rest_ball, 2026-11-27c)
    rest_xyz, rest_note = rest_ball.rest_position(rig, got, t_imp, ball0.xyz_m)
    res = analyse_shot(rig, mmap, window["frames"], window["grid"], info,
                       rest_xyz, t_grid, floor, max_rpm=args.max_rpm,
                       rest_refined=rest_note.startswith("refined"),
                       putt_spin=getattr(args, "putt_spin", False))
    res["t_impact_recording_s"] = t_imp
    res["grid_base_s"] = window["base"]
    res["rest_hough_xyz"] = np.asarray(ball0.xyz_m, float)
    res["rest_note"] = rest_note
    print_shot(n, res)
    if (args.compare_stereo and res["track"] is not None
            and not res["status"].startswith("rejected")):
        res["compare"] = compare_stereo(
            res, stereo_points(rig, got, t_imp, window, info), floor,
            cone_stereo_points(rig, res))
        print_compare(res["compare"], t_grid)
    with open(os.path.join(rec, "spin_shot%d.json" % n), "w") as fh:
        json.dump(result_json(res), fh, indent=1)
    if args.sheet:
        path = os.path.join(rec, "spin_shot%d_sheet.jpg" % n)
        print("  sheet: %s" % (path if write_sheet(res, mmap, path)
                               else "nothing oriented, not written"))


def main(argv=None):
    ap = argparse.ArgumentParser(
        prog="python -m sp1_vision.strobe_spin",
        description="Trajectory and spin of the shots in a triggered recording.")
    ap.add_argument("recdir")
    ap.add_argument("--max-rpm", type=float, default=None,
                    help="simultaneous recordings only: assume the rate stays below N "
                         "rpm (<= %d) so 10 ms pairs may seed" % spin_fit.MAX_RPM_LIMIT)
    ap.add_argument("--shot", type=int, default=None, help="analyse only shot K (1-based)")
    ap.add_argument("--sheet", action="store_true", help="write spin_shotK_sheet.jpg")
    ap.add_argument("--putt-spin", action="store_true",
                    help="also fit the spin of rolling balls (acceptance checks; a putt's "
                         "spin is not used, so by default it is skipped)")
    ap.add_argument("--compare-stereo", action="store_true",
                    help="acceptance 1: also fit strobe_event.flight's stereo positions")
    args = ap.parse_args(argv)
    if args.max_rpm is not None and not 0 < args.max_rpm <= spin_fit.MAX_RPM_LIMIT:
        ap.error("--max-rpm must be in (0, %d]" % spin_fit.MAX_RPM_LIMIT)
    rec = args.recdir
    rig = stereo_geometry.load_rig()
    stereo_geometry.validate_rig(rig)
    mmap = mark_map.load_map()
    floor = ball_track.Floor.default()
    info = shot_times.load_trigger_info(rec)
    f1, f2 = shot_times.flash_times_s(info)
    print("flash centres cam1 %.0f us, cam2 %.0f us after the edge%s" % (
        f1 * 1e6, f2 * 1e6, "" if info else " (no trigger.json: simultaneous defaults)"))
    if args.max_rpm is not None and f2 > f1:
        print("--max-rpm ignored: offset recording, the 1 ms pairs pin the rate")
    got = strobe_shot.load_raw(rec)
    rest = strobe_event.find_rest_balls(rig, got)
    impacts = strobe_event.find_impacts(got, rest)
    print("rest ball at %d sampled moments, %d impact(s): %s" % (
        len(rest), len(impacts), " ".join("%.3f s" % t for t, _ in impacts)))
    for n, (t_imp, ball0) in enumerate(impacts, 1):
        if args.shot is not None and n != args.shot:
            continue
        try:
            analyse_recorded_shot(args, rec, rig, mmap, floor, info, got, n, t_imp, ball0)
        except Exception as e:      # R19: one shot's failure does not end the run
            print("\nshot %d failed: %s: %s" % (n, type(e).__name__, e))
    return 0


if __name__ == "__main__":
    sys.exit(main())
