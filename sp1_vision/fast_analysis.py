"""Fast live analysis: from tracked circles to the shot (design
docs/superpowers/specs/2026-12-01-fast-live-analysis-design.md).

cone_ray turns each accepted circle into a cone-centre ray as soon as the
tracker accepts it (live: during the flight). finish fits them directly
(ball_track.fit_tracked - the tracker already chose the ball, no consensus),
then runs the reference's own trajectory, launch and shot gate unchanged.
Flights are sent with the estimated spin (components None); rolling with 0.
"""

import time

import numpy as np

from sp1_vision import ball_track, fast_track, rest_ball, sphere_fit, strobe_event, strobe_spin

PREP_FRAMES = 10                    # frames per camera for the live rest refinement: 40 cost
                                    # 2.7 s on the Jetson, 10 cost 0.7 s and moved it < 1 mm (2026-12-01)
PREP_BUDGET_S = 1.0                 # the first prep must be done this soon after the rest is stable
PREP_REFRESH_S = 1.0                # while ready, the prep is renewed this often
SCATTER_REJECT_MM = 3.0             # direct fit's median across residual: clutter above this
SLOW_REJECT_SHARE = 0.7             # direct fit's launch speed under this share of MIN_SPEED_MPS


class Prep(object):
    """The pre-impact work for one instant t_p: the crop references of both
    cameras and the refined rest ball (picklable: built in a worker)."""

    def __init__(self, t_p, ref1, ref2, rest_xyz, rest_note, rest_refined, cost_s):
        self.t_p, self.ref1, self.ref2 = float(t_p), ref1, ref2
        self.rest_xyz = np.asarray(rest_xyz, float).reshape(3)
        self.rest_note, self.rest_refined, self.cost_s = rest_note, bool(rest_refined), float(cost_s)

    def ref(self, cam):
        return self.ref1 if cam == 1 else self.ref2


def prepare(rig, got, t_p, seed_xyz):
    """Prep from frames before t_p only: per camera a CropReference of the
    reference window's length (strobe_event REF_FROM_S - REF_TO_S) ending at
    t_p, and rest_ball.rest_position over its window ending at t_p with
    PREP_FRAMES frames."""
    t0 = time.monotonic()
    span = strobe_event.REF_FROM_S - strobe_event.REF_TO_S
    refs = [fast_track.CropReference([(t, b) for t, b in got[n] if t_p - span <= t < t_p])
            for n in (1, 2)]
    xyz, note = rest_ball.rest_position(rig, got, t_p + rest_ball.WINDOW_S[1], seed_xyz,
                                        max_frames=PREP_FRAMES)
    return Prep(t_p, refs[0], refs[1], xyz, note, note.startswith("refined"),
                time.monotonic() - t0)


def cone_ray(rig, cam, gray, circle, t, k):
    """The circle's cone-centre ray (sphere_fit.refine_ball_cone) as an Obs
    at its image instant, ref = (cam, k, circle); None when the cone fit
    refuses."""
    K, dist = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
    cone = sphere_fit.refine_ball_cone(gray, circle[0], circle[1], circle[2], K, dist)
    if cone is None:
        return None
    return ball_track.obs_from_pixel(rig, cam, cone[:2], cone[2], t, k=k,
                                     ref=(cam, k, tuple(float(x) for x in circle)))


def _images(rays):
    return [{"t": o.t, "cam": o.cam, "k": o.k, "circle_px": list(o.ref[2]),
             "loo_mm": None, "across_mm": None, "status": None, "_ray": o}
            for o in sorted(rays, key=lambda o: (o.t, o.cam))]


def finish(rays, n_refused, rest_xyz, rest_refined, t_imp, floor, tracker_verdict):
    """The shot from the tracked rays: {"status", "track", "launch",
    "components": None, "n_track_rays", "across_rms_mm", "images",
    "tracker", "timing"}. Times are grid times; t_imp the candidate."""
    t0 = time.monotonic()
    rest = np.asarray(rest_xyz, float).reshape(3)
    out = {"status": None, "track": None, "launch": None, "components": None,
           "n_track_rays": 0, "across_rms_mm": None, "images": [], "t_imp": float(t_imp),
           "rest_xyz": rest, "tracker": {"verdict": tracker_verdict[0], "n_rays": len(rays),
                                         "n_cone_refused": int(n_refused)},
           "timing": {}}
    if tracker_verdict[0] != "track":
        out["status"] = "rejected: %s" % tracker_verdict[1]
        return out
    try:
        track, kept, info = ball_track.fit_tracked(rays, rest, t_imp, floor)
    except ValueError as e:
        out["status"] = "no track: %s" % e
        out["timing"]["fit"] = time.monotonic() - t0
        return out
    t1 = time.monotonic()
    # clutter followed to the cap costs the peel seconds of leave-one-out
    # fits (2026-11-29 chips: 3.3 s at 22.9 s, 2.3 s at 3.7 s); two cheap
    # refusals first, each far from anything the reference sends: the
    # direct fit's median across residual (real chips <= 0.93 mm - one gross
    # outlier pulls a plain fit that far - clutter 3.5 and 20.6 mm), and its
    # launch speed well under the gate's MIN_SPEED_MPS
    median_mm = 1000 * float(np.median(ball_track.across_residuals_m(track, kept)))
    why = None
    if median_mm > SCATTER_REJECT_MM:
        why = "tracked images scatter (median across %.2f mm > %.1f)" % (median_mm, SCATTER_REJECT_MM)
    else:
        rough = ball_track.launch(track, rest, chord=False)["speed_mps"]
        if rough < SLOW_REJECT_SHARE * strobe_event.MIN_SPEED_MPS:
            why = "launch speed %.2f m/s on the direct fit (need > %.2f)" % (
                rough, strobe_event.MIN_SPEED_MPS)
    if why:
        out.update(track=track, images=_images(kept), model=info["model"])
        out["status"] = "rejected: %s" % why
        out["timing"] = {"fit": time.monotonic() - t0}
        return out
    images = _images(kept)
    fine, passing, rms, n_flagged = strobe_spin.trajectory(images, [im["_ray"] for im in images],
                                                           track, track.floor)
    t2 = time.monotonic()
    launch = ball_track.launch(strobe_spin.launch_track(fine, passing), rest, chord=rest_refined)
    t3 = time.monotonic()
    out.update(track=fine, launch=launch, n_track_rays=len(passing), across_rms_mm=rms,
               images=images, model=info["model"], landed_at=info["landed_at"])
    out["timing"] = {"fit": t1 - t0, "trajectory": t2 - t1, "launch": t3 - t2}
    why = strobe_spin.shot_rejection(len(passing), launch, t_imp, rms, n_flagged,
                                     len(rays) + int(n_refused))
    if why:
        out["status"] = "rejected: %s" % why
    elif fine.model == "rolling":
        out["status"] = "rolling: no spin for a rolling ball"
    else:
        out["status"] = "no spin: estimated (fast path)"
    return out


def result_json(res):
    """The finish() dict as plain JSON-able data (recordings)."""
    out = strobe_spin._plain(dict((k, v) for k, v in res.items() if k != "track"))
    tr = res.get("track")
    out["track"] = None if tr is None else {"model": tr.model, "t0": tr.t0,
                                            "params": tr.params.tolist(),
                                            "t_switch": tr.t_switch, "free": tr.free}
    return out
