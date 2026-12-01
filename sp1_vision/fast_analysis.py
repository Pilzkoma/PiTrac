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

from sp1_vision import ball_track, sphere_fit, strobe_spin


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
