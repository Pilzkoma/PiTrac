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

from sp1_vision import ball_track, cone_native, fast_track, rest_ball, strobe_event, strobe_spin

PREP_FRAMES = 10                    # frames per camera for the live rest refinement: 40 cost
                                    # 2.7 s on the Jetson, 10 cost 0.7 s and moved it < 1 mm (2026-12-01)
PREP_REFRESH_S = 0.5                # while ready, the prep is renewed this often (or when back: ~0.8 s)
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
    t_p with the rest ball's disc cleared out, and rest_ball.rest_position
    over its window ending at t_p with PREP_FRAMES frames. The two references
    are built in threads beside the rest (cv2's decode and numpy's min / max
    release the GIL): 1.7-2.0 s -> 0.8 s on the Jetson (2026-12-04, acc10:
    references 1.6-3.4 s old at the hit failed three putts on scene changes).

    Every prep refines its own rest, refreshes too: the putt's direction is
    a chord from the rest, and the rest's depth wanders 0.3-1.1 mm between
    refinements (10 frames). A fresh prep's frames overlap the reference's
    (rest_position over the 0.9 s before the hit), so the two err together;
    the first prep's rest kept through the refreshes put putts 0.5-1.2 deg
    off (acc11). The rest's cone fits hold the GIL - no gain in threads."""
    from concurrent.futures import ThreadPoolExecutor
    t0 = time.monotonic()
    span = strobe_event.REF_FROM_S - strobe_event.REF_TO_S
    with ThreadPoolExecutor(2) as threads:
        jobs = [threads.submit(fast_track.CropReference,
                               [(t, b) for t, b in got[n] if t_p - span <= t < t_p]) for n in (1, 2)]
        xyz, note = rest_ball.rest_position(rig, got, t_p + rest_ball.WINDOW_S[1], seed_xyz,
                                            max_frames=PREP_FRAMES)
        refs = [j.result() for j in jobs]
    radius = rest_ball._expected_radius(rig, np.asarray(xyz, float))
    for cam, ref in ((1, refs[0]), (2, refs[1])):
        # a ball still on its rest image is a crescent against a reference
        # that holds it (fast_track.CropReference.clear_ball)
        ref.clear_ball(rest_ball._project(rig, cam, np.asarray(xyz, float))[0], radius[cam])
    return Prep(t_p, refs[0], refs[1], xyz, note, note.startswith("refined"),
                time.monotonic() - t0)


CONE_MARGIN_R = 2.0                 # cone crops: this x r ...
CONE_MARGIN_PX = 30                 # ... plus this round the circle


def cone_payload(rig, cam, gray, circle):
    """What a worker needs for one cone fit: a crop round the circle and the
    camera matrix with its principal point moved by the crop's offset (the
    same fit as on the whole frame to <0.1 px, 2026-12-02 - a megabyte of
    frame per circle would not cross to a worker cheaply)."""
    u, v, r = (float(x) for x in circle)
    half = int(np.ceil(CONE_MARGIN_R * r + CONE_MARGIN_PX))
    x0, y0 = max(0, int(u) - half), max(0, int(v) - half)
    crop = np.ascontiguousarray(gray[y0:int(v) + half + 1, x0:int(u) + half + 1])
    K = np.array(rig.k1 if cam == 1 else rig.k2, float).copy()
    K[0, 2] -= x0
    K[1, 2] -= y0
    dist = np.array(rig.d1 if cam == 1 else rig.d2, float)
    return crop, u - x0, v - y0, r, K, dist, x0, y0


def cone_px(payload):
    """The cone fit on a payload: (u, v, r) in full-frame pixels, or None (a
    top-level function: it runs in worker processes). cone_native: the
    compiled sphere_fit.refine_ball_cone (3.4 instead of 18.8 ms on the
    Jetson, 2026-12-05), sphere_fit's own where the library is not built."""
    crop, u, v, r, K, dist, x0, y0 = payload
    cone = cone_native.refine_ball_cone(crop, u, v, r, K, dist)
    return None if cone is None else (cone[0] + x0, cone[1] + y0, cone[2])


def ray_from_cone(rig, cam, cone, circle, t, k):
    return ball_track.obs_from_pixel(rig, cam, cone[:2], cone[2], t, k=k,
                                     ref=(cam, k, tuple(float(x) for x in circle)))


def cone_ray(rig, cam, gray, circle, t, k):
    """The circle's cone-centre ray (cone_px) as an Obs
    at its image instant, ref = (cam, k, circle); None when the cone fit
    refuses."""
    cone = cone_px(cone_payload(rig, cam, gray, circle))
    return None if cone is None else ray_from_cone(rig, cam, cone, circle, t, k)


CONE_DELAY_PERIODS = 2      # a circle's cone ray reaches the tracker this many periods later
CONE_TIMEOUT_S = 2.0        # a cone job not back by then is refused (a fit takes ~5-20 ms)


class ConeWorkers(object):
    """Cone fits off the tracking loop: submit each accepted circle with the
    period it was accepted in, collect the rays of the circles submitted up
    to a period (due) or all of them (wait_all), in submission order.
    executor: a concurrent.futures executor (live: worker processes), None =
    at once in the caller. Yields (cam, k, t, circle, Obs or None).

    Why by period: rays taken whenever a worker finished reached the
    tracker's prediction at varying periods, and the same putt tracked 12
    images one run and 5 the next (2026-12-02); waiting for exactly the
    circles CONE_DELAY_PERIODS back makes the tracker's input fixed."""

    def __init__(self, executor=None):
        self.executor = executor
        self.pending = []           # (period, cam, k, t, circle, future or result)
        self.rig = None

    def submit(self, rig, cam, gray, circle, t, k, period=None):
        self.rig = rig
        payload = cone_payload(rig, cam, gray, circle)
        job = cone_px(payload) if self.executor is None else self.executor.submit(cone_px, payload)
        self.pending.append((k if period is None else period, cam, k, t, circle, job))

    def due(self, period):
        """The rays of every circle submitted at or before period, waiting
        for them; later ones stay, finished or not."""
        out, keep = [], []
        for item in self.pending:
            if item[0] > period:
                keep.append(item)
                continue
            _p, cam, k, t, circle, job = item
            if hasattr(job, "result"):
                try:
                    cone = job.result(timeout=CONE_TIMEOUT_S)
                except Exception:   # noqa: BLE001 - a dead or hung worker: the circle is refused
                    cone = None     # (final review I2; a broken pool is the service's to handle)
            else:
                cone = job
            o = None if cone is None else ray_from_cone(self.rig, cam, cone, circle, t, k)
            out.append((cam, k, t, circle, o))
        self.pending = keep
        return out

    def wait_all(self):
        return self.due(float("inf"))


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
    launch = ball_track.launch(strobe_spin.launch_track(fine, passing), rest, chord=rest_refined,
                               t_end=strobe_spin.path_end(passing))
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
