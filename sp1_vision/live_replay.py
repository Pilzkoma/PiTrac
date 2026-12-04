#!/usr/bin/env python3
"""A stored recording walked as the live service walks the cameras (live
shots design 2026-11-30, acceptance 1 and the timing).

    python3 -m sp1_vision.live_replay RECDIR [--mode putt|short|full] [--compare] [--shot K]

Armed: a rest sample (strobe_event.rest_sample) every REST_STEP_S into
live_detect.RestWatch; ball ready: an ImpactWatch from the stable rest ball
on every cam1 frame; at the impact the rest ball refined by cone fits
(rest_ball.rest_position - live this runs while the ball waits, so it is
reported as pre-impact work), live_analysis.analyse_window on the mode's
window, shot_message for what would be sent; then armed again after the
window. The mode comes from trigger.json's shot_mode unless --mode.

Latency = the mode's window + FRAME_LATENCY_S (the last frame's arrival) +
the compute after the window (window + analyse). --compare also runs
strobe_spin's analysis of the same impact on its full 0.6 s window and judges
acceptance 1: same verdict (sendable or not, spin measured or not), speed
within 1 % (under 1 m/s within 0.02 m/s), launch angle and direction within 0.5 deg, spin within 3 %.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sp1_vision import ball_pair, ball_track, live_analysis, live_detect, mark_map, rest_ball  # noqa: E402
from sp1_vision import shot_message, shot_times, stereo_geometry, strobe_event  # noqa: E402
from sp1_vision import strobe_shot, strobe_spin  # noqa: E402

FRAME_LATENCY_S = 0.02
SPEED_TOL = 0.01
SLOW_SPEED_MPS = 1.0      # reference speeds under this are judged by SLOW_SPEED_ABS_MPS
SLOW_SPEED_ABS_MPS = 0.02  # (owner 2026-12-02: 1 % of a 0.43 m/s putt is too tight)
ANGLE_TOL_DEG = 0.5
SPIN_TOL = 0.03
MATCH_TOL_S = 0.02        # a fast candidate and a reference impact are one event
REARM_S = live_detect.REARM_S   # the spot empty this long after an unseeded candidate: rest search anew


def mode_of(info, mode):
    if mode:
        return mode
    sm = (info or {}).get("shot_mode") or {}
    return sm.get("mode") or "full"


def _first_at_or_after(frames, t):
    for i, (ft, _) in enumerate(frames):
        if ft >= t:
            return i
    return len(frames)


def speed_ok(a, b):
    """Speed a against the reference b: within SPEED_TOL, or within
    SLOW_SPEED_ABS_MPS when b is under SLOW_SPEED_MPS."""
    if b < SLOW_SPEED_MPS:
        return abs(a - b) <= SLOW_SPEED_ABS_MPS
    return abs(a / b - 1.0) <= SPEED_TOL


def judge(live, ref):
    """(verdict, why) of acceptance 1 for one shot."""
    ok_l, _ = shot_message.sendable(live)
    ok_r, _ = shot_message.sendable(ref)
    if ok_l != ok_r:
        return "FAIL", "sendable live %s, offline %s" % (ok_l, ok_r)
    if not ok_l:
        return "PASS", "not sent by either"
    a, b = live["launch"], ref["launch"]
    why = []
    if not speed_ok(a["speed_mps"], b["speed_mps"]):
        why.append("speed %.3f vs %.3f" % (a["speed_mps"], b["speed_mps"]))
    for k in ("launch_deg", "direction_deg"):
        if abs(a[k] - b[k]) > ANGLE_TOL_DEG:
            why.append("%s %.2f vs %.2f" % (k, a[k], b[k]))
    cl, cr = live.get("components"), ref.get("components")
    if (cl is None) != (cr is None):
        why.append("spin measured live %s, offline %s" % (cl is not None, cr is not None))
    elif cl is not None and abs(cl["total_rpm"] / cr["total_rpm"] - 1.0) > SPIN_TOL:
        why.append("spin %.0f vs %.0f rpm" % (cl["total_rpm"], cr["total_rpm"]))
    return ("FAIL", "; ".join(why)) if why else ("PASS", "")


def offline(rig, mmap, floor, info, got, t_imp, rest_xyz, rest_refined):
    w = strobe_spin.shot_window(got, info, t_imp)
    return strobe_spin.analyse_shot(rig, mmap, w["frames"], w["grid"], info, rest_xyz,
                                    t_imp - w["base"], floor, rest_refined=rest_refined)


def _line(n, s):
    b = s.get("ball") or {}
    t = s["timing"]
    txt = ("shot %d @%.3f s  %-8s %-60.60s" % (n, s["t_imp"], s["mode"], s["status"]))
    if s["sendable"]:
        txt += "  %.2f mph VLA %+.1f HLA %+.1f spin %.0f (%s)" % (
            b["Speed"], b["VLA"], b["HLA"], b["TotalSpin"], s["spin_source"])
    txt += "  | latency %.2f s (compute %.2f: window %.2f analyse %.2f; rest %.2f before)" % (
        s["latency_s"], t["window"] + t["analyse"], t["window"], t["analyse"], t["rest"])
    if "verdict" in s:
        txt += "  | %s %s" % (s["verdict"], s["why"])
    return txt


def judge_fast(live, ref):
    """judge without the spin clause: the fast path sends an estimated spin
    (fast live analysis design 2026-12-01)."""
    ok_l, _ = shot_message.sendable(live)
    ok_r, _ = shot_message.sendable(ref)
    if ok_l != ok_r:
        return "FAIL", "sendable fast %s, reference %s" % (ok_l, ok_r)
    if not ok_l:
        return "PASS", "not sent by either"
    a, b = live["launch"], ref["launch"]
    why = []
    if not speed_ok(a["speed_mps"], b["speed_mps"]):
        why.append("speed %.3f vs %.3f" % (a["speed_mps"], b["speed_mps"]))
    for k in ("launch_deg", "direction_deg"):
        if abs(a[k] - b[k]) > ANGLE_TOL_DEG:
            why.append("%s %.2f vs %.2f" % (k, a[k], b[k]))
    return ("FAIL", "; ".join(why)) if why else ("PASS", "")


def match_impacts(ref_times, fast_times, tol=MATCH_TOL_S):
    """{ref index: fast index}: each reference impact with the nearest fast
    candidate within tol, nearest pairs first, each used once."""
    cands = sorted((abs(r - f), i, j) for i, r in enumerate(ref_times)
                   for j, f in enumerate(fast_times) if abs(r - f) <= tol)
    used_r, used_f, out = set(), set(), {}
    for _, i, j in cands:
        if i not in used_r and j not in used_f:
            used_r.add(i)
            used_f.add(j)
            out[i] = j
    return out


def advance(clock, arrival, work_s, latency_s=FRAME_LATENCY_S):
    """The simulated live clock after work_s on a frame that arrived at
    arrival (+ latency_s until it is readable)."""
    return max(clock, arrival + latency_s) + work_s


def reference_impacts(rig, got, resume_s):
    """[(t_imp, ball)]: replay's armed loop (RestWatch every REST_STEP_S,
    ImpactWatch with its hold) without the analysis; the rest search resumes
    resume_s after each impact, as replay does with its mode's window."""
    return _armed_loop(rig, got, lambda t_imp, ball: t_imp + resume_s)


def _armed_loop(rig, got, on_impact):
    """replay's armed loop; on_impact(t_imp, ball) -> the time the rest
    search resumes. Returns [(t_imp, ball)]."""
    out = []
    rw = live_detect.RestWatch()
    t = strobe_shot.REFERENCE_SKIP_S
    t_end = got[1][-1][0]
    while t < t_end:
        t1, b1 = strobe_event.nearest(got[1], t)
        t2, b2 = strobe_event.nearest(got[2], t1)
        ball = None
        if abs(t2 - t1) <= strobe_event.PAIR_MAX_DT_S:
            objs, amb = strobe_event.rest_sample(rig, b1, b2)
            ball = rw.add(t1, objs, amb)
        else:
            rw.add(t1, [], False)
        t += strobe_event.REST_STEP_S
        if ball is None:
            continue
        i0 = _first_at_or_after(got[1], t1)
        try:
            watch = live_detect.ImpactWatch(ball, got[1][min(i0, len(got[1]) - 1)][1])
        except ValueError:
            continue
        t_imp = None
        for ft, fb in got[1][i0:]:
            t_imp = watch.feed(ft, fb)
            if t_imp is not None:
                break
        if t_imp is None:
            break
        out.append((t_imp, ball))
        rw.reset()
        t = max(t, on_impact(t_imp, ball))
    return out


# ---- the fast path ------------------------------------------------------------

def fast_shot(rig, floor, info, got, prep, t_cand, mode, cone_executor=None):
    """The live fast path on one candidate (recording time t_cand): periods
    from shot_times.period_grid over the frames from t_cand -
    strobe_spin.FLIGHT_FROM_S, each decoded and cropped (tracker.boxes; the
    two cameras in two threads, as live_shots does),
    searched (fast_track.crop_candidates) and fed to the tracker, accepted
    circles turned into cone rays at once; then fast_analysis.finish.
    The simulated clock releases each period at its newest frame's arrival
    + FRAME_LATENCY_S. Returns (res, timing) with timing {"latency_s"
    (finish - t_cand), "lag_s" (worst clock - readable), "end_s" (last
    period's arrival - t_cand), stage sums}."""
    from sp1_vision import fast_analysis, fast_track, strobe_capture as sc
    per = strobe_spin.period_s(info)
    t_to = t_cand + fast_track.max_cap_s(mode) + 0.05
    win = dict((n, [(t, b) for t, b in got[n] if t_cand - strobe_spin.FLIGHT_FROM_S <= t < t_to])
               for n in (1, 2))
    timing = {"decode": 0.0, "crop": 0.0, "track": 0.0, "cone": 0.0, "finish": 0.0}
    if not win[1]:
        res = {"status": "no track: no cam1 frames after the candidate", "track": None,
               "launch": None, "components": None}
        return res, dict(timing, latency_s=0.0, lag_s=0.0, end_s=0.0)
    grid = shot_times.period_grid([t for t, _ in win[1]], [t for t, _ in win[2]], per)
    base = win[1][0][0] - shot_times.flash_times_s(info)[0]
    tr = fast_track.Tracker(rig, prep.rest_xyz, info, mode, t_cand - base)
    low, high = ball_pair.radius_bounds_px(rig)
    clock, lag, last_arrival = t_cand, 0.0, t_cand
    grays, rays, refused = {}, [], 0
    cones = fast_analysis.ConeWorkers(cone_executor)
    from concurrent.futures import ThreadPoolExecutor
    threads = ThreadPoolExecutor(2)     # the two cameras' frames of a period
    for k, i1, i2 in grid:
        if tr.state == "done":
            break
        idx = {1: i1, 2: i2}
        arrival = max(win[n][i][0] for n, i in idx.items() if i is not None)
        w0 = time.perf_counter()
        boxes = tr.boxes(k)

        def work(cam):
            # one camera's frame, in its own thread as the live service does
            if idx[cam] is None:
                return cam, None, None, 0.0, 0.0
            a = time.perf_counter()
            img = sc.decode(win[cam][idx[cam]][1])
            b = time.perf_counter()
            c = fast_track.crop_candidates(prep.ref(cam), img, boxes[cam], low, high)
            return cam, img, c, b - a, time.perf_counter() - b
        cands = {}
        for cam, img, c, t_dec, t_crop in threads.map(work, (1, 2)):
            cands[cam] = c
            if img is not None:
                grays[(cam, k)] = img
            timing["decode"] += t_dec
            timing["crop"] += t_crop
        a = time.perf_counter()
        accepted = tr.update(k, cands)
        timing["track"] += time.perf_counter() - a
        a = time.perf_counter()
        for cam, kk, t, c in accepted:
            g = grays.get((cam, kk))
            if g is None:
                refused += 1
            else:
                cones.submit(rig, cam, g, c, t, kk, period=k)
        for cam, kk, t, c, o in cones.due(k - fast_analysis.CONE_DELAY_PERIODS):
            if o is None:
                refused += 1
            else:
                rays.append(o)
                tr.set_ray(kk, cam, o.origin, o.direction)
        timing["cone"] += time.perf_counter() - a
        if tr.state != "seeking":
            # while seeking every frame is kept: a confirmed seed backfills
            # the periods before it
            for key in [key for key in grays if key[1] < k - 2]:
                del grays[key]
        readable = arrival + FRAME_LATENCY_S
        clock = advance(clock, arrival, time.perf_counter() - w0)
        lag = max(lag, clock - readable)
        last_arrival = arrival
    threads.shutdown(wait=False)
    tr.stop("frames ended")
    a = time.perf_counter()
    for cam, kk, t, c, o in cones.wait_all():
        if o is None:
            refused += 1
        else:
            rays.append(o)
    timing["cone_wait"] = time.perf_counter() - a
    clock += timing["cone_wait"]
    a = time.perf_counter()
    res = fast_analysis.finish(rays, refused, prep.rest_xyz, prep.rest_refined, t_cand - base,
                               floor, tr.verdict)
    timing["finish"] = time.perf_counter() - a
    clock += timing["finish"]
    res["tracker"].update(ended_by=tr.ended_by, circles=[(c[0], c[1], c[2], list(c[3]))
                                                         for c in tr.circles],
                          seeded=bool(tr.points))
    res["grid_base_s"] = base
    res["mode"] = mode
    res["rest_note"] = prep.rest_note
    timing.update(latency_s=clock - t_cand, lag_s=lag, end_s=last_arrival - t_cand,
                  prep_age_s=t_cand - prep.t_p, prep_cost_s=prep.cost_s)
    return res, timing


CONE_WORKERS = 3          # the live service's cone-fit worker processes


def rest_search_anew(s):
    """After a candidate s ({"seeded", "ended_by"}): True when the rest ball
    is searched anew (live: refused -> armed, or rest_lost on a scene
    change), False when the same spot is watched on."""
    from sp1_vision import fast_track
    return bool(s["seeded"]) or fast_track.scene_changed(s.get("ended_by"))


def cone_executor():
    """The worker processes the live service fits cones in (fork, POSIX);
    None elsewhere (the fits then run in the caller)."""
    if os.name != "posix":
        return None
    import multiprocessing
    from concurrent.futures import ProcessPoolExecutor
    return ProcessPoolExecutor(CONE_WORKERS, mp_context=multiprocessing.get_context("fork"))


class PrepTimeline(object):
    """The preps the live service has at each instant (live_shots._prep_step
    and _on_prep): the first requested at the stable rest, each next one when
    the previous is back and PREP_REFRESH_S after its request; a prep counts
    from its request + its cost, an unrefined one is never used, and an
    unrefined first one means never ready (live drops the ball and searches
    the rest anew). make(t_p, rest) -> Prep, rest None for the first prep and
    the first prep's (rest_xyz, rest_note) for the refreshes, as live asks
    them. Asked forward in time; only the newest two preps are kept.

    Why (final review I5, 2026-12-03): the replay had every prep at once and
    renewed it every second; live gets each one 1.5-2.2 s later, so its
    references are that much older at the hit and "ready" comes that late."""

    def __init__(self, t_stable, make):
        from sp1_vision import fast_analysis
        self.make, self.next_req = make, float(t_stable)
        self.refresh_s = fast_analysis.PREP_REFRESH_S
        self.chain = []         # (t_req, t_ready, refined)
        self.cache = {}         # t_req -> Prep, refined only, the newest two
        self.first_prep = None

    def _request_until(self, t):
        while self.next_req <= t + 1e-9:
            first = self.first_prep
            rest = None if first is None or not first.rest_refined else (first.rest_xyz, first.rest_note)
            prep = self.make(self.next_req, rest)
            ok = bool(prep.rest_refined)
            if not self.chain:
                self.first_prep = prep
            self.chain.append((self.next_req, self.next_req + prep.cost_s, ok))
            if ok:
                self.cache[self.next_req] = prep
                for k in sorted(self.cache)[:-2]:
                    del self.cache[k]
            self.next_req += max(self.refresh_s, prep.cost_s)

    def at(self, t):
        """The newest refined prep back by t, or None."""
        self._request_until(t)
        best = None
        for t_req, t_ready, ok in self.chain:
            if ok and t_ready <= t + 1e-9:
                best = t_req
        return None if best is None else self.cache.get(best)

    def _first(self):
        if not self.chain:
            self._request_until(self.next_req)
        return self.chain[0]

    def ready_at(self):
        """When the first prep is back ("ready"), None if it is unrefined."""
        _t_req, t_ready, ok = self._first()
        return t_ready if ok else None

    def first_back_s(self):
        """When the first prep is back, refined or not."""
        return self._first()[1]

    def first(self):
        """The first prep: what a hit before ready is tracked with once
        ready - no later request is made."""
        self._first()
        return self.first_prep


def fast_replay(rec_dir, mode=None, compare=False, out=print):
    """The live fast path over a recording (design "Replay"): ready as the
    live service gets it (RestWatch, then the preps as PrepTimeline has them:
    each its measured cost after its request, unrefined ones not used; a hit
    before ready is taken once ready if it is still in the live ring, its
    latency counting the wait), candidates on the first ImpactWatch.gone frame
    after a present one; an unseeded "no shot" keeps watching (and searches
    the rest anew when the spot stays empty REARM_S), anything else -
    seeded, or a scene change (rest_search_anew) - resumes the rest search
    after the tracking. With compare: the
    reference impacts of replay's loop, each analysed by strobe_spin on its
    full window with its own refined rest, matched within MATCH_TOL_S and
    judged by judge_fast; a sendable fast candidate without a reference
    impact fails (a phantom)."""
    from sp1_vision import fast_analysis
    rig = stereo_geometry.load_rig()
    floor = ball_track.Floor.default()
    info = shot_times.load_trigger_info(rec_dir)
    mode = mode_of(info, mode)
    got = strobe_shot.load_raw(rec_dir)
    out("%s: %d / %d frames, mode %s, fast path" % (rec_dir, len(got[1]), len(got[2]), mode))
    shots = []
    rw = live_detect.RestWatch()
    t = strobe_shot.REFERENCE_SKIP_S
    t_end = got[1][-1][0]
    executor = cone_executor()
    from sp1_vision import live_capture
    while t < t_end:
        t1, b1 = strobe_event.nearest(got[1], t)
        t2, b2 = strobe_event.nearest(got[2], t1)
        ball = None
        if abs(t2 - t1) <= strobe_event.PAIR_MAX_DT_S:
            objs, amb = strobe_event.rest_sample(rig, b1, b2)
            ball = rw.add(t1, objs, amb)
        else:
            rw.add(t1, [], False)
        t += strobe_event.REST_STEP_S
        if ball is None:
            continue
        i0 = _first_at_or_after(got[1], t1)
        try:
            watch = live_detect.ImpactWatch(ball, got[1][min(i0, len(got[1]) - 1)][1])
        except ValueError:
            continue
        t_stable, present, resume, absent_since = t1, True, None, None
        timeline = PrepTimeline(t_stable, lambda t_p, rest, b=ball: fast_analysis.prepare(
            rig, got, t_p, b.xyz_m, rest=rest))
        t_ready = timeline.ready_at()
        if t_ready is None:
            # live: an unrefined first prep drops the ball; the rest samples
            # go on and the next stable one starts again
            t = max(t, timeline.first_back_s())
            continue
        i = i0
        while i < len(got[1]):
            ft, fb = got[1][i]
            gone = watch.gone(fb)
            if not gone:
                present, absent_since = True, None
                i += 1
                continue
            if not present:
                if absent_since is not None and ft - absent_since >= REARM_S:
                    resume = ft                     # live: rest_lost -> armed, a new rest search
                    break
                i += 1
                continue
            present = False
            wait = max(0.0, t_ready - ft)
            if wait > live_capture.RING_S:
                # live got ready too late: the hit has left the ring
                absent_since = ft
                i += 1
                continue
            prep = timeline.at(ft) if wait == 0.0 else timeline.first()
            res, timing = fast_shot(rig, floor, info, got, prep, ft, mode, executor)
            timing["ready_wait_s"] = wait
            timing["latency_s"] += wait
            ok, why = shot_message.sendable(res)
            s = {"n": len(shots) + 1, "t_cand": ft, "mode": mode, "status": res["status"],
                 "sendable": ok, "seeded": res["tracker"].get("seeded", False),
                 "ended_by": res["tracker"].get("ended_by"),
                 "timing": timing, "result": res}
            if ok:
                s["ball"], s["spin_source"] = shot_message.ball_data(res)
            shots.append(s)
            if rest_search_anew(s):
                resume = ft + timing["end_s"]
                break
            # unseeded: keep watching from the frame after the tracker stopped
            absent_since = ft + max(timing["end_s"], 0.0)
            i = _first_at_or_after(got[1], absent_since) + 1
        if resume is None:
            break                                   # the ball lay to the end
        rw.reset()
        t = max(t, resume)
    if compare:
        _compare_fast(rig, floor, info, got, shots, out, mode)
    for s in shots:
        out(_fast_line(s))
    _fast_summary(shots, compare, out)
    return shots


def _compare_fast(rig, floor, info, got, shots, out, mode):
    mmap = mark_map.load_map()
    refs = reference_impacts(rig, got, live_analysis.flight_s(mode))
    m = match_impacts([r[0] for r in refs], [s["t_cand"] for s in shots])
    matched = set(m.values())
    for i, (t_imp, ball) in enumerate(refs):
        rest_xyz, note = rest_ball.rest_position(rig, got, t_imp, ball.xyz_m)
        ref = offline(rig, mmap, floor, info, got, t_imp, rest_xyz, note.startswith("refined"))
        ok_r = shot_message.sendable(ref)[0]
        if i in m:
            s = shots[m[i]]
            s["verdict"], s["why"] = judge_fast(s["result"], ref)
            s["reference"] = {"t_imp": t_imp, "status": ref["status"]}
            if ok_r:
                s["reference"]["launch"] = ref["launch"]
        else:
            shots.append({"n": None, "t_cand": t_imp, "mode": None, "unmatched_reference": True,
                          "status": "no fast candidate", "sendable": False, "seeded": False,
                          "timing": {}, "verdict": "FAIL" if ok_r else "PASS",
                          "why": "reference %s, no fast candidate within %.0f ms" % (
                              "sendable" if ok_r else "not sendable", 1000 * MATCH_TOL_S),
                          "reference": {"t_imp": t_imp, "status": ref["status"]}})
    for j, s in enumerate(shots):
        if s.get("unmatched_reference") or j in matched:
            continue
        s["verdict"] = "FAIL" if s["sendable"] else "PASS"
        s["why"] = "sendable without a reference impact (phantom)" if s["sendable"] else \
            "no reference impact, not sendable"
    shots.sort(key=lambda s: s["t_cand"])


def _fast_line(s):
    txt = "cand @%.3f s  %-60.60s" % (s["t_cand"], s["status"])
    if s["sendable"]:
        b = s["ball"]
        txt += "  %.2f mph VLA %+.1f HLA %+.1f" % (b["Speed"], b["VLA"], b["HLA"])
    ref = s.get("reference") or {}
    if ref.get("launch") is not None and s["sendable"]:
        la = ref["launch"]
        txt += " | ref %.2f mph VLA %+.1f HLA %+.1f" % (
            la["speed_mps"] * shot_message.MPS_TO_MPH, la["launch_deg"], la["direction_deg"])
    tm = s["timing"]
    if tm:
        txt += "  | latency %.2f s lag %.2f end %.2f (decode %.2f crop %.2f track %.2f cone %.2f " \
               "+%.2f finish %.2f; prep %.2f s, age %.2f)" % (
                   tm["latency_s"], tm["lag_s"], tm["end_s"], tm["decode"], tm["crop"],
                   tm["track"], tm["cone"], tm.get("cone_wait", 0.0), tm["finish"],
                   tm["prep_cost_s"], tm["prep_age_s"])
    if "verdict" in s:
        txt += "  | %s %s" % (s["verdict"], s["why"])
    return txt


def _fast_summary(shots, compare, out):
    sent = [s for s in shots if s["sendable"]]
    chips = [s["timing"]["latency_s"] for s in sent
             if s["result"].get("track") is not None and s["result"]["track"].model == "flight"]
    early = [s["timing"]["latency_s"] for s in shots
             if s["timing"] and not s["seeded"]]
    alls = [s["timing"]["latency_s"] for s in sent]
    preps = [s["timing"]["prep_cost_s"] for s in shots if s["timing"]]

    def mx(v):
        return "%.2f" % max(v) if v else "-"

    def md(v):
        return "%.2f" % sorted(v)[len(v) // 2] if v else "-"
    line = "acceptance fast: "
    if compare:
        fails = [s for s in shots if s.get("verdict") == "FAIL"]
        line += "%d of %d PASS; " % (len(shots) - len(fails), len(shots))
    line += ("chip latency max %s median %s s; all sendable max %s s; early rejections max %s s; "
             "prep max %s s" % (mx(chips), md(chips), mx(alls), mx(early), mx(preps)))
    out(line)


def replay(rec_dir, mode=None, compare=False, shot=None, out=print, window=None):
    """window: try another live window for this mode (tuning LIVE_FLIGHT_S)."""
    rig = stereo_geometry.load_rig()
    mmap = mark_map.load_map()
    floor = ball_track.Floor.default()
    info = shot_times.load_trigger_info(rec_dir)
    mode = mode_of(info, mode)
    if window is not None:
        live_analysis.LIVE_FLIGHT_S[mode] = window
    got = strobe_shot.load_raw(rec_dir)
    f_s = live_analysis.flight_s(mode)
    out("%s: %d / %d frames, mode %s, window %.2f s" % (rec_dir, len(got[1]), len(got[2]), mode, f_s))
    shots = []
    rw = live_detect.RestWatch()
    t = strobe_shot.REFERENCE_SKIP_S
    t_end = got[1][-1][0]
    while t < t_end:
        t1, b1 = strobe_event.nearest(got[1], t)
        t2, b2 = strobe_event.nearest(got[2], t1)
        ball = None
        if abs(t2 - t1) <= strobe_event.PAIR_MAX_DT_S:
            objs, amb = strobe_event.rest_sample(rig, b1, b2)
            ball = rw.add(t1, objs, amb)
        else:
            rw.add(t1, [], False)
        t += strobe_event.REST_STEP_S
        if ball is None:
            continue
        i0 = _first_at_or_after(got[1], t1)
        try:
            watch = live_detect.ImpactWatch(ball, got[1][min(i0, len(got[1]) - 1)][1])
        except ValueError:
            continue
        t_imp = None
        for ft, fb in got[1][i0:]:
            t_imp = watch.feed(ft, fb)
            if t_imp is not None:
                break
        if t_imp is None:
            break                                   # the ball lay to the end
        n = len(shots) + 1
        tr = time.monotonic()
        rest_xyz, note = rest_ball.rest_position(rig, got, t_imp, ball.xyz_m)
        t_rest = time.monotonic() - tr
        if shot is None or shot == n:
            res = live_analysis.analyse_window(rig, mmap, floor, info, got, t_imp, rest_xyz,
                                               note.startswith("refined"), mode)
            ok, why = shot_message.sendable(res)
            s = {"n": n, "t_imp": t_imp, "mode": mode, "status": res["status"], "sendable": ok,
                 "timing": dict(res["timing"], rest=t_rest), "result": res}
            s["latency_s"] = f_s + FRAME_LATENCY_S + res["timing"]["window"] + res["timing"]["analyse"]
            if ok:
                s["ball"], s["spin_source"] = shot_message.ball_data(res)
            if compare:
                ref = offline(rig, mmap, floor, info, got, t_imp, rest_xyz,
                              note.startswith("refined"))
                s["verdict"], s["why"] = judge(res, ref)
                s["offline_status"] = ref["status"]
            out(_line(n, s))
            shots.append(s)
        else:
            shots.append({"n": n, "t_imp": t_imp, "skipped": True})
        rw.reset()
        t = max(t, t_imp + f_s)
    if shot is not None:
        shots = [s for s in shots if not s.get("skipped")]
    if compare and shots:
        fails = [s for s in shots if s.get("verdict") == "FAIL"]
        lat = [s["latency_s"] for s in shots]
        out("acceptance 1: %d of %d PASS; latency max %.2f s, median %.2f s"
            % (len(shots) - len(fails), len(shots), max(lat), sorted(lat)[len(lat) // 2]))
    return shots


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python3 -m sp1_vision.live_replay", description=__doc__.split("\n")[0])
    ap.add_argument("recdir")
    ap.add_argument("--mode", choices=("putt", "short", "full"), default=None)
    ap.add_argument("--compare", action="store_true")
    ap.add_argument("--shot", type=int, default=None)
    ap.add_argument("--window", type=float, default=None, help="the live window for this mode (s), to tune it")
    ap.add_argument("--fast", action="store_true", help="the fast path (stereo crop tracking)")
    args = ap.parse_args(argv)
    say = lambda line: print(line, flush=True)  # noqa: E731
    if args.fast:
        fast_replay(args.recdir, args.mode, args.compare, out=say)
        return 0
    replay(args.recdir, args.mode, args.compare, args.shot, out=say, window=args.window)
    return 0


if __name__ == "__main__":
    sys.exit(main())
