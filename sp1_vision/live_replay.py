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
within 1 %, launch angle and direction within 0.5 deg, spin within 3 %.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sp1_vision import ball_track, live_analysis, live_detect, mark_map, rest_ball  # noqa: E402
from sp1_vision import shot_message, shot_times, stereo_geometry, strobe_event  # noqa: E402
from sp1_vision import strobe_shot, strobe_spin  # noqa: E402

FRAME_LATENCY_S = 0.02
SPEED_TOL = 0.01
ANGLE_TOL_DEG = 0.5
SPIN_TOL = 0.03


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
    if abs(a["speed_mps"] / b["speed_mps"] - 1.0) > SPEED_TOL:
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
    args = ap.parse_args(argv)
    replay(args.recdir, args.mode, args.compare, args.shot,
           out=lambda line: print(line, flush=True), window=args.window)
    return 0


if __name__ == "__main__":
    sys.exit(main())
