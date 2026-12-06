#!/usr/bin/env python3
"""M1c: marks on short flashes at 8 ms free-running, static marked ball.

Per pulse width, a few runs; the flash frame of each camera (patch rise at
the ball, as m1b) and the ambient median before the fire. orient_pair runs
on (a) the raw flash frames and (b) flash minus ambient (the positive image).
The ball does not move, so every pose should be the same rotation: the
spread against the 100 us pose is the repeatability. Timing of find_ball and
of orient_image per pair is printed (the first data on live spin cost).

    cd ~/JetsonLM && python3 /tmp/m1c_orient.py OUTDIR
"""
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import strobe_capture as sc  # noqa: E402
from sp1_vision import stereo_geometry, mark_map, ball_orientation  # noqa: E402
from sp1_vision import orientation_check as oc  # noqa: E402
from sp1_vision.calibration_capture import set_manual_exposure  # noqa: E402

sys.path.insert(0, "/tmp")
from m1_pulse_free import SerialFire, set_pulse  # noqa: E402
from m1b_patch import BALL, patch_mean  # noqa: E402

PULSES_US = (100, 50, 30, 20)
REPEATS = 3


def grab(caps, teensy, fire):
    t_fire, got = sc.one_run(caps, fire)
    out = {}
    for n, frames in sorted(got.items()):
        imgs = [(ta, sc.decode(buf)) for _, ta, buf in frames]
        imgs = [(ta, im) for ta, im in imgs if im is not None]
        pre = [im for ta, im in imgs if ta < t_fire - 0.05]
        post = [im for ta, im in imgs if ta >= t_fire]
        vals = [patch_mean(im, BALL[n]) for im in post]
        k = int(np.argmax(vals))
        amb = np.median(np.stack(pre[-5:]), axis=0).astype(np.uint8)
        out[n] = (post[k], amb, vals[k] - patch_mean(amb, BALL[n]))
    return out


def describe(o):
    if isinstance(o, ball_orientation.Orientation):
        return "%d marks rms %.2f" % (len(o.matched), o.rms_deg)
    return "REFUSED (%s)" % getattr(o, "reason", o)


def main():
    outdir = sys.argv[1]
    os.makedirs(outdir, exist_ok=True)
    rig = stereo_geometry.load_rig()
    mmap = mark_map.load_map()
    sc.release_dashboard()
    teensy = sc.Teensy(sc.TEENSY)
    fire = SerialFire(teensy)
    caps = sc.open_cameras()
    shots = []
    try:
        sc.set_trigger_mode(caps, False)
        sc.set_gamma(caps, sc.MEASURE_GAMMA)
        for _, dev in caps.values():
            set_manual_exposure(dev, 80)
        time.sleep(sc.SETTLE_S)
        for p in PULSES_US:
            p_real = set_pulse(teensy, p)
            for rep in range(REPEATS):
                shots.append((p_real, rep, grab(caps, teensy, fire)))
                time.sleep(0.2)
    finally:
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, _ in caps.values():
            cap.release()
        teensy.close()

    ref = {}
    rows = []
    for p, rep, g in shots:
        for kind in ("raw", "diff"):
            if kind == "raw":
                i1, i2 = g[1][0], g[2][0]
            else:
                i1, i2 = cv2.subtract(g[1][0], g[1][1]), cv2.subtract(g[2][0], g[2][1])
            if rep == 0:
                cv2.imwrite(os.path.join(outdir, "p%03d_%s_cam1.png" % (p, kind)), i1)
                cv2.imwrite(os.path.join(outdir, "p%03d_%s_cam2.png" % (p, kind)), i2)
            t0 = time.perf_counter()
            ball, reason = oc.find_ball(rig, oc._gray(i1), oc._gray(i2))
            t1 = time.perf_counter()
            if ball is None:
                rows.append({"pulse_us": p, "kind": kind, "ball": None, "reason": reason})
                print("pulse %3d %-4s  no ball (%s)  find %.0f ms" % (p, kind, reason, (t1 - t0) * 1e3), flush=True)
                continue
            out = {"ball": ball, "reason": None, "agree_deg": None, "detail": {},
                   "cross_check": {"cam1": None, "cam2": None}, "ink_audit": {"cam1": 0, "cam2": 0}}
            out = oc._orient_ball(rig, oc._gray(i1), oc._gray(i2), mmap, ball, out)
            t2 = time.perf_counter()
            o1 = out["cam1"]
            dev = None
            if isinstance(o1, ball_orientation.Orientation):
                if (kind not in ref) and p == PULSES_US[0]:
                    ref[kind] = o1.R
                if kind in ref:
                    dev = ball_orientation.rotation_angle_deg(o1.R, ref[kind])
            rows.append({"pulse_us": p, "kind": kind, "rise": [g[1][2], g[2][2]],
                         "cam1": describe(o1), "cam2": describe(out["cam2"]),
                         "agree_deg": out["agree_deg"], "vs_100us_deg": dev,
                         "find_ms": (t1 - t0) * 1e3, "orient_ms": (t2 - t1) * 1e3})
            print("pulse %3d %-4s  rise %+5.1f/%+5.1f  cam1 %-22s cam2 %-22s agree %s  vs100 %s  find %4.0f ms  orient %4.0f ms"
                  % (p, kind, g[1][2], g[2][2], describe(o1), describe(out["cam2"]),
                     "%.2f" % out["agree_deg"] if out["agree_deg"] is not None else "-",
                     "%.2f" % dev if dev is not None else "-", (t1 - t0) * 1e3, (t2 - t1) * 1e3),
                  flush=True)
    with open(os.path.join(outdir, "orient_summary.json"), "w") as fh:
        json.dump(rows, fh, indent=1, default=str)
    print("written to", outdir)


if __name__ == "__main__":
    main()
