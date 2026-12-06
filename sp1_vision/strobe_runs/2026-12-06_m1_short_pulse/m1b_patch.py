#!/usr/bin/env python3
"""M1b: as m1_pulse_free, but the flash is measured on a fixed patch at the
ball (positions from M1's 50/100 us runs), not by whole-frame percentiles
(which miss a ball covering ~0.5 % of the frame). Per run and camera:
rise = max over frames after the fire of the patch mean minus the median of
the frames before it; noise = std of the patch mean before it. Saves a
160 px crop of the flash frame and of the ambient median per pulse.

    cd ~/JetsonLM && python3 /tmp/m1b_patch.py OUTDIR
"""
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import strobe_capture as sc  # noqa: E402
from sp1_vision.calibration_capture import set_manual_exposure  # noqa: E402

sys.path.insert(0, "/tmp")
from m1_pulse_free import SerialFire, set_pulse  # noqa: E402

BALL = {1: (503, 606), 2: (686, 617)}
HALF = 12            # 25 x 25 px patch, well inside a ~40 px radius ball
CROP = 80
EXPOSURES = (80, 40)
PULSES_US = (10, 20, 30, 50, 100)
REPEATS = 4


def patch_mean(img, xy):
    x, y = xy
    return float(img[y - HALF:y + HALF + 1, x - HALF:x + HALF + 1].mean())


def main():
    outdir = sys.argv[1]
    os.makedirs(outdir, exist_ok=True)
    sc.release_dashboard()
    teensy = sc.Teensy(sc.TEENSY)
    fire = SerialFire(teensy)
    caps = sc.open_cameras()
    out = []
    try:
        sc.set_trigger_mode(caps, False)
        sc.set_gamma(caps, sc.MEASURE_GAMMA)
        for e in EXPOSURES:
            for _, dev in caps.values():
                set_manual_exposure(dev, e)
            time.sleep(sc.SETTLE_S)
            for p in PULSES_US:
                p_real = set_pulse(teensy, p)
                for rep in range(REPEATS):
                    t_fire, got = sc.one_run(caps, fire)
                    line = "exp %4.1f ms  pulse %3d us " % (e / 10.0, p_real)
                    rec = {"exposure_ms": e / 10.0, "pulse_us": p_real, "cams": {}}
                    for n, frames in sorted(got.items()):
                        imgs = [(ta, sc.decode(buf)) for _, ta, buf in frames]
                        imgs = [(ta, im) for ta, im in imgs if im is not None]
                        pre = [im for ta, im in imgs if ta < t_fire - 0.05]
                        post = [im for ta, im in imgs if ta >= t_fire]
                        if len(pre) < 4 or not post:
                            line += "| cam%d too few frames " % n
                            continue
                        base = [patch_mean(im, BALL[n]) for im in pre]
                        b0 = float(np.median(base))
                        vals = [patch_mean(im, BALL[n]) for im in post]
                        k = int(np.argmax(vals))
                        rise = vals[k] - b0
                        noise = float(np.std(base))
                        rec["cams"][str(n)] = {"ambient": b0, "rise": rise, "noise_std": noise}
                        line += "| cam%d ball %3.0f %+5.1f (noise %.2f) " % (n, b0, rise, noise)
                        if rep == 0:
                            x, y = BALL[n]
                            med = np.median(np.stack(pre[-5:]), axis=0).astype(np.uint8)
                            tag = "e%02d_p%03d_cam%d" % (e, p_real, n)
                            cv2.imwrite(os.path.join(outdir, tag + "_flash.png"),
                                        post[k][y - CROP:y + CROP, x - CROP:x + CROP])
                            cv2.imwrite(os.path.join(outdir, tag + "_ambient.png"),
                                        med[y - CROP:y + CROP, x - CROP:x + CROP])
                    out.append(rec)
                    print(line, flush=True)
                    time.sleep(0.2)
    finally:
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, _ in caps.values():
            cap.release()
        teensy.close()
    with open(os.path.join(outdir, "patch_summary.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    print("written to", outdir)


if __name__ == "__main__":
    main()
