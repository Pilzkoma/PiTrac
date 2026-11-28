# HISTORICAL (2026-11-28): this record turns the cameras' auto exposure on
# and/or calls strobe_capture.settle_on_auto, which no longer exists. Do not
# rerun it as it is; if you do, power-cycle the cameras afterwards
# (CLAUDE.md "Capture: never auto exposure").
"""Which V4L2 write undoes the weak flash after a bright auto pass? (2026-11-27)

A lamp during strobe_shot's 3 s on auto leaves the flash at +8..+18 instead
of +110, and the state survives into the next run. This script recreates
the state once (lamp during the auto pass), then tries one write after
another and measures the flash on the ball after each, 1 s of triggered
frames (0.5 ms exposure, 100 us flash 900 us after the edge, gamma 72).
Last step: an auto pass in the dark, the known reset.

    cd ~/part4_accept && PYTHONPATH=. python3 run8/settle_reset_test.py
"""
import subprocess
import threading
import time

import numpy as np

from sp1_vision import strobe_capture as sc
from sp1_vision import strobe_shot as ss
from sp1_vision.calibration_capture import set_manual_exposure

EXPOSURE = 5


def ctl(caps, setting):
    for _, dev in caps.values():
        subprocess.run(["v4l2-ctl", "--device={}".format(dev), "--set-ctrl={}".format(setting)],
                       check=False, capture_output=True, timeout=5)


def read_ctl(caps, name):
    out = []
    for n, (_, dev) in sorted(caps.items()):
        r = subprocess.run(["v4l2-ctl", "--device={}".format(dev), "--get-ctrl={}".format(name)],
                           capture_output=True, timeout=5, universal_newlines=True)
        out.append("cam%d %s" % (n, r.stdout.strip()))
    return ", ".join(out)


def measure(caps, teensy):
    """Median image per camera over 1 s of triggered, flashed frames."""
    got = {n: [] for n in caps}
    stop = threading.Event()
    sc.set_trigger_mode(caps, True)
    teensy.cmd("TRIG_RUN,10000,900,100,1500")
    threads = [threading.Thread(target=ss.stream, args=(c, stop, got[n]), daemon=True)
               for n, (c, _) in caps.items()]
    for th in threads:
        th.start()
    time.sleep(1.2)
    stop.set()
    for th in threads:
        th.join(timeout=2)
    teensy.cmd("STOP", expect=None)
    sc.set_trigger_mode(caps, False)
    med = {}
    for n, frames in got.items():
        imgs = [sc.decode(b).astype(np.float32) for _, b in frames[10:]]
        imgs = [i if i.ndim == 2 else i.mean(axis=2) for i in imgs]
        med[n] = (np.median(np.stack(imgs), axis=0), len(frames))
    return med


def level(img, xy):
    x, y = xy
    yy, xx = np.mgrid[:img.shape[0], :img.shape[1]]
    rr = np.hypot(yy - y, xx - x)
    return float(np.median(img[rr < 15]) - np.median(img[(rr > 60) & (rr < 90)]))


def ball_at(img):
    import cv2
    b = cv2.GaussianBlur(img, (0, 0), 8)
    y, x = np.unravel_index(np.argmax(b[300:]), b[300:].shape)
    return int(x), int(y) + 300


def main():
    sc.release_dashboard()
    teensy = sc.Teensy(sc.TEENSY)
    caps = sc.open_cameras()
    steps = []
    try:
        teensy.cmd("TRIG_ARM")
        sc.set_gamma(caps, sc.MEASURE_GAMMA)
        input("\nLAMPE AN und in beide Objektive halten, dann Enter ... ")
        print("auto exposure 3 s ...", flush=True)
        sc.settle_on_auto(caps)
        input("LAMPE WEG (aus), dann Enter ... ")
        print("ab jetzt bitte nichts mehr anfassen, ca. 1 Minute\n", flush=True)
        for _, dev in caps.values():
            set_manual_exposure(dev, EXPOSURE)
        time.sleep(sc.SETTLE_S)

        def step(name, *settings):
            for s in settings:
                ctl(caps, s)
            time.sleep(sc.SETTLE_S)
            med = measure(caps, teensy)
            steps.append((name, med))
            print("  measured: %s" % name, flush=True)

        step("A  after the lamp-lit auto pass, nothing written")
        step("B  gain=1 then gain=0 written", "gain=1", "gain=0")
        step("C  gain=50 (does gain act at all?)", "gain=50")
        step("D  gain=0 again", "gain=0")
        step("E  backlight_compensation=0", "backlight_compensation=0")
        step("F  backlight_compensation=1 (default) again", "backlight_compensation=1")
        step("G  exposure_auto=3 then =1 at once (no streaming on auto)",
             "exposure_auto=3", "exposure_auto=1", "exposure_absolute=%d" % EXPOSURE)
        print("auto exposure 3 s in the dark (the known reset) ...", flush=True)
        sc.settle_on_auto(caps)
        for _, dev in caps.values():
            set_manual_exposure(dev, EXPOSURE)
        time.sleep(sc.SETTLE_S)
        step("H  after an auto pass in the dark")
        print("\ncontrols at the end: " + read_ctl(caps, "gain") + " | " +
              read_ctl(caps, "backlight_compensation"))
    finally:
        try:
            teensy.cmd("STOP", expect=None)
            teensy.cmd("TRIG_DISARM")
        except Exception:  # noqa: BLE001
            pass
        sc.set_trigger_mode(caps, False)
        ctl(caps, "gain=0")
        ctl(caps, "backlight_compensation=1")
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, dev in caps.values():
            cap.release()
            set_manual_exposure(dev, None)
        teensy.close()

    # the ball's place from the brightest step (H should be normal)
    ref = max(steps, key=lambda s: s[1][1][0].max())[1]
    pos = {n: ball_at(ref[n][0]) for n in ref}
    print("\nball at cam1 %s, cam2 %s; flash on the ball minus surround (frames):" % (pos[1], pos[2]))
    for name, med in steps:
        print("  %-62s cam1 %+6.1f (%3d)   cam2 %+6.1f (%3d)" % (
            name, level(med[1][0], pos[1]), med[1][1], level(med[2][0], pos[2]), med[2][1]))


if __name__ == "__main__":
    main()
