# HISTORICAL (2026-11-28): this record turns the cameras' auto exposure on
# and/or calls strobe_capture.settle_on_auto, which no longer exists. Do not
# rerun it as it is; if you do, power-cycle the cameras afterwards
# (CLAUDE.md "Capture: never auto exposure").
"""Is the weak flash a shorter real exposure? (2026-11-27)

settle_reset_test.py: switching exposure_auto 3 -> 1 with no frames streamed
on auto leaves the flash at +10 instead of +135 (step G), an auto pass with
streaming restores it. Here: the flash (50 us) is swept through the exposure
window, normal state vs that weak state, plus whether re-writing
exposure_absolute with a different value first brings it back.

    cd ~/part4_accept && PYTHONPATH=. python3 run8/exposure_window_test.py
"""
import subprocess
import threading
import time

import numpy as np

from sp1_vision import strobe_capture as sc
from sp1_vision import strobe_shot as ss
from sp1_vision.calibration_capture import set_manual_exposure

EXPOSURE = 5
DELAYS = (500, 650, 750, 800, 850, 900, 1000, 1100, 1200, 1300, 1500, 2000)
BALL = {1: (458, 600), 2: (638, 611)}


def ctl(caps, setting):
    for _, dev in caps.values():
        subprocess.run(["v4l2-ctl", "--device={}".format(dev), "--set-ctrl={}".format(setting)],
                       check=False, capture_output=True, timeout=5)


def get(caps, name):
    out = []
    for n, (_, dev) in sorted(caps.items()):
        r = subprocess.run(["v4l2-ctl", "--device={}".format(dev), "--get-ctrl={}".format(name)],
                           capture_output=True, timeout=5, universal_newlines=True)
        out.append("cam%d %s" % (n, r.stdout.strip()))
    return ", ".join(out)


def measure(caps, teensy, delay_us, pulse_us=50, seconds=0.6):
    got = {n: [] for n in caps}
    stop = threading.Event()
    sc.set_trigger_mode(caps, True)
    teensy.cmd("TRIG_RUN,10000,%d,%d,%d" % (delay_us, pulse_us, int(seconds * 1000) + 300))
    threads = [threading.Thread(target=ss.stream, args=(c, stop, got[n]), daemon=True)
               for n, (c, _) in caps.items()]
    for th in threads:
        th.start()
    time.sleep(seconds)
    stop.set()
    for th in threads:
        th.join(timeout=2)
    teensy.cmd("STOP", expect=None)
    sc.set_trigger_mode(caps, False)
    res = {}
    for n, frames in got.items():
        imgs = [sc.decode(b).astype(np.float32) for _, b in frames[8:]]
        img = np.median(np.stack(imgs), axis=0)
        x, y = BALL[n]
        yy, xx = np.mgrid[:img.shape[0], :img.shape[1]]
        rr = np.hypot(yy - y, xx - x)
        res[n] = (float(np.median(img[rr < 15])), float(np.median(img[(rr > 60) & (rr < 90)])))
    return res


def sweep(caps, teensy, label, log):
    log("%s   (%s)" % (label, get(caps, "exposure_absolute")))
    for d in DELAYS:
        r = measure(caps, teensy, d)
        log("   flash at %4d us: cam1 ball %5.1f surround %5.1f   cam2 ball %5.1f surround %5.1f"
            % (d, r[1][0], r[1][1], r[2][0], r[2][1]))


def gains(caps, teensy, label, log):
    log("%s" % label)
    for g in (0, 10, 25, 50, 100, 0):
        ctl(caps, "gain=%d" % g)
        time.sleep(sc.SETTLE_S)
        r = measure(caps, teensy, 900, pulse_us=100)
        log("   gain %3d: cam1 ball %5.1f surround %5.1f (%+6.1f)   cam2 ball %5.1f surround %5.1f (%+6.1f)"
            % (g, r[1][0], r[1][1], r[1][0] - r[1][1], r[2][0], r[2][1], r[2][0] - r[2][1]))


def main():
    lines = []

    def log(s):
        print(s, flush=True)
        lines.append(s)

    sc.release_dashboard()
    teensy = sc.Teensy(sc.TEENSY)
    caps = sc.open_cameras()
    try:
        teensy.cmd("TRIG_ARM")
        sc.set_gamma(caps, sc.MEASURE_GAMMA)
        sc.settle_on_auto(caps)
        for _, dev in caps.values():
            set_manual_exposure(dev, EXPOSURE)
        time.sleep(sc.SETTLE_S)
        variants = [("plain auto pass", []),
                    ("brightness=+64 during the pass", ["brightness=64"]),
                    ("brightness=-64 during the pass", ["brightness=-64"]),
                    ("backlight_compensation=2 during the pass", ["backlight_compensation=2"]),
                    ("backlight_compensation=0 during the pass", ["backlight_compensation=0"]),
                    ("brightness=+64 and backlight 2", ["brightness=64", "backlight_compensation=2"]),
                    ("plain auto pass again", [])]
        for name, sets in variants:
            ctl(caps, "exposure_auto=3")
            for st in sets:
                ctl(caps, st)
            sc.settle_on_auto(caps)
            ctl(caps, "brightness=0")
            ctl(caps, "backlight_compensation=1")
            for _, dev in caps.values():
                set_manual_exposure(dev, EXPOSURE)
            time.sleep(sc.SETTLE_S)
            r = measure(caps, teensy, 900, pulse_us=100)
            log("%-44s cam1 %+6.1f (surround %5.1f)   cam2 %+6.1f (surround %5.1f)"
                % (name, r[1][0] - r[1][1], r[1][1], r[2][0] - r[2][1], r[2][1]))
    finally:
        try:
            teensy.cmd("STOP", expect=None)
            teensy.cmd("TRIG_DISARM")
        except Exception:  # noqa: BLE001
            pass
        sc.set_trigger_mode(caps, False)
        ctl(caps, "gain=0")
        ctl(caps, "brightness=0")
        ctl(caps, "backlight_compensation=1")
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, dev in caps.values():
            cap.release()
            set_manual_exposure(dev, None)
        teensy.close()
        with open("run8/settle_target_test.txt", "w") as fh:
            fh.write(chr(10).join(lines) + chr(10))


if __name__ == "__main__":
    main()
