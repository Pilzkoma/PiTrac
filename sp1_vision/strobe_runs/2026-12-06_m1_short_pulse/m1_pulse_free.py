#!/usr/bin/env python3
"""M1 (flash-pattern design 2026-12-06): short flashes on a static ball,
cameras free-running at long exposure, room lights on.

Throwaway spike. Reuses strobe_capture's capture and analysis (one flash per
run, flash frame against the run's own ambient frames, ball patch = most
flash-lit compact spot); only the pulse setting (ON_BITS 1 + BAUD for
10-100 us instead of 100 us steps) and the fire (TEST_FIRE over USB instead
of Pin 29) differ.

    cd ~/JetsonLM && python3 /tmp/m1_pulse_free.py OUTDIR [label]
"""
import csv
import json
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~/JetsonLM"))
from sp1_vision import strobe_capture as sc  # noqa: E402
from sp1_vision.calibration_capture import set_manual_exposure  # noqa: E402

EXPOSURES = (80, 40)                 # 100 us units: 8 ms (pattern 5), 4 ms (fallback 3)
PULSES_US = (10, 20, 30, 50, 100)
REPEATS = 4


class SerialFire:
    def __init__(self, teensy):
        self.teensy = teensy

    def fire(self):
        t = time.monotonic()
        self.teensy.cmd("TEST_FIRE", expect=None)
        return t


def set_pulse(teensy, pulse_us):
    teensy.cmd("PULSES_FAST,0")
    teensy.cmd("ON_BITS,1")
    teensy.cmd("BAUD,%d" % int(round(1e6 / pulse_us)))
    teensy.cmd("MODE,FAST")
    status = teensy.cmd("STATUS", expect=None)
    if "STATE=READY" not in status:
        raise RuntimeError("Teensy not ready: " + status)
    real = [f for f in status.split() if f.startswith("ON_PULSE_US=")]
    return int(real[0].split("=")[1]) if real else pulse_us


def main():
    outdir = sys.argv[1]
    label = sys.argv[2] if len(sys.argv) > 2 else ""
    os.makedirs(outdir, exist_ok=True)
    sc.release_dashboard()
    teensy = sc.Teensy(sc.TEENSY)
    fire = SerialFire(teensy)
    caps = sc.open_cameras()
    rows, results, run_id = [], [], 0
    try:
        sc.set_trigger_mode(caps, False)
        sc.set_gamma(caps, sc.MEASURE_GAMMA)
        for e in EXPOSURES:
            for _, dev in caps.values():
                set_manual_exposure(dev, e)
            time.sleep(sc.SETTLE_S)
            for p in PULSES_US:
                p_real = set_pulse(teensy, p)
                for _ in range(REPEATS):
                    run_id += 1
                    t_fire, got = sc.one_run(caps, fire)
                    s = sc.analyse(run_id, e, p_real, t_fire, got, outdir, rows)
                    results.append({"run": run_id, "exposure_ms": e / 10.0, "pulse_us": p_real,
                                    "cams": {str(n): d for n, d in s.items()}})
                    line = "run %2d  exp %4.1f ms  pulse %3d us " % (run_id, e / 10.0, p_real)
                    for n in sorted(s):
                        d = s[n]
                        if "error" in d:
                            line += "| cam%d %s " % (n, d["error"])
                        elif d["lit"]:
                            line += ("| cam%d lit %d  ball %3.0f->%3.0f (%+4.0f) at %d,%d  base %3.0f "
                                     % (n, d["lit"], d["ball_ambient"], d["ball_flash"],
                                        d["ball_flash"] - d["ball_ambient"],
                                        d["ball_xy"][0], d["ball_xy"][1], d["base_mean"]))
                        else:
                            line += "| cam%d NOT LIT  base %3.0f " % (n, d["base_mean"])
                    print(line, flush=True)
                    time.sleep(0.2)
    finally:
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, _ in caps.values():
            cap.release()
        teensy.close()
    with open(os.path.join(outdir, "frames.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["run", "camera", "exposure_us", "pulse_us", "kernel_ts_s", "arrival_delay_ms",
                    "rise_p99", "mean", "p999", "lit"])
        w.writerows(rows)
    with open(os.path.join(outdir, "summary.json"), "w") as fh:
        json.dump({"label": label, "runs": results}, fh, indent=1)
    print("written to", outdir)


if __name__ == "__main__":
    main()
