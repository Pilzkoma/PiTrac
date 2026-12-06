#!/usr/bin/env python3
"""Record a shot under continuous strobe and find it afterwards.

    python3 -m sp1_vision.strobe_shot --seconds 15 --out /tmp/shot1

The cameras have no trigger input and deliver frames 11-20 ms late, so a hit
cannot be reacted to. Instead: the Teensy strobes continuously (RUN), both
cameras expose ~8 ms of every 8.33 ms frame and stream into memory, and only
afterwards is the recording searched for frames that differ from the still
scene. A moving ball appears in those frames once per flash - a stroboscopic
multi-exposure, like PiTrac's camera 2, but on both cameras and without a
trigger.

First-version tool for looking at the result: it saves, per camera, the
frames with motion (flash frame and difference image) plus a contact sheet,
and prints a motion timeline. Nothing is measured yet.

The still-scene reference is scaled per frame before subtracting: with the
strobe free-running against the exposure, each frame catches a whole number
of flashes that varies by one, so the lit background flickers by that much.

--trigger (2026-11-12) uses the cameras' hardware trigger instead: both in
UVC trigger mode, the Teensy (firmware v0.3) sends an edge every 10 ms -
100 fps, the most the B0332s follow; at 105 fps they skip every other edge
- and one flash 0.9 ms after each edge, inside a 0.5 ms exposure that starts
0.78 ms after the edge in both cameras within 25 us. One ball image per
frame, the same instant in both cameras, 16x less ambient than 8 ms.

--trigger --offset-us 1000 (2026-11-21, firmware v0.4, part 3 of the
ball-marks design): cam2 gets its edge 1 ms after cam1 and each camera its
own flash 0.9 ms after its own edge (SEQ / SEQ_RUN); the two exposure
windows are 0.4 ms apart and neither camera sees the other's flash
(strobe_runs/2026-11-21_offset_trigger). trigger.json next to raw/ records
period, offset, delay and pulse, so each camera's flash time is known.
"""

import argparse
import json
import os
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sp1_vision import flash_patterns  # noqa: E402
from sp1_vision import frame_analysis  # noqa: E402
from sp1_vision import shot_mode  # noqa: E402
from sp1_vision import strobe_capture as sc  # noqa: E402
from sp1_vision import trigger_seq  # noqa: E402
from sp1_vision.calibration_capture import FIXED_GAIN, set_manual_exposure  # noqa: E402

REFERENCE_SKIP_S = 0.3      # after the strobe starts: still settling, not searched
REFERENCE_STRIDE = 8        # every 8th frame goes into the median reference
MOTION_LEVEL = 25           # grey levels of |frame - reference| counted as motion
MAX_SAVED = 60              # motion frames saved per camera
# Only rows from here down count towards the motion score: the floor, where a
# putt or the start of a chip runs. Above it a running screen and people in
# the room raised false alarms on the first dry run (2026-11-11).
SCORE_TOP_ROW = 350
# A frame is searched for a ball only if at least this many floor pixels
# moved; a ball 25 px in radius alone covers ~2000.
MIN_MOTION_PX = 400


def trigger_run_commands(period_ms, delay_us, pulse_us, max_ms, offset_us):
    """Teensy lines that start the triggered recording: TRIG_RUN, or with an
    offset SEQ (each camera its own edge and flash) + SEQ_RUN."""
    period_us = int(round(period_ms * 1000))
    if offset_us is None:
        return ["TRIG_RUN,{},{},{},{}".format(period_us, delay_us, pulse_us, max_ms)]
    return [trigger_seq.seq_command(trigger_seq.offset_schedule(offset_us, delay_us, pulse_us)),
            "SEQ_RUN,{},{}".format(period_us, max_ms)]


def trigger_info(period_ms, delay_us, pulse_us, exposure_units, offset_us, shot_mode_state=None):
    """What trigger.json records: each camera's edge and flash in the period,
    and the fixed V4L2 gain the cameras ran at (never auto, FIXED_GAIN), and
    the shot mode the simulator's player information gave (shot_mode) -
    shot_mode_state as main read it before the recording started (final
    review I3: by the time trigger.json is written the simulator may have
    moved on), else read now."""
    off = offset_us or 0
    return {"period_us": int(round(period_ms * 1000)), "delay_us": delay_us,
            "pulse_us": pulse_us, "exposure_units": exposure_units, "offset_us": offset_us,
            "cam_edge_us": {"1": 0, "2": off},
            "cam_flash_us": {"1": delay_us, "2": off + delay_us},
            "gain": FIXED_GAIN,
            "shot_mode": shot_mode.read_shot_mode() if shot_mode_state is None else shot_mode_state}


def build_pattern(args):
    """The flash pattern --pattern asks for (offline: club missing -> wedges)."""
    if args.pattern == "throw":
        return flash_patterns.throw_pattern()
    return flash_patterns.pattern_for({"mode": "full", "club": args.club}, live=False)


def pattern_record(p, sim, exposure):
    """trigger.json for a pattern recording: flash_patterns.record with the
    exposure the cameras actually got (--exposure may differ from the pattern's)."""
    rec = flash_patterns.record(p, sim)
    rec["exposure_units"] = exposure
    return rec


def start_pattern(teensy, caps, p, gamma, exposure, max_ms):
    """Start the coded train free-running: trigger mode off, gamma, exposure,
    settle, then the pattern's Teensy lines (RUN is capped at max_ms, so no
    keepalive is needed)."""
    teensy.cmd("TRIG_DISARM")
    sc.set_trigger_mode(caps, False)
    sc.set_gamma(caps, gamma)
    for _, dev in caps.values():
        set_manual_exposure(dev, exposure)
    time.sleep(sc.SETTLE_S)
    for line in flash_patterns.teensy_lines(p, max_ms=max_ms):
        teensy.cmd(line)


def status_led(mode):
    """The carrier's power LED as status light (sp4_gspro/jetsonlm-led):
    fast blink while recording. Best-effort: without the sudoers entry from
    install_system_permissions.sh nothing happens."""
    import subprocess
    try:
        subprocess.run(["sudo", "-n", "/usr/local/sbin/jetsonlm-led", mode],
                       capture_output=True, timeout=3)
    except (subprocess.TimeoutExpired, OSError):
        pass


def stream(cap, stop, out):
    while not stop.is_set():
        ok, buf = cap.read()
        if ok and buf is not None:
            out.append((time.monotonic(), buf.copy()))


class Reference:
    """The still scene as two images: frames that caught fewer flashes and
    frames that caught one more. A still frame is a mix of the two - ambient
    stays, the flash-lit part steps by one flash - so each frame is fitted as
    a*low + b*high (least squares) and what the fit cannot explain moved.

    Both are temporal medians over the whole recording (every
    REFERENCE_STRIDE-th frame): whatever moves only briefly - the ball, the
    club, the player - drops out. The first version took the first half
    second instead, and on the first putt the player was still in frame
    then, so every later frame differed from it."""

    def __init__(self, frames, t0):
        imgs = [sc.decode(b) for ta, b in frames[::REFERENCE_STRIDE]]
        if len(imgs) < 6:
            raise RuntimeError("too few reference frames")
        means = np.array([im.mean() for im in imgs])
        cut = np.median(means)
        low = [im for im, m in zip(imgs, means) if m <= cut]
        high = [im for im, m in zip(imgs, means) if m > cut] or low
        self.a = np.median(np.stack(low), axis=0).astype(np.float32)
        self.b = np.median(np.stack(high), axis=0).astype(np.float32)
        aa, ab, bb = (self.a * self.a).sum(), (self.a * self.b).sum(), (self.b * self.b).sum()
        self.inv = np.linalg.pinv(np.array([[aa, ab], [ab, bb]], dtype=np.float64))

    def compare(self, buf):
        """(img, diff, score) for one MJPEG frame."""
        img = sc.decode(buf)
        f = img.astype(np.float32)
        ca, cb = self.inv @ np.array([(f * self.a).sum(), (f * self.b).sum()])
        diff = cv2.GaussianBlur(np.abs(f - ca * self.a - cb * self.b), (5, 5), 0)
        score = int((diff[SCORE_TOP_ROW:] > MOTION_LEVEL).sum())
        return img, np.clip(diff, 0, 255).astype(np.uint8), score


def ball_circles(diff):
    """Ball-shaped spots in a difference image, as [(u, v, r)].

    The same detector the triangulation uses (frame_analysis.ball_candidates),
    run on the difference stretched to full contrast - its edge threshold is
    absolute. Area alone could not tell a ball from the player: on the first
    putt recording the player's feet and legs scored highest. Only the floor
    band counts, as for the motion score.
    """
    top = max(float(np.percentile(diff, 99.9)), 1.0)
    stretched = np.clip(diff.astype(np.float32) * (220.0 / top), 0, 255).astype(np.uint8)
    return [(u, v, r) for u, v, r in frame_analysis.ball_candidates(stretched)
            if v >= SCORE_TOP_ROW]


def contact_sheet(items, path, cols=6, width=320):
    if not items:
        return
    h = int(width * 800 / 1280)
    tiles = []
    for item in items:
        t, img, diff, score = item[:4]
        circles = item[4] if len(item) > 4 else []
        shown = diff.copy()
        for u, v, r in circles:
            cv2.circle(shown, (int(u), int(v)), int(r), 255, 2)
        tile = cv2.resize(np.hstack([img, shown]), (2 * width, h))
        cv2.putText(tile, "%.3f s  %d" % (t, score), (6, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, 255, 1)
        tiles.append(tile)
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    cv2.imwrite(path, np.vstack(rows))


def save_raw(out, got, t0):
    """Every frame as the JPEG the camera sent, named by its time after the
    strobe started, so the recording can be analysed again."""
    for n, frames in got.items():
        d = os.path.join(out, "raw", "cam%d" % n)
        os.makedirs(d, exist_ok=True)
        for ta, buf in frames:
            with open(os.path.join(d, "t%08.4f.jpg" % (ta - t0)), "wb") as fh:
                fh.write(buf.tobytes())


def load_raw(out):
    got = {}
    for n in (1, 2):
        d = os.path.join(out, "raw", "cam%d" % n)
        frames = []
        for name in sorted(os.listdir(d)):
            with open(os.path.join(d, name), "rb") as fh:
                frames.append((float(name[1:-4]), np.frombuffer(fh.read(), np.uint8)))
        got[n] = frames
    return got


def analyse(out, got, seconds):
    for n in sorted(got):
        # The first moments are the strobe and exposure still settling.
        frames = [(t, b) for t, b in got[n] if t >= REFERENCE_SKIP_S]
        ref = Reference(frames, 0.0)
        # Pass 1: scores only - keeping every decoded frame of a 15 s
        # recording would take gigabytes.
        scores = np.array([ref.compare(b)[2] for _, b in frames])
        times = np.array([t for t, _ in frames])
        print("cam%d: %d frames, %.1f fps, motion score median %.0f max %d"
              % (n, len(frames), len(frames) / seconds, float(np.median(scores)),
                 scores.max()))
        # Pass 2: only frames where anything moved on the floor are searched
        # for ball-shaped spots, and only those with one are kept.
        keep = []
        for i in np.flatnonzero(scores > MIN_MOTION_PX):
            img, diff, s = ref.compare(frames[i][1])
            circles = ball_circles(diff)
            if circles:
                keep.append((float(times[i]), img, diff, s, circles))
        print("  %d frames with motion, %d with a ball-shaped spot"
              % (int((scores > MIN_MOTION_PX).sum()), len(keep)))
        if keep:
            runs, start = [], keep[0][0]
            for a, b in zip(keep, keep[1:] + [None]):
                if b is None or b[0] - a[0] > 0.1:
                    runs.append((start, a[0]))
                    if b is not None:
                        start = b[0]
            print("  ball seen in: " + " ".join("%.2f-%.2f s" % r for r in runs))
        keep = keep[:MAX_SAVED]
        d = os.path.join(out, "cam%d" % n)
        os.makedirs(d, exist_ok=True)
        for t, img, diff, s, _ in keep:
            stem = "t%07.3f" % t
            cv2.imwrite(os.path.join(d, stem + "_frame.png"), img)
            cv2.imwrite(os.path.join(d, stem + "_diff.png"), diff)
        contact_sheet(keep, os.path.join(out, "cam%d_sheet.png" % n))
        print("  saved %d motion frames to %s" % (len(keep), d))


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--interval-ms", type=float, default=2.0,
                    help="time between flashes (default %(default)s)")
    ap.add_argument("--pulse-us", type=int, default=100)
    ap.add_argument("--exposure", type=int, default=None,
                    help="100 us units (default 80 = 8 ms; 5 = 0.5 ms with --trigger)")
    ap.add_argument("--trigger", action="store_true",
                    help="hardware-trigger the cameras, one flash per frame")
    ap.add_argument("--trigger-period-ms", type=float, default=10.0)
    ap.add_argument("--trigger-delay-us", type=int, default=900,
                    help="flash after the edge (exposure starts at ~780 us)")
    ap.add_argument("--offset-us", type=int, default=None,
                    help="with --trigger: edge cam2 this much after cam1, each camera "
                         "its own flash (firmware v0.4; 1000 = part 3 of the spin design)")
    ap.add_argument("--pattern", choices=("full", "throw"), default=None,
                    help="record the coded full-swing flash train free-running (8 ms exposure); "
                         "the pattern sets interval and pulse, --interval-ms/--pulse-us are ignored")
    ap.add_argument("--club", default=None,
                    help="with --pattern full: club code picking the gap band (default: wedges)")
    ap.add_argument("--gamma", type=int, default=sc.MEASURE_GAMMA)
    ap.add_argument("--out", required=True)
    ap.add_argument("--analyse", action="store_true",
                    help="analyse the recording already in --out, record nothing")
    args = ap.parse_args(argv)
    if args.pattern and (args.trigger or args.offset_us is not None):
        ap.error("--pattern cannot be combined with --trigger or --offset-us")
    if args.exposure is None:
        args.exposure = 5 if args.trigger else 80
    if args.offset_us is not None and not args.trigger:
        ap.error("--offset-us needs --trigger")
    return args


def main(argv=None):
    args = parse_args(argv)
    os.makedirs(args.out, exist_ok=True)

    if args.analyse:
        got = load_raw(args.out)
        span = max(t for frames in got.values() for t, _ in frames)
        analyse(args.out, got, span)
        return 0

    sc.release_dashboard()
    mode_at_start = None
    teensy = sc.Teensy(sc.TEENSY)
    caps = sc.open_cameras()
    got = {n: [] for n in caps}
    stop = threading.Event()
    try:
        if args.pattern:
            pattern = build_pattern(args)
            mode_at_start = shot_mode.read_shot_mode()
            start_pattern(teensy, caps, pattern, args.gamma, args.exposure,
                          int((args.seconds + 2) * 1000))
        elif args.trigger:
            teensy.cmd("TRIG_ARM")
        else:
            teensy.cmd("PULSES_FAST,{:g}".format(args.interval_ms))
            teensy.cmd("ON_BITS,{}".format(int(round(args.pulse_us / 100.0))))
            teensy.cmd("BAUD,10000")
            teensy.cmd("MODE,FAST")
        if not args.pattern:
            sc.set_gamma(caps, args.gamma)
            for _, dev in caps.values():
                set_manual_exposure(dev, args.exposure)
            time.sleep(sc.SETTLE_S)
            mode_at_start = shot_mode.read_shot_mode()   # the mode the shots are played in (review I3)
        max_ms = int((args.seconds + 2) * 1000)
        if args.pattern:
            pass                       # started above by start_pattern
        elif args.trigger:
            sc.set_trigger_mode(caps, True)
            for line in trigger_run_commands(args.trigger_period_ms, args.trigger_delay_us,
                                             args.pulse_us, max_ms, args.offset_us):
                teensy.cmd(line)
        else:
            teensy.cmd("RUN,{}".format(max_ms))
        t0 = time.monotonic()
        threads = [threading.Thread(target=stream, args=(c, stop, got[n]), daemon=True)
                   for n, (c, _) in caps.items()]
        for th in threads:
            th.start()
        status_led("fast")
        print("strobe running, recording %.0f s - GO" % args.seconds, flush=True)
        time.sleep(args.seconds)
        stop.set()
        for th in threads:
            th.join(timeout=2)
        print("Teensy: " + teensy.cmd("STOP", expect=None), flush=True)
    finally:
        stop.set()
        status_led("on")
        try:
            teensy.cmd("STOP", expect=None)
        except Exception:      # noqa: BLE001
            pass
        if args.trigger:
            sc.set_trigger_mode(caps, False)   # free-running: blocked reads return
            try:
                teensy.cmd("TRIG_DISARM")
            except Exception:  # noqa: BLE001
                pass
        sc.set_gamma(caps, sc.DEFAULT_GAMMA)
        for cap, _ in caps.values():
            cap.release()              # left on manual (calibration_capture.FIXED_GAIN)
        teensy.close()

    save_raw(args.out, got, t0)
    if args.pattern:
        with open(os.path.join(args.out, "trigger.json"), "w") as fh:
            json.dump(pattern_record(pattern, mode_at_start, args.exposure), fh, indent=1)
        print("raw frames in %s/raw, trigger.json in %s; the train analysis comes with plan 2 "
              "(not run here: the old whole-frame search of --analyse needs gigabytes on "
              "room-lit 8 ms frames)" % (args.out, args.out), flush=True)
        return 0
    if args.trigger:
        with open(os.path.join(args.out, "trigger.json"), "w") as fh:
            json.dump(trigger_info(args.trigger_period_ms, args.trigger_delay_us, args.pulse_us,
                                   args.exposure, args.offset_us, mode_at_start), fh, indent=1)
    analyse(args.out, load_raw(args.out), args.seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
