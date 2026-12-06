#!/usr/bin/env python3
"""Cameras, strobe and the frame ring buffer of the live service (live shots
design 2026-11-30).

- RingBuffer: the last RING_S of raw MJPEG frames per camera with their
  arrival times (time.monotonic), the shape strobe_shot.load_raw gives, so
  strobe_spin / live_analysis read it as a recording. Appends never wait for
  a reader longer than a list copy.
- LiveCameras: both cameras opened manual (strobe_capture.open_cameras: never
  auto exposure), gamma 72, 0.5 ms exposure, in trigger mode, one reader
  thread each; arm() starts the pattern of the shot mode on the Teensy
  (putt: both cameras on one edge; short: cam2 1 ms late) without a cap but with the v0.5 keepalive (fed every FEED_S), disarm()
  stops it. Frames arriving before arm time + ARM_SETTLE_S are dropped (in
  trigger mode a read can return a frame from before; 2026-11-13).

    python3 -m sp1_vision.live_capture --check 5 [--mode putt|short]   # frames per camera while armed
    python3 -m sp1_vision.live_capture --kill-test    # the strobe stops without the feed
"""

import argparse
import collections
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sp1_vision import flash_patterns   # noqa: E402

RING_S = 3.0
PERIOD_MS = 10.0
EXPOSURE_UNITS = flash_patterns.EXPOSURE_TRIGGER
KEEPALIVE_MS = 2000
FEED_S = 0.5
ARM_SETTLE_S = 0.05


STAMP_MAX_AGE_S = 1.0       # a kernel stamp older than this is not the frame just read


def frame_time(stamp_ms, now):
    """A frame's arrival time: the kernel's buffer timestamp (OpenCV's
    CAP_PROP_POS_MSEC, CLOCK_MONOTONIC like time.monotonic - measured
    2026-12-01: ~8 ms before the read, true spacing kept through a 50 ms
    Python stall), so a late read under load does not shift the frame by a
    period (final review I3); time.monotonic when the stamp is missing or
    implausible."""
    t = stamp_ms / 1000.0
    if stamp_ms > 0 and -0.01 <= now - t <= STAMP_MAX_AGE_S:
        return t
    return now


def _all_trigger_off():
    """Both cameras out of UVC trigger mode before the stream opens: a service
    killed while armed leaves them waiting for edges, and open_cameras'
    warm-up reads would block (final review I1)."""
    import subprocess
    from sp1_vision import camera_paths
    for dev in camera_paths.all_devices().values():
        try:
            subprocess.run(["v4l2-ctl", "--device={}".format(dev),
                            "--set-ctrl=exposure_auto_priority=0"],
                           check=False, capture_output=True, timeout=5)
        except (subprocess.TimeoutExpired, OSError):
            pass


class RingBuffer:
    def __init__(self, seconds=RING_S):
        self.seconds = seconds
        self._frames = {1: collections.deque(), 2: collections.deque()}
        self._cond = threading.Condition()

    def append(self, cam, t, buf):
        with self._cond:
            q = self._frames[cam]
            q.append((t, buf))
            while q and q[0][0] < t - self.seconds:
                q.popleft()
            self._cond.notify_all()

    def window(self, cam, t0, t1):
        """[(t, buf)] with t0 <= t < t1, a copy."""
        with self._cond:
            frames = list(self._frames[cam])
        return [(t, b) for t, b in frames if t0 <= t < t1]

    def newest(self, cam):
        with self._cond:
            q = self._frames[cam]
            return q[-1][0] if q else None

    def wait_until(self, t, timeout):
        """True once both cameras hold a frame at or after t."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                if all(q and q[-1][0] >= t for q in self._frames.values()):
                    return True
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._cond.wait(left)

    def as_got(self, t0, t1):
        return {1: self.window(1, t0, t1), 2: self.window(2, t0, t1)}

    def clear(self):
        with self._cond:
            for q in self._frames.values():
                q.clear()


class LiveCameras:
    """Hardware: both cameras and the Teensy (module docstring)."""

    def __init__(self, ring):
        self.ring = ring
        self.caps = None
        self.teensy = None
        self._stop = threading.Event()
        self._readers = []
        self._feeder = None
        self._feeding = threading.Event()
        self._accept_from = float("inf")
        self.armed = False
        self.pattern = None             # the armed flash_patterns.Pattern; kept after disarm
        self._trigger_on = True         # cameras' state, set by open()
        self._exposure_units = EXPOSURE_UNITS

    def open(self):
        from sp1_vision import strobe_capture as sc
        from sp1_vision.calibration_capture import set_manual_exposure
        sc.release_dashboard()
        self.teensy = sc.Teensy(sc.TEENSY)
        _all_trigger_off()
        self.caps = sc.open_cameras()
        sc.set_gamma(self.caps, sc.MEASURE_GAMMA)
        for _, dev in self.caps.values():
            set_manual_exposure(dev, EXPOSURE_UNITS)
        sc.set_trigger_mode(self.caps, True)
        self._trigger_on = True
        self._exposure_units = EXPOSURE_UNITS
        self.teensy.cmd("TRIG_ARM")
        self._stop.clear()
        self._readers = [threading.Thread(target=self._read, args=(n, cap), daemon=True,
                                          name="cam%d" % n)
                         for n, (cap, _) in self.caps.items()]
        for th in self._readers:
            th.start()

    def _read(self, n, cap):
        import cv2
        while not self._stop.is_set():
            ok, buf = cap.read()
            t = frame_time(cap.get(cv2.CAP_PROP_POS_MSEC), time.monotonic())
            if ok and buf is not None and t >= self._accept_from:
                self.ring.append(n, t, buf.copy().reshape(-1))

    def _feed(self, feeding):
        """Feeds the keepalive while this arm's own event is set; a later
        arm gets a new event, so an old feeder always ends."""
        while feeding.is_set():
            try:
                self.teensy.feed()
            except Exception:       # noqa: BLE001 - a dead serial line: the Teensy stops itself
                pass
            time.sleep(FEED_S)

    def _switch_cameras(self, p):
        """Bring trigger mode and exposure to what the pattern needs (only what
        differs), in the order that never leaves a camera waiting for an edge
        nobody sends."""
        from sp1_vision import strobe_capture as sc
        from sp1_vision.calibration_capture import set_manual_exposure
        if p.trigger != self._trigger_on:
            if p.trigger:
                self.teensy.cmd("TRIG_ARM")
                sc.set_trigger_mode(self.caps, True)
            else:
                self.teensy.cmd("TRIG_DISARM")
                sc.set_trigger_mode(self.caps, False)
            self._trigger_on = p.trigger
        if p.exposure_units != self._exposure_units:
            for _, dev in self.caps.values():
                set_manual_exposure(dev, p.exposure_units)
            self._exposure_units = p.exposure_units

    def arm(self, mode_state=None):
        """Start the pattern the shot mode asks for (flash_patterns.pattern_for;
        keepalive, no cap); returns trigger.json's dict (flash_patterns.record)."""
        p = flash_patterns.pattern_for(mode_state or {})
        self._accept_from = float("inf")
        self._switch_cameras(p)         # may raise: before KEEP and the feeder start
        self.teensy.cmd("KEEP,%d" % KEEPALIVE_MS)
        self._feeding.clear()           # an earlier arm's feeder ends
        self._feeding = feeding = threading.Event()
        feeding.set()
        self._feeder = threading.Thread(target=self._feed, args=(feeding,), daemon=True,
                                        name="keepalive")
        self._feeder.start()
        self.ring.clear()
        self._accept_from = time.monotonic() + ARM_SETTLE_S     # after the last switch
        for line in flash_patterns.teensy_lines(p, PERIOD_MS):
            self.teensy.cmd(line)
        self.pattern = p
        self.armed = True
        return flash_patterns.record(p, mode_state)

    def disarm(self):
        if self.teensy is None:
            return
        try:
            self.teensy.cmd("STOP", expect=None)
            self.teensy.cmd("KEEP,0")
        finally:
            self._feeding.clear()
            self._accept_from = float("inf")
            self.armed = False

    def close(self):
        from sp1_vision import strobe_capture as sc
        try:
            self.disarm()
        except Exception:           # noqa: BLE001
            pass
        self._stop.set()
        if self.caps:
            sc.set_trigger_mode(self.caps, False)     # blocked reads return
            for th in self._readers:
                th.join(timeout=2)
            sc.set_gamma(self.caps, sc.DEFAULT_GAMMA)
            for cap, _ in self.caps.values():
                cap.release()                          # stays manual (FIXED_GAIN)
        if self.teensy is not None:
            try:
                self.teensy.cmd("TRIG_DISARM")
            except Exception:       # noqa: BLE001
                pass
            self.teensy.close()
        self.caps = self.teensy = None


def _check(seconds, mode="short"):
    ring = RingBuffer(seconds=seconds + 1.0)
    cams = LiveCameras(ring)
    cams.open()
    try:
        cams.arm({"mode": mode})
        time.sleep(seconds)
        status = cams.teensy.cmd("STATUS", expect=None)
        cams.disarm()
        for n in (1, 2):
            fr = ring.window(n, 0.0, float("inf"))
            ts = [t for t, _ in fr]
            gap = max((b - a for a, b in zip(ts, ts[1:])), default=float("nan"))
            print("cam%d: %d frames in %.1f s, max arrival gap %.1f ms"
                  % (n, len(fr), seconds, gap * 1000))
        print("Teensy: " + status)
    finally:
        cams.close()


def _kill_test():
    ring = RingBuffer()
    cams = LiveCameras(ring)
    cams.open()
    try:
        cams.arm()
        time.sleep(1.0)
        cams._feeding.clear()                       # as if the service died
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            st = cams.teensy.cmd("STATUS", expect=None)
            if "STATE=RUNNING" not in st:
                print("strobe stopped %.2f s after the last feed: %s"
                      % (time.monotonic() - t0, st))
                break
            time.sleep(0.1)
        else:
            print("STROBE STILL RUNNING after 5 s")
    finally:
        cams.close()


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python3 -m sp1_vision.live_capture")
    ap.add_argument("--check", type=float, default=None, metavar="SECONDS")
    ap.add_argument("--mode", choices=("putt", "short"), default="short",
                    help="flash pattern --check arms (putt: both cameras on one edge)")
    ap.add_argument("--kill-test", action="store_true")
    args = ap.parse_args(argv)
    if args.kill_test:
        _kill_test()
    else:
        _check(args.check or 5.0, args.mode)
    return 0


if __name__ == "__main__":
    sys.exit(main())
