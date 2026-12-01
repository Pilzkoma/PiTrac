#!/usr/bin/env python3
"""The live service: arm when the simulator is ready, find the ball at rest,
detect the shot, analyse it, send it (live shots design 2026-11-30).

    python3 -m sp1_vision.live_shots [--socket /tmp/jetson_lm.sock] [--shots-root ~/shots]

States (transition()):
    offline   - no simulator (sim_link's state file says disconnected); cameras released
    idle      - simulator connected but not ready; cameras open, no strobe
    armed     - simulator ready; strobe + trigger running in the offset pattern, no ball yet
    ready     - a ball lies still in both cameras (LED slow blink, ball_detected to the simulator)
    analysing - impact seen: the flight window is captured, the strobe stops, the
                shot is analysed, sent and recorded (LED fast blink)
A sent shot (or a failed send) -> idle, until the simulator is ready again; a
refused one (ball nudged, picked up: no track, rejected) -> armed, the simulator
never saw it.

The capture threads run in this process; the rest samples, the rest refine and
the analysis's helpers run in worker processes at nice +10 so a busy CPU never
starves the cameras (2026-12-01: under load arrival gaps reached 34 ms, and
shot_times snaps arrival steps to whole periods).
"""

import argparse
import datetime
import json
import os
import shutil
import signal
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sp1_vision import live_analysis, live_detect, rest_ball, shot_message, shot_mode  # noqa: E402
from sp1_vision import strobe_shot, strobe_spin  # noqa: E402

OFFLINE, IDLE, ARMED, READY, ANALYSING = "offline", "idle", "armed", "ready", "analysing"

_TABLE = {
    (OFFLINE, "connected"): IDLE,
    (IDLE, "sim_ready"): ARMED,
    (ARMED, "sim_not_ready"): IDLE,
    (READY, "sim_not_ready"): IDLE,
    (ARMED, "rest_stable"): READY,
    (READY, "rest_lost"): ARMED,
    (READY, "impact"): ANALYSING,
    (ANALYSING, "sent"): IDLE,
    (ANALYSING, "send_failed"): IDLE,
    (ANALYSING, "refused"): ARMED,
}

DEFAULT_SOCKET = "/tmp/jetson_lm.sock"
LIVE_STATE_PATH = "/tmp/jetson_lm_live.json"
SHOTS_ROOT = os.path.join(os.path.expanduser("~"), "shots")
MAX_SHOT_RECORDINGS = 2000
REST_SAMPLE_S = 0.5
REST_LOST_SAMPLES = 2       # empty rest samples in a row before ready -> armed
SIM_POLL_S = 0.2
FRAME_LATENCY_S = 0.02
RECORD_BEFORE_S = 1.0       # the recording starts this long before the impact
WORKER_NICE = 10


def transition(state, event):
    if event == "disconnected":
        return OFFLINE
    return _TABLE.get((state, event), state)


def send_request(socket_path, msg, timeout_s=8.0):
    """One newline-JSON request to sim_link's socket -> its reply, or None."""
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout_s)
        s.connect(socket_path)
        try:
            s.sendall((json.dumps(msg) + "\n").encode("utf-8"))
            buf = b""
            while not buf.endswith(b"\n"):
                chunk = s.recv(4096)
                if not chunk:
                    break
                buf += chunk
        finally:
            s.close()
        return json.loads(buf.decode("utf-8")) if buf.strip() else None
    except (OSError, ValueError, AttributeError):
        return None


def newest_pair(ring, max_dt_s=0.006):
    """(t1, buf1, buf2) of the newest stereo pair in the ring, or None. Taken
    from cam2's newest frame: cam2 exposes 1 ms after cam1 (offset pattern),
    so when its frame is there, its cam1 partner is too; the other way round
    the partner is often not there yet."""
    t2 = ring.newest(2)
    if t2 is None:
        return None
    f2 = ring.window(2, t2, float("inf"))
    f1 = ring.window(1, t2 - max_dt_s, t2 + max_dt_s)
    if not f1 or not f2:
        return None
    t1, b1 = min(f1, key=lambda f: abs(f[0] - t2))
    return t1, b1, f2[0][1]


def _atomic_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(obj, fh, indent=1)
    os.replace(tmp, path)


def write_live_state(path, state):
    try:
        _atomic_json(path, dict(state, pid=os.getpid()))
    except OSError:
        pass


def write_recording(root, when, mode, got, info, res, timing):
    """~/shots/YYYY-MM-DD/HHMMSS_<mode>/ with raw/, trigger.json, result.json,
    timing.json; the path."""
    dt = datetime.datetime.fromtimestamp(when)
    path = os.path.join(root, dt.strftime("%Y-%m-%d"), dt.strftime("%H%M%S") + "_" + mode)
    n = 1
    while os.path.exists(path):
        n += 1
        path = os.path.join(root, dt.strftime("%Y-%m-%d"), "%s_%s_%d" % (dt.strftime("%H%M%S"), mode, n))
    os.makedirs(path)
    t0 = min(frames[0][0] for frames in got.values() if frames) if any(got.values()) else 0.0
    strobe_shot.save_raw(path, got, t0)
    _atomic_json(os.path.join(path, "trigger.json"), info)
    try:
        rj = strobe_spin.result_json(res)
    except Exception:           # noqa: BLE001 - a short "no track" dict: keep what there is
        rj = {"status": res.get("status")}
    rj["recording_t0"] = t0
    _atomic_json(os.path.join(path, "result.json"), rj)
    _atomic_json(os.path.join(path, "timing.json"), timing)
    return path


def prune_recordings(root, keep=MAX_SHOT_RECORDINGS):
    """Keep the newest `keep` recordings (by date folder and name)."""
    try:
        days = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
    except OSError:
        return
    shots = [os.path.join(root, d, n) for d in days
             for n in sorted(os.listdir(os.path.join(root, d)))]
    for p in shots[:max(0, len(shots) - keep)]:
        shutil.rmtree(p, ignore_errors=True)
    for d in days:
        dp = os.path.join(root, d)
        if os.path.isdir(dp) and not os.listdir(dp):
            os.rmdir(dp)


def led(mode):
    strobe_shot.status_led(mode)


def _on_sigterm(signum, frame):
    raise SystemExit(0)


def install_sigterm():
    """systemctl stop / restart / kill sends SIGTERM; without a handler the
    process ends without run()'s finally - cameras left in trigger mode, the
    Teensy armed (final review I1)."""
    signal.signal(signal.SIGTERM, _on_sigterm)


# ---- worker processes -------------------------------------------------------

_W = {}


def _worker_init():
    try:
        os.nice(WORKER_NICE)
    except (AttributeError, OSError):
        pass
    from sp1_vision import stereo_geometry
    _W["rig"] = stereo_geometry.load_rig()


def _w_rest_sample(b1, b2):
    from sp1_vision import strobe_event
    return strobe_event.rest_sample(_W["rig"], b1, b2)


# ---- the service --------------------------------------------------------------

class LiveService:
    def __init__(self, socket_path=DEFAULT_SOCKET, shots_root=SHOTS_ROOT):
        import multiprocessing
        from sp1_vision import ball_track, live_capture, mark_map, stereo_geometry
        self.socket_path, self.shots_root = socket_path, shots_root
        self.rig = stereo_geometry.load_rig()
        self.mmap = mark_map.load_map()
        self.floor = ball_track.Floor.default()
        self.ring = live_capture.RingBuffer()
        self.cams = live_capture.LiveCameras(self.ring)
        ctx = multiprocessing.get_context("fork")
        self.pool = ctx.Pool(2, initializer=_worker_init)
        self.state = OFFLINE
        self.sim = shot_mode.read_shot_mode()
        self.mode = None
        self.info = None
        self.last_shot = None
        self._reset_ball()

    # -- helpers ---------------------------------------------------------
    def _reset_ball(self):
        self.rest_watch = live_detect.RestWatch()
        self.ball = None
        self.impact_watch = None
        self.rest_job = None
        self.empty_samples = 0
        self.next_sample = 0.0
        self.last_frame_t = 0.0

    def _publish(self):
        write_live_state(LIVE_STATE_PATH, {
            "state": self.state, "mode": self.mode,
            "cameras_held": self.cams.caps is not None, "last_shot": self.last_shot})

    def _ball_detected(self, value):
        send_request(self.socket_path, {"type": "ball_detected", "value": bool(value)}, timeout_s=2.0)

    def _enter(self, new, why=""):
        old, self.state = self.state, new
        if old == new:
            return
        print("[live] %s -> %s %s" % (old, new, why), flush=True)
        if new == OFFLINE:
            self.cams.close()
            led("on")
        elif new == IDLE:
            if self.cams.caps is None:
                self.cams.open()
            if self.cams.armed:
                self.cams.disarm()
            led("on")
        elif new == ARMED:
            if old == READY:
                self._ball_detected(False)
            if not self.cams.armed:
                self.mode = self.sim.get("mode") or "full"
                self.info = self.cams.arm(self.sim)
            self._reset_ball()
            led("on")
        elif new == READY:
            self._ball_detected(True)
            led("slow")
        elif new == ANALYSING:
            self._ball_detected(False)
            led("fast")
        if old == READY and new in (IDLE, OFFLINE):
            self._ball_detected(False)
        self._publish()

    def _event(self, ev, why=""):
        self._enter(transition(self.state, ev), why or ev)

    # -- per loop ------------------------------------------------------------
    def _poll_sim(self):
        self.sim = shot_mode.read_shot_mode()
        connected = bool(self.sim.get("connected"))
        if not connected:
            if self.state != OFFLINE:
                self._event("disconnected")
            return
        if self.state == OFFLINE:
            self._event("connected")
        if self.state == IDLE and self.sim.get("ready"):
            self._event("sim_ready")
        elif self.state in (ARMED, READY):
            if not self.sim.get("ready"):
                self._event("sim_not_ready")
            elif (self.sim.get("mode") or "full") != self.mode:
                # one pattern for every mode (spec): no re-arm, the ready ball
                # stays ready; the shot is recorded with the new mode (final review I4)
                print("[live] mode %s -> %s" % (self.mode, self.sim.get("mode")), flush=True)
                self.mode = self.sim.get("mode") or "full"
                if self.info is not None:
                    self.info["shot_mode"] = self.sim
                self._publish()

    def _rest_step(self, now):
        if self.rest_job is not None and self.rest_job.ready():
            try:
                objs, amb = self.rest_job.get()
            except Exception as e:      # noqa: BLE001
                print("[live] rest sample failed: %s" % e, flush=True)
                objs, amb = [], False
            self.rest_job = None
            ball = self.rest_watch.add(self.sample_t, objs, amb)
            if self.state == ARMED and ball is not None:
                frames = self.ring.window(1, self.sample_t, float("inf"))
                if frames:
                    try:
                        self.impact_watch = live_detect.ImpactWatch(ball, frames[0][1])
                    except ValueError:
                        return
                    self.ball = ball
                    self.last_frame_t = frames[0][0]
                    self._event("rest_stable")
            elif self.state == READY:
                self.empty_samples = 0 if objs else self.empty_samples + 1
                if self.empty_samples >= REST_LOST_SAMPLES:
                    self._event("rest_lost")
        if self.rest_job is None and now >= self.next_sample:
            pair = newest_pair(self.ring)
            if pair is not None:
                self.sample_t = pair[0]
                self.rest_job = self.pool.apply_async(_w_rest_sample, pair[1:])
                self.next_sample = now + REST_SAMPLE_S

    def _impact_step(self):
        frames = self.ring.window(1, self.last_frame_t + 1e-6, float("inf"))
        for t, buf in frames:
            self.last_frame_t = t
            t_imp = self.impact_watch.feed(t, buf)
            if t_imp is not None:
                return t_imp
        return None

    def _shot(self, t_imp):
        self._event("impact")
        mode = self.mode or "full"
        f_s = live_analysis.flight_s(mode)
        self.ring.wait_until(t_imp + f_s + FRAME_LATENCY_S, timeout=1.0)
        try:
            self.cams.disarm()
        except Exception as e:      # noqa: BLE001 - a serial timeout: the keepalive stops the strobe
            print("[live] disarm failed: %s" % e, flush=True)
        got = self.ring.as_got(t_imp - RECORD_BEFORE_S, t_imp + f_s + FRAME_LATENCY_S)
        t_a = time.monotonic()
        try:
            if got[1] and self.impact_watch.still_there(got[1][-1][1]):
                # final review I7: nudged or covered, not hit - no analysis
                res = {"status": "rejected: the ball lies at its rest spot again (no shot)",
                       "track": None, "launch": None, "components": None, "timing": {}}
            else:
                # final review I8: the rest refined at the impact from the second
                # before it, as acceptance 1's replay does
                rest_xyz, note = rest_ball.rest_position(self.rig, got, t_imp, self.ball.xyz_m)
                res = live_analysis.analyse_window(self.rig, self.mmap, self.floor, self.info, got,
                                                   t_imp, rest_xyz, note.startswith("refined"), mode)
                res["rest_note"] = note
        except Exception as e:      # noqa: BLE001 - final review I6: a bad shot never ends the service
            res = {"status": "error: %s: %s" % (type(e).__name__, e), "track": None, "launch": None,
                   "components": None, "timing": {}}
        ok, why = shot_message.sendable(res)
        sent = None
        if ok:
            req = shot_message.shot_request(res, self.sim.get("club"))
            reply = send_request(self.socket_path, req)
            sent = reply is not None and reply.get("gspro_code") == 200
        latency = time.monotonic() - t_imp
        timing = dict(res.get("timing", {}), latency_s=latency, compute_s=time.monotonic() - t_a)
        ball = shot_message.ball_data(res)[0] if ok else None
        print("[live] shot %s: %s; sent %s; latency %.2f s" % (mode, res["status"], sent, latency),
              flush=True)
        try:
            path = write_recording(self.shots_root, time.time(), mode, got, self.info, res, timing)
            prune_recordings(self.shots_root)
        except OSError as e:
            path = None
            print("[live] recording not written: %s" % e, flush=True)
        self.last_shot = {"at": datetime.datetime.now().isoformat(timespec="seconds"),
                          "status": res["status"], "sent": sent, "latency_s": round(latency, 2),
                          "speed_mph": ball["Speed"] if ball else None,
                          "spin_source": shot_message.ball_data(res)[1] if ok else None,
                          "recording": path}
        if not ok:
            self._event("refused", why)
        elif sent:
            self._event("sent")
        else:
            self._event("send_failed")

    def run(self):
        self._publish()
        next_poll = 0.0
        try:
            while True:
                now = time.monotonic()
                if now >= next_poll:
                    self._poll_sim()
                    next_poll = now + SIM_POLL_S
                if self.state in (ARMED, READY):
                    self._rest_step(now)
                if self.state == READY and self.impact_watch is not None:
                    t_imp = self._impact_step()
                    if t_imp is not None:
                        self._shot(t_imp)
                        continue
                time.sleep(0.005)
        finally:
            self.cams.close()
            self.pool.terminate()
            led("on")
            write_live_state(LIVE_STATE_PATH, {"state": OFFLINE, "mode": None,
                                               "cameras_held": False, "last_shot": self.last_shot})


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python3 -m sp1_vision.live_shots")
    ap.add_argument("--socket", default=DEFAULT_SOCKET)
    ap.add_argument("--shots-root", default=SHOTS_ROOT)
    args = ap.parse_args(argv)
    install_sigterm()
    LiveService(args.socket, args.shots_root).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
