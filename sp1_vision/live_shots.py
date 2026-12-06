#!/usr/bin/env python3
"""The live service: arm when the simulator is ready, find the ball at rest,
detect the shot, analyse it, send it (live shots design 2026-11-30; the
fast path of the fast live analysis design 2026-12-01).

    python3 -m sp1_vision.live_shots [--socket /tmp/jetson_lm.sock] [--shots-root ~/shots]

States (transition()):
    offline   - no simulator (sim_link's state file says disconnected); cameras released
    idle      - simulator connected but not ready; cameras open, no strobe
    armed     - simulator ready; strobe + trigger running in the pattern of the shot mode
                (putt: both cameras on the same edge; short/full: cam2 1 ms after
                cam1), no ball yet
    ready     - a ball lies still in both cameras and its pre-impact work (crop
                references, refined rest: fast_analysis.prepare, renewed every
                PREP_REFRESH_S) is done (LED slow blink, ball_detected to the
                simulator); the first gone frame starts the stereo tracker
                (fast_track), frame pair by frame pair as they arrive
    analysing - the tracker seeded (a ball left the rest spot): tracking goes on
                to its end, the strobe stops, fast_analysis.finish, the shot
                is sent and recorded (LED fast blink)
A candidate where nothing left the spot keeps the ball ready (the next one
needs the spot present again; it is recorded under shots/candidates/); a
sent shot (or a failed send) -> idle, until the simulator is ready again or
SEARCH_AFTER_SHOT_S have passed: then the next ball is searched while the
simulator still shows its ball animation (an "early" search) - ready waits
for the simulator before it tells the player (ball_detected, LED) and
watches for an impact; a refused one (rejected, an error) -> armed, the
simulator never saw it.

The capture threads and the tracking run in this process (the two cameras'
crops of a period in two threads); the rest samples and the preps run in
worker processes at nice +10 so a busy CPU never starves the cameras
(2026-12-01: under load arrival gaps reached 34 ms, and shot_times snaps
arrival steps to whole periods).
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
from sp1_vision import fast_analysis, fast_track, flash_patterns, live_detect, shot_message, shot_mode  # noqa: E402
from sp1_vision import shot_times, strobe_shot, strobe_spin  # noqa: E402

OFFLINE, IDLE, ARMED, READY, ANALYSING = "offline", "idle", "armed", "ready", "analysing"

_TABLE = {
    (OFFLINE, "connected"): IDLE,
    (IDLE, "sim_ready"): ARMED,
    (IDLE, "search_early"): ARMED,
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
REST_SAMPLE_S = 0.5         # rest samples once ready (a rest_lost check; no extra load at the hit)
REST_SEARCH_SAMPLE_S = 0.25 # ...while searching: "ready" took up to 5 s after placing (2026-12-05)
REST_LOST_SAMPLES = 2       # empty rest samples in a row before ready -> armed
SIM_POLL_S = 0.2
FRAME_LATENCY_S = 0.02
PREP_WINDOW_S = 1.0         # frames before t_p a prep needs (rest_ball.WINDOW_S, the reference)
TRACK_STALL_S = 1.0         # tracking ends when no new frame has come for this long
CONE_WORKERS = 3
RECORD_BEFORE_S = 1.0       # the recording starts this long before the impact
SEARCH_AFTER_SHOT_S = 3.0   # after a sent shot the next ball is searched from then on, simulator
                            # ready or not (owner 2026-12-04: its ready came after the ball
                            # animation and 2 s of search after that; a golfer needs ~3 s for a ball)
CANDIDATES_DIR = "candidates"   # unseeded candidates, for diagnosis (2026-12-04: two hard putts
MAX_CANDIDATE_RECORDINGS = 50   # never seeded and left nothing to look at)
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
    from cam2's newest frame: in the short/full patterns cam2 exposes 1 ms
    after cam1, so when its frame is there, its cam1 partner is too; the other
    way round the partner is often not there yet (putt: both cameras expose on
    the same edge)."""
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


def write_recording(root, when, mode, got, info, res, timing, to_json=None):
    """~/shots/YYYY-MM-DD/HHMMSS_<mode>/ with raw/, trigger.json, result.json,
    timing.json; the path. to_json: res -> plain dict (default
    strobe_spin.result_json)."""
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
        rj = (to_json or strobe_spin.result_json)(res)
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


def start_cone_pool(ctx, n=CONE_WORKERS):
    """The cone-fit worker processes, started now: a ProcessPoolExecutor
    forks at its first submit, which was the first accepted circle of the
    first shot - the children then held the open V4L2 fds and buffers and
    the Teensy port for good (final review I1). Call before the cameras open."""
    from concurrent.futures import ProcessPoolExecutor
    from sp1_vision import cone_native
    print("[live] cone fit: %s" % cone_native.describe(), flush=True)
    pool = ProcessPoolExecutor(n, mp_context=ctx)
    list(pool.map(time.sleep, [0.05] * n))     # busy workers: every submit starts one
    return pool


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


def _w_prepare(got, t_p, seed_xyz):
    return fast_analysis.prepare(_W["rig"], got, t_p, seed_xyz)


def _decode(buf):
    from sp1_vision import strobe_capture as sc
    return sc.decode(buf)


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
        from concurrent.futures import ThreadPoolExecutor
        from sp1_vision import ball_pair
        self.threads = ThreadPoolExecutor(2)        # the two cameras' crops of a period
        self.cone_pool = start_cone_pool(ctx)      # cone fits off the loop, before the cameras open
        # the link and the LED off the tracking path (final review I6): one
        # thread keeps the ball_detected messages in order
        self.io = ThreadPoolExecutor(1)
        self.bounds = ball_pair.radius_bounds_px(self.rig)
        self.prep = None
        self.state = OFFLINE
        self.sim = shot_mode.read_shot_mode()
        self.mode = None
        self.info = None
        self.last_shot = None
        self.early = False          # armed after a shot while the simulator is still busy
        self.search_at = None       # monotonic time of the early search after a shot
        self._reset_ball()

    # -- helpers ---------------------------------------------------------
    def _reset_ball(self):
        self.rest_watch = live_detect.RestWatch()
        self.ball = None
        self.pending_ball = None
        self.impact_watch = None
        self.rest_job = None
        self.prep_job = None
        self.prep = None
        self.next_prep = 0.0
        self.tracking = None
        self.present = True
        self.empty_samples = 0
        self.next_sample = 0.0
        self.last_frame_t = 0.0
        self.absent_since = None

    def _make_watch(self, ball, buf):
        return live_detect.ImpactWatch(ball, buf)

    def _publish(self):
        write_live_state(LIVE_STATE_PATH, {
            "state": self.state, "mode": self.mode,
            "cameras_held": self.cams.caps is not None, "last_shot": self.last_shot})

    def _ball_detected(self, value):
        self._side(send_request, self.socket_path, {"type": "ball_detected", "value": bool(value)},
                   timeout_s=2.0)

    def _led(self, mode):
        self._side(led, mode)

    def _side(self, fn, *args, **kw):
        """A side effect (the link, the LED) on the io thread, in order; at
        once without one."""
        io = getattr(self, "io", None)
        if io is None:
            fn(*args, **kw)
        else:
            io.submit(fn, *args, **kw)

    def _enter(self, new, why=""):
        old, self.state = self.state, new
        if old == new:
            return
        announced = not self.early      # a READY made early never told the player
        print("[live] %s -> %s %s" % (old, new, why), flush=True)
        if new == OFFLINE:
            self.early, self.search_at = False, None
            self.cams.close()
            self._led("on")
        elif new == IDLE:
            if self.cams.caps is None:
                self.cams.open()
            if self.cams.armed:
                self.cams.disarm()
            self._led("on")
        elif new == ARMED:
            if old == READY and announced:
                self._ball_detected(False)
            if not self.cams.armed:
                self.mode = self.sim.get("mode") or "full"
                self.info = self.cams.arm(self.sim)
            self._reset_ball()
            self._led("on")
        elif new == READY:
            if not self.early:
                self._ball_detected(True)
                self._led("slow")
        elif new == ANALYSING:
            self._ball_detected(False)
            self._led("fast")
        if old == READY and new in (IDLE, OFFLINE) and announced:
            self._ball_detected(False)
        self._publish()

    def _event(self, ev, why=""):
        self._enter(transition(self.state, ev), why or ev)

    # -- per loop ------------------------------------------------------------
    def _poll_sim(self, now=None):
        now = time.monotonic() if now is None else now
        self.sim = shot_mode.read_shot_mode()
        connected = bool(self.sim.get("connected"))
        if not connected:
            if self.state != OFFLINE:
                self._event("disconnected")
            return
        if self.state == OFFLINE:
            self._event("connected")
        held = (self.sim.get("ready_while_busy") and self.search_at is not None
                and now < self.search_at)
        if self.state == IDLE and self.sim.get("ready") and not held:
            # "Schlag waehrend der Animation": ready while the simulator's ball still
            # moves - the next ball is still searched only SEARCH_AFTER_SHOT_S after
            # our own shot (the hit ball may lie in view), but then with the impact
            # watch live at once instead of the early search's wait
            self.search_at = None
            self._event("sim_ready")
        elif self.state == IDLE and self.search_at is not None and now >= self.search_at:
            self.search_at, self.early = None, True
            self._event("search_early", "search early, the simulator still busy")
        elif self.state in (ARMED, READY):
            if not self.sim.get("ready"):
                if not self.early:
                    self._event("sim_not_ready")
                return
            self._follow_sim_mode()
            if self.early:
                self._sim_caught_up()

    def _armed_pattern_key(self):
        info = self.info or {}
        return (info.get("pattern", "short"), info.get("group"))

    def _follow_sim_mode(self):
        """The simulator's shot mode changed. A new flash pattern re-arms (a
        shot is analysed only with the info of the pattern it was armed on); the
        same pattern keeps the strobe and the ready ball, the shot is recorded
        with the new mode. Runs before _sim_caught_up, so a ball made ready
        early is never announced on a pattern that is about to be replaced."""
        if self.tracking is not None:
            # a candidate is being tracked: the shot finishes on the info it was
            # armed with, the next poll after it ended re-arms
            return
        mode = self.sim.get("mode") or "full"
        if self.info is not None and flash_patterns.pattern_for(self.sim).key() != self._armed_pattern_key():
            print("[live] flash pattern %s -> %s (mode %s -> %s): re-arm" % (
                self._armed_pattern_key()[0], flash_patterns.pattern_for(self.sim).key()[0],
                self.mode, mode), flush=True)
            self.cams.disarm()
            if self.state == READY:
                self._enter(ARMED, "flash pattern changed")   # arms, resets the ball
            else:
                self.mode = mode
                self.info = self.cams.arm(self.sim)
                self._reset_ball()
                self._publish()
        elif mode != self.mode:
            print("[live] mode %s -> %s" % (self.mode, mode), flush=True)
            self.mode = mode
            if self.info is not None:
                self.info["shot_mode"] = self.sim
            self._publish()

    def _sim_caught_up(self):
        """The simulator ready after an early search: a ready ball is told to
        the player now, and the impact watch starts at the newest frame -
        what happened while the simulator was busy is not replayed."""
        self.early = False
        print("[live] simulator ready", flush=True)
        if self.state == READY:
            t = self.ring.newest(1)
            if t is not None:
                self.last_frame_t = max(self.last_frame_t, t)
            self._ball_detected(True)
            self._led("slow")

    def _rest_step(self, now):
        if self.rest_job is not None and self.rest_job.ready():
            try:
                objs, amb = self.rest_job.get()
            except Exception as e:      # noqa: BLE001
                print("[live] rest sample failed: %s" % e, flush=True)
                objs, amb = [], False
            self.rest_job = None
            ball = self.rest_watch.add(self.sample_t, objs, amb)
            if self.state == ARMED and ball is not None and self.pending_ball is None:
                self._on_rest_ball(ball, self.sample_t)
            elif self.state == READY:
                self.empty_samples = 0 if objs else self.empty_samples + 1
                if self.empty_samples >= REST_LOST_SAMPLES:
                    self._event("rest_lost")
        if self.rest_job is None and now >= self.next_sample:
            pair = newest_pair(self.ring)
            if pair is not None:
                self.sample_t = pair[0]
                self.rest_job = self.pool.apply_async(_w_rest_sample, pair[1:])
                self.next_sample = now + (REST_SEARCH_SAMPLE_S if self.state == ARMED else REST_SAMPLE_S)

    # -- ball ready: the pre-impact work first (fast live design) -----------------
    def _on_rest_ball(self, ball, t_sample):
        """A stable rest ball while armed: its impact watch, and the first
        prep requested; "ready" waits for that prep (_on_prep)."""
        frames = self.ring.window(1, t_sample, float("inf"))
        if not frames:
            return
        try:
            self.impact_watch = self._make_watch(ball, frames[0][1])
        except ValueError:
            return
        self.pending_ball = ball
        self.last_frame_t = frames[0][0]
        self._request_prep(t_sample, ball)

    def _request_prep(self, t_p, ball):
        got = self.ring.as_got(t_p - PREP_WINDOW_S, t_p + 1e-6)
        self.prep_job = self.pool.apply_async(_w_prepare, (got, t_p, ball.xyz_m))

    def _on_prep(self, prep):
        if not prep.rest_refined:
            # the fast path never sends on the coarse rest (final review I3):
            # a refresh keeps the refined prep it has; a first prep drops the
            # pending ball like a failed one and the next stable rest sample
            # starts again - asking again for the same ball blocked for good
            # on a spot that never refines (acc9 chips, 2026-12-03)
            print("[live] prep not refined: %s" % prep.rest_note, flush=True)
            if self.state == ARMED:
                self.pending_ball, self.impact_watch = None, None
            return
        self.prep = prep
        if self.state == ARMED and self.pending_ball is not None:
            self.ball, self.pending_ball = self.pending_ball, None
            self.present = True
            print("[live] prep %.2f s: %s" % (prep.cost_s, prep.rest_note), flush=True)
            self._event("rest_stable")

    def _prep_step(self, now):
        if self.prep_job is not None and self.prep_job.ready():
            try:
                prep = self.prep_job.get()
            except Exception as e:      # noqa: BLE001
                print("[live] prep failed: %s" % e, flush=True)
                prep = None
                # a failed first prep: the next stable rest sample starts
                # again (final review I4 - pending_ball stayed set and every
                # new rest ball was ignored)
                self.pending_ball = None
            self.prep_job = None
            if prep is not None:
                self._on_prep(prep)
        if (self.state == READY and self.prep_job is None and self.ball is not None
                and now >= self.next_prep):
            t = self.ring.newest(1)
            if t is not None:
                # rest included: see fast_analysis.prepare (acc11)
                self._request_prep(t, self.ball)
                self.next_prep = now + fast_analysis.PREP_REFRESH_S

    # -- the shot: tracked frame pair by frame pair -----------------------------
    def _impact_step(self):
        """New cam1 frames through the impact watch; the first gone frame
        after a present one starts tracking (no hold); none while an early
        search waits for the simulator."""
        if self.early:
            return
        frames = self.ring.window(1, self.last_frame_t + 1e-6, float("inf"))
        for t, buf in frames:
            self.last_frame_t = t
            if self.impact_watch.gone(buf):
                if self.present:
                    self.present = False
                    self._start_tracking(t)
                    return
                if self.absent_since is not None and t - self.absent_since >= live_detect.REARM_S:
                    self.absent_since = None
                    self._event("rest_lost", "spot empty after a candidate")
                    return
            else:
                self.present = True
                self.absent_since = None

    def _start_tracking(self, t_cand):
        self.tracking = {"t_cand": t_cand, "mode": self.mode or "full", "prep": self.prep,
                         "tr": None, "base": None, "k_done": None, "grays": {}, "rays": [],
                         "refused": 0, "seeded": False, "started": time.monotonic(),
                         "lag_s": 0.0, "work_s": 0.0,
                         "cones": fast_analysis.ConeWorkers(getattr(self, "cone_pool", None))}

    def _track_step(self):
        """The periods whose frames have arrived; returns how many were
        processed (0: caught up, the caller may pause)."""
        ctx = self.tracking
        done = 0
        newest = self.ring.newest(1)
        if newest != ctx.get("newest_seen"):
            ctx["newest_seen"], ctx["newest_wall"] = newest, time.monotonic()
        t0 = ctx["t_cand"] - strobe_spin.FLIGHT_FROM_S
        w1 = self.ring.window(1, t0, float("inf"))
        w2 = self.ring.window(2, t0, float("inf"))
        if w1:
            grid = shot_times.period_grid([t for t, _ in w1], [t for t, _ in w2],
                                          strobe_spin.period_s(self.info))
            if ctx["tr"] is None:
                ctx["base"] = w1[0][0] - shot_times.flash_times_s(self.info)[0]
                ctx["tr"] = fast_track.Tracker(self.rig, ctx["prep"].rest_xyz, self.info,
                                               ctx["mode"], ctx["t_cand"] - ctx["base"])
            tr = ctx["tr"]
            last_k = grid[-1][0] if grid else None
            for k, i1, i2 in grid:
                if ctx["k_done"] is not None and k <= ctx["k_done"]:
                    continue
                if not ((i1 is not None and i2 is not None) or k < last_k):
                    break                   # wait for the other camera's frame
                frames = {1: None if i1 is None else w1[i1], 2: None if i2 is None else w2[i2]}
                a = time.monotonic()
                try:
                    self._period(ctx, k, frames)
                except Exception as e:      # noqa: BLE001 - final review I2: a corrupt frame
                    print("[live] period %d failed: %s: %s" % (k, type(e).__name__, e), flush=True)
                    tr.stop("error: %s: %s" % (type(e).__name__, e))
                done += 1
                ctx["work_s"] += time.monotonic() - a
                ctx["t_last"] = frames[1][0] if frames[1] is not None else ctx.get("t_last")
                newest = max(f[0] for f in frames.values() if f is not None)
                ctx["lag_s"] = max(ctx["lag_s"], time.monotonic() - newest)
                ctx["k_done"] = k
                if tr.points and not ctx["seeded"]:
                    ctx["seeded"] = True
                    self._event("impact")
                if tr.state == "done":
                    break
        tr = ctx["tr"]
        # stalled: no new frame for TRACK_STALL_S, not time since the start -
        # a putt still working off its backlog lost its last periods to that
        # (final review M2)
        if tr is not None and tr.state != "done" and done == 0 \
                and time.monotonic() - ctx["newest_wall"] > TRACK_STALL_S:
            tr.stop("frames stalled")
        elif tr is None and time.monotonic() - ctx["started"] > \
                fast_track.max_cap_s(ctx["mode"]) + TRACK_STALL_S:
            self.tracking = None
            return done
        if tr is not None and tr.state == "done":
            self.tracking = None
            if ctx["seeded"]:
                self._finish_shot(ctx)
            elif fast_track.scene_changed(tr.ended_by):
                # the ball picked up or put down: search it anew (2026-12-03
                # 27c, kept on the old spot: two putts missed, a phantom sent)
                self._event("rest_lost")
            else:
                # nothing left the spot: if it stays empty REARM_S, the ball
                # was nudged - _impact_step searches it anew (final review C1)
                self.absent_since = ctx.get("t_last", ctx["t_cand"])
            if not ctx["seeded"]:
                self._record_candidate(ctx, tr)
        return done

    def _record_candidate(self, ctx, tr):
        """An unseeded candidate under shots/candidates/ (the newest
        MAX_CANDIDATE_RECORDINGS), written on the io thread."""
        res = {"status": "candidate: %s (ended by %s)" % (
            (tr.verdict or ("", "?"))[1], tr.ended_by), "track": None, "launch": None,
            "components": None, "timing": {}}
        timing = {"ended_by": tr.ended_by, "prep_age_s": ctx["t_cand"] - ctx["prep"].t_p}
        got = self.ring.as_got(ctx["t_cand"] - RECORD_BEFORE_S, float("inf"))
        root = os.path.join(self.shots_root, CANDIDATES_DIR)
        mode, info = ctx["mode"] + "_candidate", self.info

        def write():
            try:
                write_recording(root, time.time(), mode, got, info, res, timing,
                                to_json=lambda r: {"status": r["status"]})
                prune_recordings(root, MAX_CANDIDATE_RECORDINGS)
            except OSError as e:
                print("[live] candidate not recorded: %s" % e, flush=True)
        self._side(write)

    def _period(self, ctx, k, frames):
        tr, prep = ctx["tr"], ctx["prep"]
        boxes = tr.boxes(k)
        fits = tr.fit_boxes()
        low, high = self.bounds

        def work(cam):
            f = frames[cam]
            if f is None:
                return cam, None, None
            img = _decode(f[1])
            return cam, img, fast_track.crop_candidates(prep.ref(cam), img, boxes[cam], low, high, fits[cam])
        results = list(self.threads.map(work, (1, 2))) if self.threads else [work(1), work(2)]
        cands = {}
        for cam, img, c in results:
            cands[cam] = c
            if img is not None:
                ctx["grays"][(cam, k)] = img
        for cam, kk, t, c in tr.update(k, cands):
            g = ctx["grays"].get((cam, kk))
            if g is None:
                ctx["refused"] += 1
            else:
                ctx["cones"].submit(self.rig, cam, g, c, t, kk, period=k)
        self._take_cones(ctx, ctx["cones"].due(k - fast_analysis.CONE_DELAY_PERIODS))
        if tr.state != "seeking":
            # while seeking every frame is kept: a confirmed seed backfills
            # the periods before it
            for key in [key for key in ctx["grays"] if key[1] < k - 2]:
                del ctx["grays"][key]

    def _take_cones(self, ctx, done):
        tr = ctx["tr"]
        for cam, kk, t, c, o in done:
            if o is None:
                ctx["refused"] += 1
            else:
                ctx["rays"].append(o)
                if hasattr(tr, "set_ray"):
                    tr.set_ray(kk, cam, o.origin, o.direction)

    def _finish_shot(self, ctx):
        tr, prep, t_cand = ctx["tr"], ctx["prep"], ctx["t_cand"]
        try:
            self._take_cones(ctx, ctx["cones"].wait_all())
        except Exception as e:      # noqa: BLE001 - final review I2
            print("[live] cone rays lost: %s" % e, flush=True)
        t_a = time.monotonic()
        try:
            res = fast_analysis.finish(ctx["rays"], ctx["refused"], prep.rest_xyz, prep.rest_refined,
                                       t_cand - ctx["base"], self.floor, tr.verdict)
            res.setdefault("tracker", {})["ended_by"] = tr.ended_by
            res["rest_note"] = prep.rest_note
        except Exception as e:      # noqa: BLE001 - final review I6: a bad shot never ends the service
            res = {"status": "error: %s: %s" % (type(e).__name__, e), "track": None, "launch": None,
                   "components": None, "timing": {}}
        ok, why = shot_message.sendable(res)
        sent = None
        if ok:
            req = shot_message.shot_request(res, self.sim.get("club"))
            reply = send_request(self.socket_path, req)
            sent = reply is not None and reply.get("gspro_code") == 200
        latency = time.monotonic() - t_cand
        # the strobe off after the send: disarm's serial round trips were on
        # the latency path (final review I6)
        try:
            self.cams.disarm()
        except Exception as e:      # noqa: BLE001 - a serial timeout: the keepalive stops the strobe
            print("[live] disarm failed: %s" % e, flush=True)
        timing = dict(res.get("timing", {}), latency_s=latency, compute_s=time.monotonic() - t_a,
                      track_work_s=ctx["work_s"], lag_s=ctx["lag_s"], prep_age_s=t_cand - prep.t_p,
                      prep_cost_s=prep.cost_s, ended_by=tr.ended_by)
        ball = shot_message.ball_data(res)[0] if ok else None
        mode = ctx["mode"]
        print("[live] shot %s: %s; sent %s; latency %.2f s" % (mode, res["status"], sent, latency),
              flush=True)
        try:
            got = self.ring.as_got(t_cand - RECORD_BEFORE_S, float("inf"))
            path = write_recording(self.shots_root, time.time(), mode, got, self.info, res, timing,
                                   to_json=fast_analysis.result_json)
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
        else:
            self.search_at = time.monotonic() + SEARCH_AFTER_SHOT_S
            self._event("sent" if sent else "send_failed")
        broken = getattr(getattr(self, "cone_pool", None), "_broken", False)
        if broken:
            # a dead worker pool stays dead and must not be forked again with
            # the cameras open (I1): end, systemd restarts the service clean
            raise SystemExit("cone workers died: %s" % broken)

    def run(self):
        self._publish()
        next_poll = 0.0
        try:
            while True:
                now = time.monotonic()
                if now >= next_poll:
                    self._poll_sim()
                    next_poll = now + SIM_POLL_S
                if self.tracking is not None:
                    # no rest samples while tracking: the empty spot would
                    # read as "rest lost" mid-shot
                    if not self._track_step():
                        time.sleep(0.001)   # caught up: no spinning on the ring (review M1)
                    continue
                if self.state in (ARMED, READY):
                    self._rest_step(now)
                    self._prep_step(now)
                if self.state == READY and self.impact_watch is not None:
                    self._impact_step()
                    if self.tracking is not None:
                        continue
                time.sleep(0.005)
        finally:
            self.cams.close()
            self.pool.terminate()
            self.threads.shutdown(wait=False)
            self.cone_pool.shutdown(wait=False)
            self.io.shutdown(wait=True)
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
