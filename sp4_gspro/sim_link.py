#!/usr/bin/env python3
"""
Simulator link - the launch monitor's one connection to the golf simulator.
Project: Jetson LM (SP4). Was shot_receiver.py; reworked for the live shots
(docs/superpowers/specs/2026-11-30-live-shots-design.md).

    live_shots (Python) / pitrac_lm --Unix socket--> THIS SERVICE --TCP--> Golfinator / Muni Golf / GSPro
                                                          |
                                                 state file + SQLite --> dashboard, live_shots

The simulator is the TCP server (Golfinator and GSPro port 921, Muni Golf
9210), this service its client, connected for as long as it runs:
- reads what the simulator sends: Code 201 player information (club,
  distance, Muni's surface; Golfinator's BallReady) -> the shot mode and the
  ready rule (sim_protocol) -> /tmp/jetson_lm_shot_mode.json, raw 201s to
  ~/.jetsonlm/player_info.log; Code 200 answers a shot;
- sends a heartbeat every HEARTBEAT_S with LaunchMonitorIsReady and
  LaunchMonitorBallDetected (the live service sets the latter);
- forwards the shots that arrive on the Unix socket and logs them to SQLite.

Usage:
    python3 sim_link.py --ip 192.168.178.20                 # Golfinator / GSPro, port 921
    python3 sim_link.py --ip 192.168.178.20 --port 9210     # Muni Golf
    python3 sim_link.py --no-forward                        # DB only

Unix socket protocol (newline-delimited JSON, one reply line per request):
    {"type": "shot", "club": "PW", "ball": {...}, "spin_source": "estimated", "recording": "..."}
        -> {"status": "ok", "shot_id": 42, "shot_number": 7, "gspro_code": 200}
    {"club": "7I", "ball": {...}}         (untyped: a shot, as pitrac_lm sends it)
    {"type": "ball_detected", "value": true}  -> {"status": "ok"}
"""

import argparse
import datetime
import json
import os
import select
import signal
import socket
import sys
import threading
import time
from typing import Optional

import lm_settings
import sim_protocol as sp
from ball_physics import compute_flight
from shot_db import ShotDB

DEFAULT_SOCKET_PATH = "/tmp/jetson_lm.sock"
DEFAULT_STATE_PATH = "/tmp/jetson_lm_shot_mode.json"   # what sp1_vision/shot_mode.py reads
DEFAULT_RAW_LOG = os.path.join(os.path.expanduser("~"), ".jetsonlm", "player_info.log")
DEFAULT_TARGET_PORT = 921
DEVICE_ID = "Jetson LM 1.0"
API_VERSION = "1"
TCP_TIMEOUT = 5.0
RECONNECT_S = 2.0
HEARTBEAT_S = 2.0          # well inside a simulator's status timeout (Golfinator: 5.0 s)
CONNECT_TIMEOUT_S = 2.0
SETTINGS_POLL_S = 1.0      # the dashboard's settings (lm_settings) are read this often


def now_iso():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _options(ball, ball_detected, heartbeat):
    return {"ContainsBallData": ball, "ContainsClubData": False,
            "LaunchMonitorIsReady": True, "LaunchMonitorBallDetected": bool(ball_detected),
            "IsHeartBeat": heartbeat}


def shot_payload(shot_number, ball_data, ball_detected=False):
    """GSPro Open Connect v1 shot. BallData gets both BackSpin (GSPro's
    documentation) and Backspin (what Muni Golf's own senders write)."""
    bd = dict(ball_data)
    if "BackSpin" in bd:
        bd["Backspin"] = bd["BackSpin"]
    return {"DeviceID": DEVICE_ID, "Units": "Yards", "ShotNumber": shot_number,
            "APIversion": API_VERSION, "BallData": bd,
            "ShotDataOptions": _options(True, ball_detected, False)}


def heartbeat_payload(shot_number, ball_detected):
    return {"DeviceID": DEVICE_ID, "Units": "Yards", "ShotNumber": shot_number,
            "APIversion": API_VERSION, "ShotDataOptions": _options(False, ball_detected, True)}


class SimLink:
    """The persistent simulator connection (module docstring). One thread
    connects, reads, heartbeats and keeps the state file; send_shot is called
    from the socket server's thread."""

    def __init__(self, ip, port, state_path=DEFAULT_STATE_PATH, raw_log=DEFAULT_RAW_LOG,
                 now=time.monotonic, reconnect_s=RECONNECT_S, heartbeat_s=HEARTBEAT_S,
                 tcp_timeout=TCP_TIMEOUT, settings_path=lm_settings.DEFAULT_PATH,
                 settings_poll_s=SETTINGS_POLL_S):
        self.ip, self.port = ip, port
        self.state_path, self.raw_log = state_path, raw_log
        self.now = now
        self.reconnect_s, self.heartbeat_s, self.tcp_timeout = reconnect_s, heartbeat_s, tcp_timeout
        self.settings_path = settings_path
        self.settings_poll_s = settings_poll_s
        self._settings_due = 0.0
        self.rule = sp.ReadyRule()
        self._apply_settings(self.now())
        self.info = None
        self.ball_detected = False
        self.shot_number = 0
        self._sock = None
        self._send_lock = threading.Lock()      # one message on the wire at a time
        self._reply = threading.Condition()
        self._replies = []                      # codes other than 201 since the last shot
        self._hb_due = 0.0
        self._last_ready = None
        self._last_busy = None
        self._dirty = False
        self._stop = threading.Event()
        self._thread = None
        self._write_state(False)

    # -- public ----------------------------------------------------------
    @property
    def connected(self):
        return self._sock is not None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="sim_link", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)
        self._close()

    def set_ball_detected(self, value):
        value = bool(value)
        changed = value != self.ball_detected
        self.ball_detected = value
        if changed and self.connected:
            self._send(heartbeat_payload(self.shot_number, value))
            self._hb_due = self.now() + self.heartbeat_s

    def send_shot(self, ball_data, club=None):
        """The shot to the simulator; its answer code (200) or None (not
        connected, no answer within tcp_timeout). Not ready afterwards."""
        if not self.connected:
            return None
        self.shot_number += 1
        with self._reply:
            self._replies = []
        if not self._send(shot_payload(self.shot_number, ball_data, self.ball_detected)):
            return None
        self.rule.on_shot_sent(self.now())
        self._write_state(True)
        deadline = time.monotonic() + self.tcp_timeout
        with self._reply:
            while not self._replies:
                left = deadline - time.monotonic()
                if left <= 0 or not self.connected:
                    return None
                self._reply.wait(min(left, 0.1))
            return self._replies.pop(0)

    # -- internals -------------------------------------------------------
    def _apply_settings(self, t):
        """The dashboard's settings (lm_settings), read every settings_poll_s:
        "Schlag waehrend der Animation" switches the ready rule at once."""
        if t < self._settings_due:
            return
        self._settings_due = t + self.settings_poll_s
        on = lm_settings.read_settings(self.settings_path)["shots_during_animation"]
        if on != self.rule.accept_while_busy:
            print("[SimLink] Schlag waehrend der Animation: %s" % ("an" if on else "aus"), flush=True)
            self.rule.accept_while_busy = on

    def _write_state(self, connected):
        """The state file; a failed write (Windows: a reader holds the file
        during the rename) is retried from the loop's tick, never lost."""
        t = self.now()
        ready = self.rule.ready(t)
        busy = self.rule.ready_while_busy(t)
        self._last_ready, self._last_busy = ready, busy
        self._dirty = not sp.write_state(self.state_path, connected, self.info, ready,
                                         now_iso(), os.getpid(), ready_while_busy=busy)

    def _send(self, payload):
        sock = self._sock
        if sock is None:
            return False
        try:
            with self._send_lock:
                sock.sendall(json.dumps(payload).encode("utf-8"))
            return True
        except OSError as e:
            print("[SimLink] send failed: %s" % e)
            self._disconnect()
            return False

    def _connect(self):
        try:
            s = socket.create_connection((self.ip, self.port), timeout=CONNECT_TIMEOUT_S)
        except OSError:
            return False
        s.settimeout(None)
        self._sock = s
        self.rule.on_connect(self.now())
        print("[SimLink] connected to %s:%d" % (self.ip, self.port))
        self._write_state(True)
        self._send(heartbeat_payload(self.shot_number, self.ball_detected))
        self._hb_due = self.now() + self.heartbeat_s
        return True

    def _close(self):
        s, self._sock = self._sock, None
        if s is not None:
            try:
                s.close()
            except OSError:
                pass

    def _disconnect(self):
        if self._sock is None:
            return
        self._close()
        self.rule.on_disconnect()
        print("[SimLink] simulator connection lost")
        self._write_state(False)
        with self._reply:
            self._reply.notify_all()

    def _handle(self, text):
        objs, rest = sp.split_objects(text)
        for o in objs:
            ev = sp.parse_object(o)
            if ev is None:
                continue
            t = self.now()
            if ev["code"] == 201:
                self.info = ev["info"]
                self.rule.on_201(ev["info"], t)
                sp.append_raw_log(self.raw_log, o, now_iso())
                self._write_state(True)
            else:
                if ev["code"] == 200:
                    self.rule.on_200(t)
                with self._reply:
                    self._replies.append(ev["code"])
                    self._reply.notify_all()
        return rest

    def _run(self):
        buf = ""
        was_connected = False
        while not self._stop.is_set():
            if self._dirty:
                self._write_state(self._sock is not None)
            if self._sock is None:
                buf = ""
                if was_connected:              # after a drop, too: no tight reconnect loop
                    was_connected = False
                    self._stop.wait(self.reconnect_s)
                    continue
                if not self._connect():
                    self._stop.wait(self.reconnect_s)
                    continue
                was_connected = True
                continue
            sock = self._sock
            try:
                r, _, _ = select.select([sock], [], [], 0.2)
            except (OSError, ValueError):
                self._disconnect()
                continue
            if r:
                try:
                    data = sock.recv(65536)
                except OSError:
                    data = b""
                if not data:
                    self._disconnect()
                    continue
                buf = self._handle(buf + data.decode("utf-8", errors="replace"))
            t = self.now()
            if self._sock is not None and t >= self._hb_due:
                self._send(heartbeat_payload(self.shot_number, self.ball_detected))
                self._hb_due = t + self.heartbeat_s
            self._apply_settings(t)
            if self._sock is not None and (self.rule.ready(t) != self._last_ready
                                           or self.rule.ready_while_busy(t) != self._last_busy):
                self._write_state(True)            # the 200 fallback came due, or the setting changed


# ---------------------------------------------------------------------------
# Unix socket server
# ---------------------------------------------------------------------------

_shutting_down = False


def handle_message(link, db, session_id, counter, msg):
    """One request from the socket (module docstring) -> its reply dict.
    link None (--no-forward): shots are logged, not sent."""
    kind = msg.get("type", "shot")
    if kind == "ball_detected":
        if link is not None:
            link.set_ball_detected(bool(msg.get("value")))
        return {"status": "ok"}
    if kind != "shot":
        return {"status": "error", "message": "unknown type %r" % kind}
    counter[0] += 1
    club = msg.get("club")
    ball = dict(msg.get("ball") or {})
    code = link.send_shot(ball, club) if link is not None else None
    print("[SimLink] shot #%d %s: %s mph, VLA %s, spin %s (%s) -> %s" % (
        counter[0], club or "?", ball.get("Speed", "?"), ball.get("VLA", "?"),
        ball.get("TotalSpin", "?"), msg.get("spin_source") or "?", code))
    flight = compute_flight(ball_speed_mph=ball.get("Speed", 0), vla_deg=ball.get("VLA", 0),
                            hla_deg=ball.get("HLA", 0), total_spin_rpm=ball.get("TotalSpin", 0),
                            spin_axis_deg=ball.get("SpinAxis", 0))
    ball["CarryDistance"] = flight["carry_yards"]
    # final review I5: a shot the simulator never answered is not "accepted":
    # -1 (the dashboard's ACCEPTED is NULL or 200); --no-forward keeps NULL
    logged_code = -1 if (link is not None and code is None) else code
    shot_id = db.log_shot(session_id=session_id, shot_number=counter[0], club=club,
                          ball_data=ball, club_data=msg.get("club_data") or {},
                          response_code=logged_code, notes=msg.get("recording"),
                          spin_source=msg.get("spin_source"))
    return {"status": "ok", "shot_id": shot_id, "shot_number": counter[0], "gspro_code": code}


def handle_client(client_sock, link, db, session_id, counter):
    buf = ""
    client_sock.settimeout(1.0)
    try:
        while not _shutting_down:
            try:
                data = client_sock.recv(4096)
            except socket.timeout:
                continue
            if not data:
                break
            buf += data.decode("utf-8")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                try:
                    reply = handle_message(link, db, session_id, counter, json.loads(line))
                except ValueError as e:
                    reply = {"status": "error", "message": "invalid JSON: %s" % e}
                except Exception as e:      # noqa: BLE001 - one bad request never ends the service
                    reply = {"status": "error", "message": "%s: %s" % (type(e).__name__, e)}
                client_sock.sendall((json.dumps(reply) + "\n").encode("utf-8"))
    except (ConnectionResetError, BrokenPipeError):
        pass
    finally:
        client_sock.close()


def run_server(socket_path, link, db, session_id):
    if os.path.exists(socket_path):
        os.remove(socket_path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(socket_path)
    server.listen(4)
    server.settimeout(1.0)
    os.chmod(socket_path, 0o777)
    print("[SimLink] listening on %s" % socket_path)
    counter = [0]
    try:
        while not _shutting_down:
            try:
                client, _ = server.accept()
            except socket.timeout:
                continue
            threading.Thread(target=handle_client, args=(client, link, db, session_id, counter),
                             daemon=True).start()
    finally:
        server.close()
        if os.path.exists(socket_path):
            os.remove(socket_path)


def main():
    ap = argparse.ArgumentParser(description="Simulator link: Unix socket -> simulator + SQLite")
    ap.add_argument("--ip", default=None, help="simulator PC (omit to log to the DB only)")
    ap.add_argument("--port", type=int, default=DEFAULT_TARGET_PORT,
                    help="simulator port (default %d: Golfinator, GSPro; Muni Golf 9210)"
                         % DEFAULT_TARGET_PORT)
    ap.add_argument("--socket", default=DEFAULT_SOCKET_PATH)
    ap.add_argument("--player", default="Default Player")
    ap.add_argument("--no-forward", action="store_true", help="log to the DB only")
    ap.add_argument("--db", default="jetson_lm.db")
    args = ap.parse_args()

    db = ShotDB(args.db)
    player = next((p for p in db.list_players() if p["name"] == args.player), None)
    player_id = player["id"] if player else db.add_player(args.player, "RH")
    target = {921: "GSPro", 9210: "Muni Golf"}.get(args.port, "Simulator")
    if args.no_forward or not args.ip:
        target = "Local"
    course_name = "%s Driving Range" % target
    course = db.get_course_by_name(course_name)
    course_id = course["id"] if course else db.add_course(course_name, target, "range")
    session_id = db.start_session(player_id, course_id, target, args.ip or "localhost", args.port)

    link = None
    if args.ip and not args.no_forward:
        link = SimLink(args.ip, args.port)
        link.start()

    def shutdown(signum, frame):
        global _shutting_down
        _shutting_down = True

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    try:
        run_server(args.socket, link, db, session_id)
    finally:
        db.end_session(session_id)
        if link:
            link.stop()
            sp.write_state(link.state_path, False, link.info, False, now_iso(), os.getpid())
        db.close()


if __name__ == "__main__":
    main()
