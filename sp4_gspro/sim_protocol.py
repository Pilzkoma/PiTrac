"""The simulator side of GSPro Open Connect v1, pure (no sockets).

Ported from pitrac_lm's shot_mode.cpp when the simulator connection moved to
Python (docs/superpowers/specs/2026-11-30-live-shots-design.md): splitting the
stream into JSON objects (simulators glue replies), Code 201 player
information, the shot-mode rule, the state file the dashboard and the live
service read (/tmp/jetson_lm_shot_mode.json, sp1_vision/shot_mode.py) and the
raw 201 log. New here: the ready rule - when the simulator is ready for the
next shot, which arms the launch monitor.

Muni Golf sends `{"Code":201,"Message":"Muni Golf Player Information",
"Player":{"Handed","Club","Surface","DistanceToTarget":<int>}}` whenever the
next shot is set up; Golfinator adds `"BallReady": true` for that moment and,
since 2026-12-05, `"AcceptsShots"` (a shot sent now would be played, also while
its ball still moves) - used only with the dashboard setting "Schlag waehrend
der Animation" (lm_settings.py, docs/superpowers/specs/2026-12-05-shots-during-animation-design.md).
"""

import collections
import json
import math
import os

SHORT_GAME_MAX_YD = 44.0
READY_AFTER_S = 8.0
RAW_LOG_CAP_BYTES = 1 << 20
WEDGES = ("PW", "GW", "SW", "LW")

PlayerInfo = collections.namedtuple("PlayerInfo", "handed club distance_yd surface ball_ready accepts_shots",
                                    defaults=(None,))


def split_objects(text):
    """(complete top-level {...} objects in order, the unconsumed tail).
    Strings and escapes are respected; text before an object that is not one
    is dropped, an incomplete object is returned as the tail."""
    out = []
    depth = 0
    in_string = escape = False
    start = None
    for i, c in enumerate(text):
        if in_string:
            if escape:
                escape = False
            elif c == "\\":
                escape = True
            elif c == '"':
                in_string = False
            continue
        if c == '"':
            if depth > 0:
                in_string = True
        elif c == "{":
            if depth == 0:
                start = i
            depth += 1
        elif c == "}" and depth > 0:
            depth -= 1
            if depth == 0:
                out.append(text[start:i + 1])
    return out, (text[start:] if depth > 0 else "")


def _distance(raw):
    if raw is None or isinstance(raw, bool):
        return None
    try:
        v = float(raw)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v) or v < 0.0:
        return None
    return v


def _text(v):
    return v if isinstance(v, str) else ("" if v is None else str(v))


def parse_object(obj_text):
    """One JSON object as an event: {"code": 201, "info": PlayerInfo},
    {"code": 200}, {"code": n, "message": str}; None when it is not JSON or
    has no numeric Code."""
    try:
        obj = json.loads(obj_text)
    except ValueError:
        return None
    if not isinstance(obj, dict):
        return None
    code = obj.get("Code")
    if isinstance(code, bool) or not isinstance(code, (int, float)):
        return None
    code = int(code)
    if code == 201:
        p = obj.get("Player") if isinstance(obj.get("Player"), dict) else {}
        br = p.get("BallReady")
        acc = p.get("AcceptsShots")
        return {"code": 201, "info": PlayerInfo(
            _text(p.get("Handed")), _text(p.get("Club")), _distance(p.get("DistanceToTarget")),
            p.get("Surface") if isinstance(p.get("Surface"), str) else None,
            br if isinstance(br, bool) else None,
            acc if isinstance(acc, bool) else None)}
    if code == 200:
        return {"code": 200}
    return {"code": code, "message": _text(obj.get("Message"))}


def mode_for(club, distance_yd):
    code = (club or "").upper()
    if code == "PT":
        return "putt"
    if distance_yd is not None and distance_yd < SHORT_GAME_MAX_YD:
        return "short"
    if code in WEDGES and distance_yd is None:
        return "short"
    return "full"


def mode_reason(club, distance_yd):
    mode = mode_for(club, distance_yd)
    if not club:
        return "no club -> " + mode
    if distance_yd is None:
        return "%s, no distance -> %s" % (club, mode)
    return "%s at %.1f yd -> %s" % (club, distance_yd, mode)


class ReadyRule:
    """When the simulator is ready for the next shot (spec "Simulator ready"):
    a 201 with BallReady true; on a connection that never sent a BallReady
    key, every 201 (Muni: "next shot set up"); READY_AFTER_S after a 200 when
    no 201 followed. Not ready after a shot is sent or on disconnect.

    accept_while_busy (the dashboard setting "Schlag waehrend der Animation",
    off by default): once this connection sent an AcceptsShots key, ready is
    exactly its last value - true also while the simulator's ball still moves,
    false in its menus - and not ready from a sent shot until the next 201. A
    simulator without the key (Muni, GSPro) keeps the rules above."""

    def __init__(self, ready_after_s=READY_AFTER_S, accept_while_busy=False):
        self.ready_after_s = ready_after_s
        self.accept_while_busy = accept_while_busy
        self.on_disconnect()

    def on_connect(self, now):
        self.on_disconnect()

    def on_201(self, info, now):
        self._t200 = None
        if info.ball_ready is not None:
            self._key_seen = True
            self._ready = bool(info.ball_ready)
        elif not self._key_seen:
            self._ready = True
        if info.accepts_shots is not None:
            self._accepts_seen = True
            self._accepts = bool(info.accepts_shots)

    def on_200(self, now):
        self._t200 = now

    def on_shot_sent(self, now):
        self._ready = False
        self._accepts = False
        self._t200 = None

    def on_disconnect(self):
        self._key_seen = False
        self._ready = False
        self._t200 = None
        self._accepts_seen = False
        self._accepts = False

    def _ball_ready(self, now):
        if self._ready:
            return True
        return self._t200 is not None and now - self._t200 >= self.ready_after_s

    def uses_accepts_shots(self):
        """The setting is on and this connection sent the key: AcceptsShots decides."""
        return bool(self.accept_while_busy and self._accepts_seen)

    def ready(self, now):
        if self.uses_accepts_shots():
            return self._accepts
        return self._ball_ready(now)

    def ready_while_busy(self, now):
        """Ready only through AcceptsShots: the simulator's ball may still move.
        The live service then waits its SEARCH_AFTER_SHOT_S after its own shot."""
        return self.ready(now) and self.uses_accepts_shots() and not self._ball_ready(now)


def write_state(path, connected, info, ready, received_at_iso, pid, ready_while_busy=False):
    """The state file, atomically (tmp + rename); False when it cannot be
    written. Disconnected: mode full, not ready. ready_while_busy: ready only
    through AcceptsShots (ReadyRule.ready_while_busy)."""
    club = info.club if info else None
    dist = info.distance_yd if info else None
    if connected:
        mode, reason = mode_for(club, dist), mode_reason(club, dist)
    else:
        mode, reason = "full", "simulator disconnected -> full"
    state = {"connected": bool(connected), "handed": info.handed if info else None,
             "club": club, "distance_yd": dist, "surface": info.surface if info else None,
             "mode": mode, "mode_reason": reason, "ready": bool(connected and ready),
             "ready_while_busy": bool(connected and ready and ready_while_busy),
             "received_at": received_at_iso, "pid": pid}
    tmp = path + ".tmp"
    try:
        with open(tmp, "w") as fh:
            json.dump(state, fh, indent=2)
            fh.write("\n")
        os.replace(tmp, path)
        return True
    except (OSError, ValueError):
        try:
            os.remove(tmp)
        except OSError:
            pass
        return False


def append_raw_log(path, received, at_iso, cap_bytes=RAW_LOG_CAP_BYTES):
    """One line "<at_iso> <received>" (newlines as spaces); past cap_bytes the
    file becomes <path>.1. A record, never a reason to stop: never raises."""
    try:
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        line = "%s %s\n" % (at_iso, received.replace("\r", " ").replace("\n", " "))
        if os.path.exists(path) and os.path.getsize(path) + len(line) > cap_bytes:
            os.replace(path, path + ".1")
        with open(path, "a") as fh:
            fh.write(line)
    except (OSError, ValueError):
        pass
