"""The shot mode taken from the simulator's player information.

The process holding the simulator connection - sp4_gspro/sim_link.py since
the live shots design (2026-11-30), pitrac_lm's shot_mode.cpp before -
writes /tmp/jetson_lm_shot_mode.json on every Code 201 and when the
simulator connection drops (sim_link adds `ready` and `surface`); this module only
reads it and applies the fallback: no file, a disconnected simulator or a
file that cannot be read all mean "full" (docs/superpowers/specs/
2026-11-29-shot-mode-design.md). It does not re-apply the rule to a
connected state - the writer did.
"""

import datetime
import json
import os

DEFAULT_PATH = "/tmp/jetson_lm_shot_mode.json"
MODES = ("putt", "short", "full")
NO_INFO = "keine Info vom Simulator -> Vollschwung"
_KEYS = ("connected", "handed", "club", "distance_yd", "surface", "mode", "mode_reason", "ready",
         "ready_while_busy", "received_at")
PROC_ROOT = "/proc"
DEAD_WRITER = "Simulator-Verbindung läuft nicht mehr -> Vollschwung"


def _age_s(received_at, now):
    try:
        t = datetime.datetime.strptime(received_at, "%Y-%m-%dT%H:%M:%SZ").replace(
            tzinfo=datetime.timezone.utc)
    except (TypeError, ValueError):
        return None
    return round((now - t).total_seconds(), 1)


def _writer_gone(state, proc_root):
    """True when the file names its writer's pid and proc_root shows that
    process is gone (final review I1: pitrac_lm killed while connected). No
    proc_root (Windows) or no pid: not checked."""
    pid = state.get("pid")
    if not isinstance(pid, int) or not os.path.isdir(proc_root):
        return False
    return not os.path.exists(os.path.join(proc_root, str(pid)))


def read_shot_mode(path=DEFAULT_PATH, now=None, proc_root=PROC_ROOT):
    """The state file's keys plus age_s and source ("simulator",
    "disconnected", "none", "unreadable"); mode "full" unless a connected
    simulator gave another of MODES and the writer is still running."""
    now = now or datetime.datetime.now(datetime.timezone.utc)
    out = dict((k, None) for k in _KEYS)
    out.update(age_s=None, ready=False, ready_while_busy=False)
    try:
        with open(path) as fh:
            state = json.load(fh)
    except FileNotFoundError:
        out.update(connected=False, mode="full", mode_reason=NO_INFO, source="none")
        return out
    except (OSError, ValueError):
        out.update(connected=False, mode="full", source="unreadable",
                   mode_reason="Datei unlesbar -> Vollschwung")
        return out
    if not isinstance(state, dict) or state.get("mode") not in MODES:
        out.update(connected=False, mode="full", source="unreadable",
                   mode_reason="Datei unlesbar -> Vollschwung")
        return out
    out.update((k, state.get(k)) for k in _KEYS)
    out["age_s"] = _age_s(state.get("received_at"), now)
    if not state.get("connected"):
        out.update(mode="full", source="disconnected", mode_reason=NO_INFO)
    elif _writer_gone(state, proc_root):
        out.update(connected=False, mode="full", source="disconnected", mode_reason=DEAD_WRITER)
    else:
        out["source"] = "simulator"
    out["ready"] = out["source"] == "simulator" and state.get("ready") is True
    # ready only through the simulator's AcceptsShots ("Schlag waehrend der Animation"):
    # its ball may still move, so the live service keeps its pause after its own shot
    out["ready_while_busy"] = out["ready"] and state.get("ready_while_busy") is True
    return out
