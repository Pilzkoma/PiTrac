"""The shot mode pitrac_lm takes from the simulator's player information.

pitrac_lm (shot_mode.cpp) writes /tmp/jetson_lm_shot_mode.json on every
GSPro Code 201 and when the simulator connection drops; this module only
reads it and applies the fallback: no file, a disconnected simulator or a
file that cannot be read all mean "full" (docs/superpowers/specs/
2026-11-29-shot-mode-design.md). It does not re-apply the rule to a
connected state - the writer did.
"""

import datetime
import json

DEFAULT_PATH = "/tmp/jetson_lm_shot_mode.json"
MODES = ("putt", "short", "full")
NO_INFO = "keine Info vom Simulator -> Vollschwung"
_KEYS = ("connected", "handed", "club", "distance_yd", "mode", "mode_reason", "received_at")


def _age_s(received_at, now):
    try:
        t = datetime.datetime.strptime(received_at, "%Y-%m-%dT%H:%M:%SZ").replace(
            tzinfo=datetime.timezone.utc)
    except (TypeError, ValueError):
        return None
    return round((now - t).total_seconds(), 1)


def read_shot_mode(path=DEFAULT_PATH, now=None):
    """The state file's keys plus age_s and source ("simulator",
    "disconnected", "none", "unreadable"); mode "full" unless a connected
    simulator gave another of MODES."""
    now = now or datetime.datetime.now(datetime.timezone.utc)
    out = dict((k, None) for k in _KEYS)
    out.update(age_s=None)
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
    else:
        out["source"] = "simulator"
    return out
