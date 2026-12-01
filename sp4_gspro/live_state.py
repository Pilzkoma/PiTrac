"""The live service's state for the dashboard (live shots design 2026-11-30).

sp1_vision/live_shots.py writes /tmp/jetson_lm_live.json: state (offline /
idle / armed / ready / analysing), mode, cameras_held, last_shot, pid. Read
with a fallback: no file, an unreadable one or a writer that is gone (its pid
missing from /proc) is "offline" with the cameras free.
"""

import json
import os

LIVE_STATE_PATH = "/tmp/jetson_lm_live.json"
PROC_ROOT = "/proc"
CAMERAS_BUSY = "Kameras belegt – Live-Betrieb läuft"
OFFLINE = {"state": "offline", "mode": None, "cameras_held": False, "last_shot": None}


def read_live_state(path=None, proc_root=PROC_ROOT):
    path = path or LIVE_STATE_PATH
    try:
        with open(path) as fh:
            st = json.load(fh)
    except (OSError, ValueError):
        return dict(OFFLINE)
    if not isinstance(st, dict) or not st.get("state"):
        return dict(OFFLINE)
    pid = st.get("pid")
    if isinstance(pid, int) and os.path.isdir(proc_root) \
            and not os.path.exists(os.path.join(proc_root, str(pid))):
        return dict(OFFLINE, last_shot=st.get("last_shot"))
    out = dict(OFFLINE)
    out.update(st)
    return out


def cameras_busy():
    """True while the live service holds the cameras."""
    return bool(read_live_state().get("cameras_held"))
