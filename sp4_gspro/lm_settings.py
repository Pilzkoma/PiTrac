"""The launch monitor's own settings, switched on the dashboard (stdlib only).

One small JSON file, ~/.jetsonlm/settings.json, written by the dashboard
(dashboard.py, POST /api/settings) and read by sim_link once a second, so a
switch takes effect without a restart. A missing, unreadable or partly
unknown file means the defaults: everything as before the setting existed.

shots_during_animation (docs/superpowers/specs/2026-12-05-shots-during-animation-design.md):
arm on the simulator's "AcceptsShots" (Golfinator since 2026-12-05) instead of
waiting for "BallReady", so a new shot may interrupt the ball still flying or
rolling in the simulator - like GSPro. Off by default.
"""

import json
import os

DEFAULT_PATH = os.path.join(os.path.expanduser("~"), ".jetsonlm", "settings.json")
DEFAULTS = {"shots_during_animation": False}


def read_settings(path=DEFAULT_PATH):
    """DEFAULTS overlaid with the file's known keys of the right type; never raises."""
    out = dict(DEFAULTS)
    try:
        with open(path) as fh:
            data = json.load(fh)
    except (OSError, ValueError):
        return out
    if not isinstance(data, dict):
        return out
    for key, default in DEFAULTS.items():
        if isinstance(data.get(key), type(default)):
            out[key] = data[key]
    return out


def write_settings(changes, path=DEFAULT_PATH):
    """Merge the known keys of changes (right type only) into the file, atomically
    (tmp + rename). -> (the settings now in force, error text or None)."""
    current = read_settings(path)
    for key, default in DEFAULTS.items():
        if key in changes:
            if not isinstance(changes[key], type(default)):
                return current, "%s must be %s" % (key, type(default).__name__)
            current[key] = changes[key]
    tmp = path + ".tmp"
    try:
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        with open(tmp, "w") as fh:
            json.dump(current, fh, indent=2)
            fh.write("\n")
        os.replace(tmp, path)
    except OSError as e:
        try:
            os.remove(tmp)
        except OSError:
            pass
        return read_settings(path), "not written: %s" % e
    return current, None
