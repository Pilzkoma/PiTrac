"""shot_times: every recorded frame on the trigger grid, at its flash centre.

File names of a triggered recording are USB arrival times, which come in
pairs 8 and 12 ms apart, while the trigger edges are exactly one period
apart and each edge gives one frame per camera. The image instant is the
flash, not the arrival: t = k * period + (flash delay + pulse / 2), where k
is the period index. Cam2's offset trigger (trigger.json, 2026-11-21) puts
its flash one offset later in the same period.

period_grid assigns k from cam1's arrival steps rounded to whole periods
(as orientation_check.snap_times); a dropped frame therefore skips a k and
the other camera's frame of that period stays unpaired - no frame is
given its neighbour's time.
"""
import json
import os

from sp1_vision import strobe_event

DEFAULT_PERIOD_S = 0.010
# Pre-2026-11-21 triggered recordings have no trigger.json: both cameras at
# 900 us delay plus 50 us (the brief's default flash instant).
DEFAULT_FLASH_S = (900 + 50) * 1e-6


def load_trigger_info(rec_dir):
    """rec_dir/trigger.json as written by strobe_shot.trigger_info, or None."""
    path = os.path.join(rec_dir, "trigger.json")
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        return json.load(f)


def flash_times_s(info):
    """(f1_s, f2_s): each camera's flash centre within the period."""
    if info is None:
        return (DEFAULT_FLASH_S, DEFAULT_FLASH_S)
    half = info.get("pulse_us", 0) / 2.0
    return tuple((info["cam_flash_us"][c] + half) * 1e-6 for c in ("1", "2"))


def frame_time_s(k, cam, info, period_s=DEFAULT_PERIOD_S):
    """Image instant of the frame of period k in camera cam (1 or 2)."""
    return k * period_s + flash_times_s(info)[cam - 1]


def _snap_steps(ts, period_s):
    ks = [0]
    for a, b in zip(ts[:-1], ts[1:]):
        ks.append(ks[-1] + max(1, int(round((b - a) / period_s))))
    return ks


def _pair(a1, a2, pair_max_dt_s):
    """{i1: i2}: each cam1 frame with the cam2 frame of nearest arrival within
    pair_max_dt_s, nearest pairs first, every frame used once."""
    cands = sorted((abs(x - y), i, j) for i, x in enumerate(a1)
                   for j, y in enumerate(a2) if abs(x - y) <= pair_max_dt_s)
    used1, used2, out = set(), set(), {}
    for _, i, j in cands:
        if i not in used1 and j not in used2:
            used1.add(i)
            used2.add(j)
            out[i] = j
    return out


def period_grid(arrivals1, arrivals2, period_s=DEFAULT_PERIOD_S,
                pair_max_dt_s=strobe_event.PAIR_MAX_DT_S):
    """[(k, i1, i2)] sorted by k; i1 / i2 index the camera's frame list or
    are None where that camera has no frame of period k."""
    a1, a2 = list(arrivals1), list(arrivals2)
    k1 = _snap_steps(a1, period_s) if a1 else []
    pairs = _pair(a1, a2, pair_max_dt_s)
    k2 = {}
    for i, j in pairs.items():
        k2[j] = k1[i]
    anchors = sorted(k2)
    for j in range(len(a2)):
        if j in k2:
            continue
        if anchors:
            n = min(anchors, key=lambda m: abs(m - j))
            k2[j] = k2[n] + int(round((a2[j] - a2[n]) / period_s))
        else:
            k2[j] = _snap_steps(a2, period_s)[j]
    rows = {k1[i]: [k1[i], i, None] for i in range(len(a1))}
    for j, k in k2.items():
        rows.setdefault(k, [k, None, None])[2] = j
    return [tuple(rows[k]) for k in sorted(rows)]
