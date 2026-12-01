"""The live analysis of one shot (live shots design 2026-11-30, "Fast
analysis"): strobe_spin's method - association over cone rays, flight /
rolling model, launch from the rest ball, spin over corroborated poses, the
part-4 constants frozen - on a short window after the impact.

The window is LIVE_FLIGHT_S of the shot mode after the impact instead of
strobe_event.FLIGHT_S (0.6 s): a chip leaves the IR beam after ~0.1 s, and
every frame costs analysis time. Rolling balls get longer (the slide/roll
switch and the free-of-plane fit need periods). The acceptance
(live_replay --compare) judges against strobe_spin's full window; a mode that
misses it gets a longer window, never a looser tolerance.
"""

import time

from sp1_vision import strobe_spin

LIVE_FLIGHT_S = {"putt": 0.60, "short": 0.25, "full": 0.25}


def flight_s(mode):
    return LIVE_FLIGHT_S.get(mode, LIVE_FLIGHT_S["full"])


def analyse_window(rig, mmap, floor, info, got, t_imp, rest_xyz, rest_refined, mode, pool=None):
    """strobe_spin.analyse_shot on the live window of the impact at t_imp
    (recording time, as find_impacts / ImpactWatch report it). got =
    {1: [(t, jpeg)], 2: [...]} in arrival time. Adds timing {stage: s},
    grid_base_s, t_impact_recording_s and mode to the result."""
    t0 = time.monotonic()
    window = strobe_spin.shot_window(got, info, t_imp, flight_s=flight_s(mode))
    t1 = time.monotonic()
    if window is None:
        return {"status": "no track: no cam1 frames in the flight window", "track": None,
                "launch": None, "components": None, "mode": mode,
                "t_impact_recording_s": t_imp, "timing": {"window": t1 - t0, "analyse": 0.0}}
    res = strobe_spin.analyse_shot(rig, mmap, window["frames"], window["grid"], info, rest_xyz,
                                   t_imp - window["base"], floor, rest_refined=rest_refined)
    res["timing"] = {"window": t1 - t0, "analyse": time.monotonic() - t1}
    res["grid_base_s"] = window["base"]
    res["t_impact_recording_s"] = t_imp
    res["mode"] = mode
    return res
