"""Which flash pattern a shot mode gets, its Teensy lines, and its record.

Pure module (no serial, no camera); strobe_shot and the live service import it,
so it must not import strobe_shot.

  putt   both cameras on the same edge, one flash in both exposures (SEQ sync)
  short  cam2 edged 1 ms after cam1, one flash each (SEQ offset)
  full   free-running train of 30 us flashes with an irregular, per-club-group
         gap code (flash_code), long exposure; offline only until
         FULL_TRAIN_LIVE is switched on
  throw  the same train with the slow gap band, for throws across the view

Pattern.group is None for putt/short and for throw (throw is told apart by
its name: key() is (name, group)).
"""

from sp1_vision import flash_code, trigger_seq
from sp1_vision.calibration_capture import FIXED_GAIN

FULL_TRAIN_LIVE = False     # read at call time by pattern_for(live=True)
PULSE_FULL_US = 30
EXPOSURE_TRIGGER = 5        # exposure units (100 us) in trigger mode: 0.5 ms
EXPOSURE_FULL = 80          # 8 ms free-running
TRAIN_BAUD = 33333          # ON_BITS counts 30 us steps
PERIOD_US = 10000


class Pattern(object):
    def __init__(self, name, group, gaps_ms, trigger, exposure_units):
        self.name = name
        self.group = group
        self.gaps_ms = gaps_ms
        self.trigger = trigger
        self.exposure_units = exposure_units

    def key(self):
        """Equal keys mean no re-arm is needed."""
        return (self.name, self.group)

    def __repr__(self):
        return "Pattern(%s, %s)" % (self.name, self.group)


def _train(name, group, band):
    return Pattern(name, group, flash_code.make_code(band, seed=0), False, EXPOSURE_FULL)


def throw_pattern():
    return _train("throw", None, flash_code.GAP_BANDS_MS["throw"])


def pattern_for(sim, live=True):
    """Pattern for the simulator's shot-mode state (a missing mode is full)."""
    mode = (sim or {}).get("mode") or "full"
    if mode == "putt":
        return Pattern("putt", None, None, True, EXPOSURE_TRIGGER)
    if mode == "short" or (live and not FULL_TRAIN_LIVE):    # full, and any unknown mode
        return Pattern("short", None, None, True, EXPOSURE_TRIGGER)
    group = flash_code.club_group((sim or {}).get("club"))
    return _train("full", group, flash_code.GAP_BANDS_MS[group])


def teensy_lines(p, period_ms=10.0, max_ms=0):
    """Serial lines (in order) that start the pattern."""
    period_us = int(round(period_ms * 1000))
    if p.trigger:
        sched = trigger_seq.sync_schedule() if p.name == "putt" else trigger_seq.offset_schedule()
        return [trigger_seq.seq_command(sched), "SEQ_RUN,%d,%d" % (period_us, max_ms)]
    offs = ["%.3f" % (g - PULSE_FULL_US / 1000.0) for g in p.gaps_ms]
    return (["PULSES_FAST," + ",".join(offs), "ON_BITS,1", "BAUD,%d" % TRAIN_BAUD,
             "MODE,FAST"] + ["RUN,%d" % max_ms])


def record(p, sim):
    """What trigger.json stores (same keys as strobe_shot.trigger_info for the
    trigger patterns, plus pattern and group)."""
    if not p.trigger:
        return {"pattern": p.name, "group": p.group, "gaps_ms": p.gaps_ms,
                "pulse_us": PULSE_FULL_US, "exposure_units": p.exposure_units,
                "gain": FIXED_GAIN, "shot_mode": sim, "free_running": True}
    off = 0 if p.name == "putt" else trigger_seq.OFFSET_US
    delay = trigger_seq.DELAY_US
    return {"pattern": p.name, "group": None,
            "period_us": PERIOD_US, "delay_us": delay, "pulse_us": trigger_seq.PULSE_US,
            "exposure_units": p.exposure_units, "offset_us": off,
            "cam_edge_us": {"1": 0, "2": off},
            "cam_flash_us": {"1": delay, "2": off + delay},
            "gain": FIXED_GAIN, "shot_mode": sim}
