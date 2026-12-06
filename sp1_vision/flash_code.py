"""Flash code: gap bands per club group and the irregular gap train.

In full-swing mode the strobe fires a repeating train of short flashes with
irregular gaps, so the ball copies in one frame can be matched to their
flashes from the ratios of their spacings.  Pure standard library.
"""

import math
import random

# gap range in ms (flash start to flash start) per club group
GAP_BANDS_MS = {
    "driver": (0.8, 1.2),
    "irons": (1.0, 1.6),
    "wedges": (1.4, 1.7),
    "throw": (4.4, 6.6),
}

WINDOW = 4            # gaps per identifying window (5 consecutive copies)
MAX_GAPS = 64         # firmware MAX_INTERVALS
MIN_CYCLE_MS = 40.0   # at least 2 x the longest flight in view
LEVEL_STEP = 1.10     # neighbouring gap levels differ by at least 10 %
_TRIES = 20000


def club_group(club):
    """Gap band name for a club code: woods/hybrids driver, I<n> irons,
    anything else (wedges, putter, unknown, empty) wedges."""
    c = str(club or "").strip().upper()
    if c == "DR" or c.startswith(("W", "H")):
        return "driver"
    if len(c) == 2 and c[0] == "I" and c[1].isdigit():
        return "irons"
    return "wedges"


def windows_distinct(gaps, w=WINDOW, tol=0.03):
    """True when no two cyclic windows of w consecutive gaps look alike.

    Each window is divided by its own sum (scale free).  tol is RELATIVE: two
    windows clash when every normalised component differs by less than
    tol times that component (abs(a - b) < tol * max(a, b)).
    """
    n = len(gaps)
    wins = []
    for i in range(n):
        win = [gaps[(i + k) % n] for k in range(w)]
        s = sum(win)
        wins.append([x / s for x in win])
    for i in range(n):
        for j in range(i + 1, n):
            if all(abs(a - b) < tol * max(a, b) for a, b in zip(wins[i], wins[j])):
                return False
    return True


def merge_detectable(band_ms):
    """A merged gap (a missed flash) is longer than any single gap."""
    return band_ms[1] < 2 * band_ms[0]


def _levels(band_ms):
    lo, hi = band_ms
    levels = []
    x = lo
    while x <= hi + 1e-9:
        levels.append(x)
        x *= LEVEL_STEP
    if hi / levels[-1] >= LEVEL_STEP - 1e-9:
        levels.append(hi)
    return levels


def make_code(band_ms, seed=0):
    """Gap lengths in ms for one band: a seeded random search over level
    sequences, accepted when the windows are distinct.  Deterministic per
    seed; ValueError when nothing is found within a bounded number of tries."""
    levels = _levels(band_ms)
    rng = random.Random(seed)
    n_min = int(math.ceil(MIN_CYCLE_MS / max(levels))) + 1
    for _ in range(_TRIES):
        n = rng.randint(n_min, MAX_GAPS)
        gaps = [levels[rng.randrange(len(levels))] for _ in range(n)]
        if sum(gaps) >= MIN_CYCLE_MS and windows_distinct(gaps):
            return gaps
    raise ValueError("no valid flash code found for band %r" % (band_ms,))
