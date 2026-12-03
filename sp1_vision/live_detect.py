"""Ball ready and the impact, live (live shots design 2026-11-30).

The same tests strobe_event applies offline, as objects that take one sample
or one frame at a time, so the live service and the offline tools cannot
drift apart: strobe_event.find_rest_balls is built on rest_sample, and
find_impacts on ImpactWatch.

- RestWatch: the rest ball once the newest still_samples samples (one stereo
  pair each, strobe_event.rest_sample, REST_STEP_S apart offline) hold an
  object at one spot, ambiguous samples resolved as strobe_event.resolve_rest
  does (the object lying still).
- ImpactWatch: from the rest ball's look in a first frame, every later cam1
  frame; the impact is when the spot went (presence below GONE_FRACTION of
  the rest value, or the look no longer correlating above LOOK_GONE) and
  stayed gone for GONE_HOLD_S.
"""

from sp1_vision import strobe_event as se


# After a candidate where nothing left the spot, the spot still "gone" this
# long: the ball was nudged or moved, search the rest anew (live_shots and
# live_replay alike; final review C1 2026-12-03 - live had no such rule and a
# ball nudged 1 cm at address left the service ready and blind, while
# RestWatch still saw an object there and never reported the rest lost).
REARM_S = 1.0


class RestWatch:
    def __init__(self, still_samples=se.REST_STILL_SAMPLES):
        self.still_samples = still_samples
        self.samples = []

    def reset(self):
        self.samples = []

    def add(self, t, objects, ambiguous):
        """One sample [(t, objects, ambiguous)] in time order -> the rest ball
        (the newest sample's resolved object) or None."""
        self.samples.append((t, list(objects), bool(ambiguous)))
        del self.samples[:-2 * self.still_samples]
        resolved = dict(se.resolve_rest(self.samples))
        tail = self.samples[-self.still_samples:]
        if len(tail) < self.still_samples or any(s[0] not in resolved for s in tail):
            return None
        newest = resolved[tail[-1][0]]
        if all(se._same_spot(newest, resolved[s[0]]) for s in tail):
            return newest
        return None


class ImpactWatch:
    def __init__(self, ball, first_buf):
        self.u, self.v = ball.uv1
        self.r = ball.radius1_px
        self.base, self.look0 = se.ball_view(first_buf, self.u, self.v, self.r)
        if self.base <= 10:
            raise ValueError("rest ball too dim")
        self.gone_since = None

    def still_there(self, buf):
        """True when the rest spot shows the rest ball in this frame (presence
        and look above the gone thresholds): at the end of the flight window
        that is a nudged or covered ball, not a shot (final review I7)."""
        p, look = se.ball_view(buf, self.u, self.v, self.r)
        return p >= se.GONE_FRACTION * self.base and float(look @ self.look0) >= se.LOOK_GONE

    def gone(self, buf):
        """True when the rest spot does not show the rest ball in this frame
        (presence below GONE_FRACTION of the rest value, or the look below
        LOOK_GONE): the per-frame test feed counts; the fast live analysis
        starts tracking on the first gone frame."""
        p, look = se.ball_view(buf, self.u, self.v, self.r)
        return p < se.GONE_FRACTION * self.base or float(look @ self.look0) < se.LOOK_GONE

    def feed(self, t, buf):
        """The impact time (when the spot went) once it has been gone for
        GONE_HOLD_S, else None."""
        if self.gone(buf):
            if self.gone_since is None:
                self.gone_since = t
            if t - self.gone_since >= se.GONE_HOLD_S:
                return self.gone_since
        else:
            self.gone_since = None
        return None
