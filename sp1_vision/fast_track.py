"""Fast live analysis: the ball tracked through small crops while it flies
(design docs/superpowers/specs/2026-12-01-fast-live-analysis-design.md).

- CropReference / crop_candidates: strobe_event.PositiveReference's two-image
  difference model and frame_analysis.ball_candidates, evaluated in a crop
  only. The 2026-12-01 spike: a whole chip's decode + difference + Hough cost
  ~0.5 s this way against several seconds over whole frames.
"""

import numpy as np

from sp1_vision import ball_pair, frame_analysis, rest_ball, shot_times, strobe_event
from sp1_vision import triangulate

CAP_S = {"putt": 0.60, "short": 0.25, "full": 0.25}       # tracking ends this long after the candidate
START_S = {"putt": 0.15, "short": 0.06, "full": 0.06}     # a ball must have left the rest spot by then
TOP_SPEED_MPS = {"putt": 3.0, "short": 30.0, "full": 30.0}  # how far the seek crops reach
LOST_AFTER = 3              # periods without the ball after MIN_TRACKED accepted periods
MIN_TRACKED = 3
SEEK_MAX_HALF_PX = 300      # seek crops are capped at this half-size
FIT_PERIODS = 4             # the prediction: a line through the rays of the newest periods
ANCHOR_UNTIL = 3            # the rest ball joins that fit while fewer periods are in
STEREO_PERIODS = 2          # ...and the fit reaches back until this many have both cameras
SEED_STEP_S = 0.00025       # launch-instant grid of the seed
SEED_RESIDUAL_M = 0.002     # the seed's rays within this of the path from the rest ball
SEED_KEEP_PERIODS = 3       # a seed waits this many periods for its confirmation
SEED_MAX_PENDING = 8
LEAVE_FRACTION = 0.8        # a seed circle lies this many rest radii off the rest image
GATE_MIN_M = 0.010          # a pair within this of the prediction is the ball (plus the step's share)
GATE_STEP_SHARE = 0.4
RADIUS_TOL = 0.3            # a candidate's radius against the predicted one
BALL_R_M = ball_pair.GOLF_BALL_RADIUS_M


def clip_box(u, v, half, shape):
    """(x0, y0, x1, y1) of the square of half-size `half` round (u, v), clipped
    to an image of shape (rows, cols); None when nothing is left."""
    h, w = shape[:2]
    x0, x1 = int(max(0, np.floor(u - half))), int(min(w, np.ceil(u + half)))
    y0, y1 = int(max(0, np.floor(v - half))), int(min(h, np.ceil(v + half)))
    if x1 <= x0 or y1 <= y0:
        return None
    return x0, y0, x1, y1


class CropReference(object):
    """The still scene as PositiveReference models it (median of the darker
    and of the brighter half of the frames), its difference taken in a box."""

    def __init__(self, frames):
        r = strobe_event.PositiveReference(frames)
        self.a, self.b = r.a, r.b

    def positive(self, img, box):
        """uint8 positive image of the box: img minus the best fit
        ca * a + cb * b over the box, clipped at 0, scaled to 220 at the
        99.9th percentile (at least POSITIVE_MIN_TOP), as
        PositiveReference.positive does over the whole frame."""
        x0, y0, x1, y1 = box
        a = self.a[y0:y1, x0:x1]
        b = self.b[y0:y1, x0:x1]
        f = img[y0:y1, x0:x1].astype(np.float32)
        aa, ab, bb = float((a * a).sum()), float((a * b).sum()), float((b * b).sum())
        inv = np.linalg.pinv(np.array([[aa, ab], [ab, bb]], dtype=np.float64))
        ca, cb = inv @ np.array([float((f * a).sum()), float((f * b).sum())])
        d = np.clip(f - ca * a - cb * b, 0, None)
        top = max(float(np.percentile(d, 99.9)), strobe_event.POSITIVE_MIN_TOP)
        return np.clip(d * (220.0 / top), 0, 255).astype(np.uint8)


def crop_candidates(ref, img, box, low, high):
    """frame_analysis.ball_candidates on the box's positive image, in
    full-frame pixels [(u, v, r)]; [] for a box narrower than a ball."""
    if box is None:
        return []
    x0, y0, x1, y1 = box
    if x1 - x0 < 2 * low or y1 - y0 < 2 * low:
        return []
    pos = ref.positive(img, box)
    return [(u + x0, v + y0, r) for u, v, r in frame_analysis.ball_candidates(pos, low, high)]


# ---- the stereo tracker -------------------------------------------------------

def _project(rig, cam, xyz):
    return rest_ball._project(rig, cam, np.asarray(xyz, float))[0]


def _radius_px(rig, cam, xyz):
    return rest_ball._expected_radius(rig, np.asarray(xyz, float))[cam]


def _focal(rig, cam):
    return float((rig.k1 if cam == 1 else rig.k2)[0, 0])


def _ray(rig, cam, uv):
    """(origin, unit direction) in camera 1's frame of a distorted pixel."""
    import cv2
    K, d = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
    p = cv2.undistortPoints(np.array([[uv]], dtype=np.float64), np.asarray(K, float),
                            np.asarray(d, float)).reshape(2)
    direction = np.array([p[0], p[1], 1.0])
    direction /= np.linalg.norm(direction)
    if cam == 1:
        return np.zeros(3), direction
    r = np.asarray(rig.r, float)
    origin = -r.T @ np.asarray(rig.t_m, float).reshape(3)
    return origin, r.T @ direction


class Tracker(object):
    """Which circle in each camera is the ball, period by period (design
    "The stereo tracker").

    Seeking: crops round the rest ball as far as the mode's top speed
    reaches; a candidate pair is the ball when it triangulates in the flight
    volume, both radii match its range, it lies at least a ball radius from
    the rest ball and within reach. The two images of a period are not
    simultaneous (offset trigger), so seeding widens the reprojection gate by
    the motion the top speed allows between the two flash instants.

    Tracking: a line through the newest FIT_POINTS points (a single point:
    the line from the rest ball) predicts the ball at each camera's own
    instant; crops follow it, the cam2 circle is shifted by the predicted
    motion between the two instants before triangulating, and a pair must lie
    within the gate of the prediction and no nearer the rest ball than the
    last point. A circle in one camera alone is taken when no pair passes
    and it lies on the projected prediction (its point: the ray's point
    nearest the prediction).

    Ends: LOST_AFTER periods without the ball once tracking, both
    predictions outside the images, CAP_S after the candidate, or still
    seeking at START_S. The verdict: a track with at least
    strobe_spin.MIN_TRACK_OBS images, else no shot.
    """

    def __init__(self, rig, rest_xyz, info, mode, t_cand):
        self.rig, self.info = rig, info
        self.mode = mode if mode in CAP_S else "full"
        self.t_cand = float(t_cand)
        self.per = (info["period_us"] * 1e-6 if info and info.get("period_us")
                    else shot_times.DEFAULT_PERIOD_S)
        self.rest = np.asarray(rest_xyz, float).reshape(3)
        self.state = "seeking"
        self.points = []            # (t, xyz, both cameras)
        self.rays = []              # (k, t, origin, direction) of the accepted circles
        self._line = None
        self.t_launch = None
        self.pending = []           # seed hypotheses awaiting confirmation
        self._rest_uv = {cam: _project(rig, cam, self.rest) for cam in (1, 2)}
        self._rest_r = {cam: _radius_px(rig, cam, self.rest) for cam in (1, 2)}
        self.circles = []           # (cam, k, t, (u, v, r))
        self.periods_tracked = 0
        self.misses = 0
        self.verdict = None
        self.ended_by = None
        self.last_k = None

    # -- geometry ------------------------------------------------------------
    def t_of(self, k, cam):
        return shot_times.frame_time_s(k, cam, self.info, self.per)

    def _fit_line(self):
        """(a, b, tm): the line a + b (t - tm) through the accepted rays of
        the newest FIT_PERIODS periods, each ray at its own camera's instant
        (least squares across the rays); the rest ball at the solved launch
        instant joins as a point while fewer than ANCHOR_UNTIL periods are
        in."""
        # newest periods first, until FIT_PERIODS are in and at least
        # STEREO_PERIODS of them have both cameras: rays of one camera alone
        # leave the line free in depth (it ran towards the camera, 2026-12-01)
        both = {}
        for kk, t, o, d in self.rays:
            both.setdefault(kk, 0)
            both[kk] += 1
        periods, n_both = [], 0
        for kk in sorted(both, reverse=True):
            if len(periods) >= FIT_PERIODS and n_both >= STEREO_PERIODS:
                break
            periods.append(kk)
            n_both += both[kk] >= 2
        rays = [r for r in self.rays if r[0] in periods]
        tm = float(np.mean([r[1] for r in rays]))
        rows, rhs = [], []
        for _, t, o, d in rays:
            P = np.eye(3) - np.outer(d, d)
            rows.append(np.hstack([P, (t - tm) * P]))
            rhs.append(P @ o)
        if len(periods) < ANCHOR_UNTIL:
            rows.append(np.hstack([np.eye(3), (self.t_launch - tm) * np.eye(3)]))
            rhs.append(self.rest)
        sol = np.linalg.lstsq(np.vstack(rows), np.hstack(rhs), rcond=None)[0]
        return sol[:3], sol[3:], tm

    def predict(self, t):
        """Predicted centre at t (camera 1's frame), None while seeking."""
        if not self.rays:
            return None
        if self._line is None:
            self._line = self._fit_line()
        a, b, tm = self._line
        return a + b * (t - tm)

    def _step_m(self, t):
        return float(np.linalg.norm(self._line_velocity()) * self.per)

    def _line_velocity(self):
        self.predict(0.0)
        return self._line[1]

    def _add_ray(self, k, cam, t, c):
        o, d = _ray(self.rig, cam, c[:2])
        self.rays.append((k, t, o, d))
        self._line = None

    def _anchored_seed(self, c1, c2, t1, t2):
        """(residual_m, X1, v, t_launch) of the path from the rest ball
        through the two rays: p(t) = rest + v (t - t_launch); for each launch
        instant on a grid up to a period before the candidate, v by least
        squares across both rays; the instant with the smallest residual."""
        o1, d1 = _ray(self.rig, 1, c1[:2])
        o2, d2 = _ray(self.rig, 2, c2[:2])
        P1 = np.eye(3) - np.outer(d1, d1)
        P2 = np.eye(3) - np.outer(d2, d2)
        best = None
        # a slow putt's spot goes late: the launch may lie up to the start
        # window before the candidate
        lo = self.t_cand - self.per - min(START_S[self.mode], 0.1)
        step = max(SEED_STEP_S, (t1 - lo) / 60.0)
        for tl in np.arange(lo, t1 - 0.0002, step):
            A = np.vstack([(t1 - tl) * P1, (t2 - tl) * P2])
            b = np.hstack([P1 @ (o1 - self.rest), P2 @ (o2 - self.rest)])
            v = np.linalg.lstsq(A, b, rcond=None)[0]
            res = float(np.sqrt(np.mean((A @ v - b) ** 2)))
            if best is None or res < best[0]:
                best = (res, self.rest + v * (t1 - tl), v, float(tl))
        return best

    def _reach_m(self, t):
        return TOP_SPEED_MPS[self.mode] * max(0.0, t - self.t_cand + self.per) + BALL_R_M

    def _gate_m(self, t):
        return GATE_MIN_M + GATE_STEP_SHARE * self._step_m(t) * (1 + self.misses)

    # -- crops ---------------------------------------------------------------
    def boxes(self, k):
        """{cam: (x0, y0, x1, y1) or None}: where period k's ball can be."""
        out = {}
        for cam in (1, 2):
            t = self.t_of(k, cam)
            if self.state == "seeking":
                uv = _project(self.rig, cam, self.rest)
                r = _radius_px(self.rig, cam, self.rest)
                half = min(SEEK_MAX_HALF_PX, 2 * r + _focal(self.rig, cam) * self._reach_m(t)
                           / float(np.linalg.norm(self.rest)))
            else:
                p = self.predict(t)
                if p[2] <= 0.05:
                    out[cam] = None
                    continue
                uv = _project(self.rig, cam, p)
                r = _radius_px(self.rig, cam, p)
                half = 2.5 * r + _focal(self.rig, cam) * self._gate_m(t) / float(np.linalg.norm(p))
            out[cam] = clip_box(uv[0], uv[1], half, (800, 1280))
        return out

    # -- one period -------------------------------------------------------------
    def _pair_ok(self, xyz, c1, c2, uv2, reproj_gate):
        if xyz[2] <= 0 or not ball_pair._in_measurement_volume(xyz, in_flight=True):
            return False
        e1, e2 = triangulate.reprojection_error(self.rig, xyz, c1[:2], uv2)
        if max(e1, e2) > reproj_gate:
            return False
        if abs(c1[2] / c2[2] - 1.0) > ball_pair.MAX_RADIUS_RATIO_ERROR:
            return False
        return ball_pair._radius_error(self.rig, xyz, c1[2], c2[2]) <= ball_pair.MAX_RADIUS_ERROR

    def _triangulate(self, c1, uv2):
        try:
            return np.asarray(triangulate.triangulate_point(self.rig, c1[:2], uv2), float)
        except triangulate.TriangulationError:
            return None

    def _seek(self, k, c1s, c2s):
        """A seed is a path from the rest ball through one period's pair; it
        counts once the next period's pair confirms it (a crescent-shaped
        difference of a ball that has barely moved gives circles that fit a
        path on their own, 2026-12-01 slow putt), and then both periods'
        circles are accepted."""
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        confirmed = self._confirm(k, c1s, c2s)
        if confirmed is not None:
            h, xyz, c1, c2 = confirmed
            self.t_launch = h["tl"]
            self.points.append((h["t1"], h["x1"], True))
            self.points.append((t1, xyz, True))
            out = [(1, h["k"], h["t1"], h["c1"]), (2, h["k"], h["t2"], h["c2"]),
                   (1, k, t1, c1), (2, k, t2, c2)]
            for cam, kk, t, c in out:
                self._add_ray(kk, cam, t, c)
            self.state = "tracking"
            self.pending = []
            return out
        self.pending = [h for h in self.pending if k - h["k"] < SEED_KEEP_PERIODS]
        self.pending.extend(self._hypotheses(k, c1s, c2s))
        self.pending = sorted(self.pending, key=lambda h: h["score"])[:SEED_MAX_PENDING]
        return []

    def _confirm(self, k, c1s, c2s):
        """(hypothesis, xyz, c1, c2) of the pending seed this period's pair
        confirms best, or None."""
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        best = None
        for h in self.pending:
            if h["k"] >= k:
                continue
            p1 = self.rest + h["v"] * (t1 - h["tl"])
            p2 = self.rest + h["v"] * (t2 - h["tl"])
            if p1[2] <= 0.05:
                continue
            gate = GATE_MIN_M + GATE_STEP_SHARE * float(np.linalg.norm(h["v"])) * self.per * (k - h["k"])
            ok1 = [c for c in c1s if self._near(1, c, p1, gate) is not None]
            ok2 = [c for c in c2s if self._near(2, c, p2, gate) is not None]
            shift = _project(self.rig, 2, p1) - _project(self.rig, 2, p2)
            for c1 in ok1:
                for c2 in ok2:
                    uv2 = (c2[0] + shift[0], c2[1] + shift[1])
                    xyz = self._triangulate(c1, uv2)
                    if xyz is None or not self._pair_ok(xyz, c1, c2, uv2,
                                                        2 * ball_pair.MAX_REPROJECTION_PX):
                        continue
                    miss = float(np.linalg.norm(xyz - p1))
                    if miss > gate:
                        continue
                    if float(np.linalg.norm(xyz - self.rest)) < float(np.linalg.norm(h["x1"] - self.rest)):
                        continue
                    if best is None or miss < best[0]:
                        best = (miss, h, xyz, c1, c2)
        return None if best is None else best[1:]

    def _near(self, cam, c, p, gate_m):
        """Pixel distance of circle c from point p projected, None outside
        0.6 r plus the gate or off p's radius by more than RADIUS_TOL."""
        uv = _project(self.rig, cam, p)
        r = _radius_px(self.rig, cam, p)
        if abs(c[2] / r - 1.0) > RADIUS_TOL:
            return None
        gate_px = 0.6 * r + _focal(self.rig, cam) * gate_m / float(np.linalg.norm(p))
        d = float(np.hypot(c[0] - uv[0], c[1] - uv[1]))
        return d if d <= gate_px else None

    def _left_spot(self, cam, c):
        """True when circle c lies at least LEAVE_FRACTION of the rest ball's
        radius from its image: the depth of a seed is free, its image offset
        in each camera is not."""
        uv = self._rest_uv[cam]
        return float(np.hypot(c[0] - uv[0], c[1] - uv[1])) >= LEAVE_FRACTION * self._rest_r[cam]

    def _hypotheses(self, k, c1s, c2s):
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        out = []
        c1s = [c for c in c1s if self._left_spot(1, c)]
        c2s = [c for c in c2s if self._left_spot(2, c)]
        for c1 in c1s:
            for c2 in c2s:
                if abs(c1[2] / c2[2] - 1.0) > ball_pair.MAX_RADIUS_RATIO_ERROR:
                    continue
                res, x1, v, tl = self._anchored_seed(c1, c2, t1, t2)
                if res > SEED_RESIDUAL_M or x1[2] <= 0:
                    continue
                if not ball_pair._in_measurement_volume(x1, in_flight=True):
                    continue
                d = float(np.linalg.norm(x1 - self.rest))
                if d < BALL_R_M or d > self._reach_m(t1):
                    continue
                if float(np.linalg.norm(v)) > TOP_SPEED_MPS[self.mode]:
                    continue
                size = ball_pair._radius_error(self.rig, x1, c1[2], c2[2])
                if size > ball_pair.MAX_RADIUS_ERROR:
                    continue
                out.append({"k": k, "t1": t1, "t2": t2, "c1": c1, "c2": c2, "x1": x1, "v": v,
                            "tl": tl, "score": res / SEED_RESIDUAL_M + size / ball_pair.MAX_RADIUS_ERROR})
        return out

    def _on_prediction(self, cam, c, t):
        """Pixel distance of circle c from the prediction at t, None outside
        the gate or off the predicted radius."""
        p = self.predict(t)
        if p[2] <= 0.05:
            return None
        uv = _project(self.rig, cam, p)
        r = _radius_px(self.rig, cam, p)
        if abs(c[2] / r - 1.0) > RADIUS_TOL:
            return None
        gate_px = 0.6 * r + _focal(self.rig, cam) * self._gate_m(t) / float(np.linalg.norm(p))
        d = float(np.hypot(c[0] - uv[0], c[1] - uv[1]))
        return d if d <= gate_px else None

    def _track(self, k, c1s, c2s):
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        p1, p2 = self.predict(t1), self.predict(t2)
        last_d = float(np.linalg.norm(self.points[-1][1] - self.rest))
        gate = self._gate_m(t1)
        shift = _project(self.rig, 2, p1) - _project(self.rig, 2, p2)
        ok1 = [c for c in c1s if self._on_prediction(1, c, t1) is not None]
        ok2 = [c for c in c2s if self._on_prediction(2, c, t2) is not None]
        best = None
        for c1 in ok1:
            for c2 in ok2:
                uv2 = (c2[0] + shift[0], c2[1] + shift[1])
                xyz = self._triangulate(c1, uv2)
                if xyz is None or not self._pair_ok(xyz, c1, c2, uv2,
                                                    2 * ball_pair.MAX_REPROJECTION_PX):
                    continue
                miss = float(np.linalg.norm(xyz - p1))
                if miss > gate or float(np.linalg.norm(xyz - self.rest)) < last_d - 0.005:
                    continue
                if best is None or miss < best[0]:
                    best = (miss, xyz, c1, c2)
        if best is not None:
            self.points.append((t1, best[1], True))
            self._add_ray(k, 1, t1, best[2])
            self._add_ray(k, 2, t2, best[3])
            return [(1, k, t1, best[2]), (2, k, t2, best[3])]
        for cam, cs, t, p in ((1, ok1, t1, p1), (2, ok2, t2, p2)):
            if not cs:
                continue
            c = min(cs, key=lambda c: self._on_prediction(cam, c, t))
            o, d = _ray(self.rig, cam, c[:2])
            self.points.append((t, o + float((p - o) @ d) * d, False))
            self._add_ray(k, cam, t, c)
            return [(cam, k, t, c)]
        return []

    def update(self, k, cands):
        """Accept period k's ball circles from cands = {cam: [(u, v, r)] or
        None}; returns them as [(cam, k, t, (u, v, r))] (also in .circles)."""
        if self.state == "done":
            return []
        self.last_k = k
        if self.t_of(k, 1) < self.t_cand - 0.002:
            return []           # before the spot went: the ball still lies there
        c1s, c2s = list(cands.get(1) or []), list(cands.get(2) or [])
        acc = self._seek(k, c1s, c2s) if self.state == "seeking" else self._track(k, c1s, c2s)
        self.circles.extend(acc)
        if acc:
            self.periods_tracked += 1
            self.misses = 0
        elif self.state == "tracking":
            self.misses += 1
        self._check_end(k)
        return acc

    def _check_end(self, k):
        since = self.t_of(k, 1) - self.t_cand
        if self.state == "seeking":
            if since >= START_S[self.mode] - 1e-9:
                self._finish("start window")
            return
        if self.misses >= LOST_AFTER:
            self._finish("lost")
        elif since >= CAP_S[self.mode] - 1e-9:
            self._finish("cap")
        elif all(self._outside(cam, self.t_of(k + 1, cam)) for cam in (1, 2)):
            self._finish("left the image")

    def _outside(self, cam, t):
        p = self.predict(t)
        if p[2] <= 0.05:
            return True
        u, v = _project(self.rig, cam, p)
        r = _radius_px(self.rig, cam, p)
        return not (-r <= u < 1280 + r and -r <= v < 800 + r)

    def stop(self, why):
        """End now (the frames ran out); no effect once done."""
        if self.state != "done":
            self._finish(why)

    def _finish(self, why):
        from sp1_vision import strobe_spin
        self.state = "done"
        self.ended_by = why
        if not self.points:
            self.verdict = ("no shot", "no ball left the rest spot")
        elif len(self.circles) < strobe_spin.MIN_TRACK_OBS:
            self.verdict = ("no shot", "lost before %d images" % strobe_spin.MIN_TRACK_OBS)
        else:
            self.verdict = ("track", list(self.circles))
