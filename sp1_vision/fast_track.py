"""Fast live analysis: the ball tracked through small crops while it flies
(design docs/superpowers/specs/2026-12-01-fast-live-analysis-design.md).

- CropReference / crop_candidates: strobe_event.PositiveReference's two-image
  difference model and frame_analysis.ball_candidates, evaluated in a crop
  only. The 2026-12-01 spike: a whole chip's decode + difference + Hough cost
  ~0.5 s this way against several seconds over whole frames.
"""

import numpy as np

from sp1_vision import ball_pair, ball_track, frame_analysis, native_lib, rest_ball, shot_times, strobe_event
from sp1_vision import triangulate

CAP_S = {"putt": 0.30, "short": 0.25, "full": 0.25}       # tracking ends this long after the candidate
# (putt 0.6 -> 0.3 s 2026-12-02: putts judged within 0.02 m/s under 1 m/s; 1.5 s median latency)
CAP_FAST_PUTT_S = 0.50      # ...but a putt still faster than FAST_PUTT_MPS at its cap runs on to this
FAST_PUTT_MPS = 0.75        # (owner 2026-12-02: 0.2 s longer at most; a 1 m/s putt is ~0.8 at 0.3 s,
                            # and 1.26 m/s read over 0.31 s was 2.8 % off the reference's 0.41 s)
START_S = {"putt": 0.15, "short": 0.06, "full": 0.06}     # a ball must have left the rest spot by then
TOP_SPEED_MPS = {"putt": 12.0, "short": 30.0, "full": 30.0}  # how far the seek crops reach
# (putt 3.0 -> 8.0 2026-12-04: two hard putts live never seeded; 8 m/s ~ a 30 m putt on stimp 10.5;
# 8.0 -> 12.0 2026-12-06: a putt confirmed at 8.35 m/s was refused - long uphill putts, owner)
LOST_AFTER = 3              # periods without the ball after MIN_TRACKED accepted periods
MIN_TRACKED = 3
SEEK_MAX_HALF_PX = {"putt": 700, "short": 300, "full": 300}  # seek crops are capped at this half-size
# (putt 300 -> 700 2026-12-06: at 300 a putt above ~6 m/s had one period in the crop after leaving
# the spot and a seed needs two; 7.3 m/s putt 210300 was lost that way)
SEEK_FIT_HALF_PX = 300      # a wider seek crop takes its positive image's fit and scale from this
# box round the rest ball (2026-12-06 A/B: fitted over the whole 700 px crop, feet and putter moved
# the scale and the circles of ordinary putts 3-6 px; 3 putts lost, 2 directions off by 2-5 deg)
NOISE_CIRCLES = 40          # more circles than this in one crop: the scene changed, the tracker
                            # ends (real shots <= 13 on 23 chips and putts; a foot or club gave
                            # 49 then 100+ and 14.6 s of Hough and pairs, 2026-12-02)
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
RADIUS_TOL = 0.2            # a candidate's radius against the predicted one: a ball's own
                            # circle varies ~+-12 %, the marks inside it give 28-33 px for
                            # ~42 (2026-11-29 chips)
RADIUS_WEIGHT = 2.0         # choosing among candidates: pixel distance / r + this x radius error
ACROSS_GATE_M = ball_track.ACROSS_TOL_M   # the gate once the path is established (4 mm)
PAIR_GATE_FACTOR = 2.5      # a pair's 3D miss may be this times the gate (depth is stereo's weak axis)
SEED_SIZE_TOL = 0.35        # seed circles within this of the rest ball's radius
HOUGH_TOL_R = 0.15          # Hough centre error allowed on top of the established gate
EDGE_MARGIN_R = 0.5         # circles reaching nearer the border than this x r stay out of the prediction
BALL_R_M = ball_pair.GOLF_BALL_RADIUS_M
LEAVE_M = 0.5 * BALL_R_M    # ...and the confirmed seed this far from the rest ball in space
BACKFILL_FROM_M = 0.25 * BALL_R_M  # earlier periods are searched while the ball is this far out
PUTT_SEED_MAX_SLOPE_DEG = 15.0  # a putt's seed path rises or falls at most this against the floor:
                            # 19 live putt seeds of 2026-12-04/05 -2.9..+2.7 deg; the putter head
                            # leaving the spot a period before the ball rose at 70 deg and lost
                            # putt 015311 (2026-12-05)


CLEAR_MARGIN = 1.1          # CropReference.clear_ball: the rest disc out to this x r (1.3 was worse)
CLEAR_RING = (1.25, 1.6)    # ...filled with the median of this ring


SCENE_CHANGED = "scene changed"


def scene_changed(ended_by):
    """True when a tracker ended on NOISE_CIRCLES: the ball was picked up or
    put down, the rest ball must be searched anew."""
    return (ended_by or "").startswith(SCENE_CHANGED)


def max_cap_s(mode):
    """The longest a tracker in this mode may run after its candidate (the
    frame window and the stall watchdog)."""
    cap = CAP_S.get(mode, CAP_S["full"])
    return max(cap, CAP_FAST_PUTT_S) if mode == "putt" else cap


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
        self._ii = None

    def __getstate__(self):
        # the integral images are rebuilt where they are used: a Prep
        # crosses from a worker, 24 MB of them per camera need not
        return {"a": self.a, "b": self.b, "_ii": None}

    def _integrals(self):
        """Box sums of a*a, a*b, b*b in O(1) per crop (integral images)."""
        if self._ii is None:
            import cv2
            self._ii = [cv2.integral(x.astype(np.float64)) for x in
                        (self.a * self.a, self.a * self.b, self.b * self.b)]
        return self._ii

    def _box_sum(self, ii, box):
        x0, y0, x1, y1 = box
        return float(ii[y1, x1] - ii[y0, x1] - ii[y1, x0] + ii[y0, x0])

    def clear_ball(self, uv, r):
        """Take the resting ball out of the reference: inside CLEAR_MARGIN x
        r round its image (uv, r px) both halves become the median of the
        ring CLEAR_RING x r round it.

        Why (2026-12-02): with the rest ball in the reference, a ball still
        overlapping its rest image differs as a crescent; on real frames of
        three slow 27c putts the best Hough circle lay 5-12 px off in 21 of
        the overlapping images (1-4 px once clear), the source of seeds at
        4-5 m/s for a 0.46 m/s putt. Cleared, 7 were left. The ball's own
        spot is then mat behind it, close to the ring's level."""
        h, w = self.a.shape
        x0, x1 = max(0, int(uv[0] - CLEAR_RING[1] * r) - 1), min(w, int(uv[0] + CLEAR_RING[1] * r) + 2)
        y0, y1 = max(0, int(uv[1] - CLEAR_RING[1] * r) - 1), min(h, int(uv[1] + CLEAR_RING[1] * r) + 2)
        if x1 <= x0 or y1 <= y0:
            return
        yy, xx = np.mgrid[y0:y1, x0:x1]
        d = np.hypot(xx - uv[0], yy - uv[1])
        inside = d <= CLEAR_MARGIN * r
        ring = (d >= CLEAR_RING[0] * r) & (d <= CLEAR_RING[1] * r)
        if not ring.any():
            return
        for name in ("a", "b"):
            x = getattr(self, name).copy()
            sub = x[y0:y1, x0:x1]
            sub[inside] = np.median(sub[ring])
            setattr(self, name, x)
        self._ii = None

    def positive(self, img, box, fit_box=None):
        """uint8 positive image of the box: img minus the best fit
        ca * a + cb * b over the box, clipped at 0, scaled to 220 at the
        99.9th percentile (at least POSITIVE_MIN_TOP), as
        PositiveReference.positive does over the whole frame (the
        percentile from every second pixel in both directions - it only
        sets the scale).

        fit_box (inside box): the fit and the scale are those of fit_box
        instead, so fit_box's pixels are positive(img, fit_box)'s and what
        else lies in the box (feet, the putter) does not move them."""
        if fit_box is None:
            ca, cb = self._fit(img, box)
            return self._scaled(img, box, ca, cb)[0]
        ca, cb = self._fit(img, fit_box)
        top = self._scaled(img, fit_box, ca, cb)[1]
        return self._scaled(img, box, ca, cb, top)[0]

    def _fit(self, img, box):
        x0, y0, x1, y1 = box
        a = self.a[y0:y1, x0:x1]
        b = self.b[y0:y1, x0:x1]
        f = img[y0:y1, x0:x1].astype(np.float32)
        aa, ab, bb = (self._box_sum(ii, box) for ii in self._integrals())
        inv = np.linalg.pinv(np.array([[aa, ab], [ab, bb]], dtype=np.float64))
        fr = f.ravel()
        ca, cb = inv @ np.array([float(fr @ a.ravel()), float(fr @ b.ravel())])
        return ca, cb

    def _scaled(self, img, box, ca, cb, top=None):
        """(uint8 positive image of the box with fit ca, cb, top used): the
        box's own percentile when top is None."""
        x0, y0, x1, y1 = box
        a = self.a[y0:y1, x0:x1]
        b = self.b[y0:y1, x0:x1]
        f8 = img[y0:y1, x0:x1]
        got = native_lib.positive_ex(f8, a, b, ca, cb, strobe_event.POSITIVE_MIN_TOP,
                                     0.0 if top is None else top)
        if got is not None:
            return got
        return _scaled_positive(f8.astype(np.float32), a, b, ca, cb, top, with_top=True)


def _scaled_positive(f, a, b, ca, cb, top=None, with_top=False):
    """f - (ca a + cb b) clipped at 0, scaled to 220 at the 99.9th percentile
    of every second pixel (at least POSITIVE_MIN_TOP) or at top when given,
    uint8 (with with_top: (image, top used)). native_lib's positive /
    positive_ex is this, compiled and bit for bit (2026-12-05: it was 60 %
    of a crop on the Jetson)."""
    d = f - np.float32(ca) * a
    d -= np.float32(cb) * b
    np.maximum(d, 0, out=d)
    if top is None:
        top = max(float(np.percentile(d[::2, ::2], 99.9)) if d.size else 0.0,
                  strobe_event.POSITIVE_MIN_TOP)
    d *= np.float32(220.0 / top)
    np.minimum(d, 255, out=d)
    out = d.astype(np.uint8)
    return (out, top) if with_top else out


def crop_candidates(ref, img, box, low, high, fit_box=None):
    """frame_analysis.ball_candidates on the box's positive image, in
    full-frame pixels [(u, v, r)]; [] for a box narrower than a ball.
    fit_box: the positive image's fit and scale from that box
    (CropReference.positive; Tracker.fit_boxes)."""
    if box is None:
        return []
    x0, y0, x1, y1 = box
    if x1 - x0 < 2 * low or y1 - y0 < 2 * low:
        return []
    pos = ref.positive(img, box, fit_box)
    return [(u + x0, v + y0, r) for u, v, r in frame_analysis.ball_candidates(pos, low, high)]


# ---- the stereo tracker -------------------------------------------------------

def _project(rig, cam, xyz):
    return rest_ball._project(rig, cam, np.asarray(xyz, float))[0]


def _radius_px(rig, cam, xyz):
    return rest_ball._expected_radius(rig, np.asarray(xyz, float))[cam]


def _inside(c, shape=(800, 1280), margin=1.0):
    """The whole disc of circle c lies in the image."""
    u, v, r = c
    return (u - r >= margin and v - r >= margin and u + r <= shape[1] - 1 - margin
            and v + r <= shape[0] - 1 - margin)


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
    predictions outside the images, CAP_S after the candidate (a putt
    still faster than FAST_PUTT_MPS: CAP_FAST_PUTT_S), NOISE_CIRCLES
    exceeded in a crop, or still seeking at START_S. The verdict: a track with at least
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
        self.edge_rays = []         # ...those near the image border (not in the prediction)
        self._line = None
        self.t_launch = None
        self.pending = []           # seed hypotheses awaiting confirmation
        self.seen = {}              # k -> (t1, t2, c1s, c2s) while seeking: the backfill
        self._rest_uv = {cam: _project(rig, cam, self.rest) for cam in (1, 2)}
        self._rest_r = {cam: _radius_px(rig, cam, self.rest) for cam in (1, 2)}
        self.up = ball_track.Floor.default().up
        self.n_periods = self.n_stereo = 0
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
        self.n_periods = len(periods)
        self.n_stereo = n_both
        tm = float(np.mean([r[1] for r in rays]))
        best = None
        # with gravity (a flight) and without (rolling): the better fit
        # predicts; a straight line misses a chip's curve by ~3 mm a period
        # ahead, too much for the tracking gate
        for g in (ball_track.G_MPS2, 0.0):
            rows, rhs = [], []
            for _, t, o, d in rays:
                P = np.eye(3) - np.outer(d, d)
                rows.append(np.hstack([P, (t - tm) * P]))
                rhs.append(P @ (o + 0.5 * g * self.up * (t - tm) ** 2))
            if len(periods) < ANCHOR_UNTIL:
                tau = self.t_launch - tm
                rows.append(np.hstack([np.eye(3), tau * np.eye(3)]))
                rhs.append(self.rest + 0.5 * g * self.up * tau ** 2)
            A, b = np.vstack(rows), np.hstack(rhs)
            sol = np.linalg.lstsq(A, b, rcond=None)[0]
            res = float(np.sum((A @ sol - b) ** 2))
            if best is None or res < best[0] - 1e-12:
                best = (res, sol, g)
        _, sol, g = best
        return sol[:3], sol[3:], tm, g

    def predict(self, t):
        """Predicted centre at t (camera 1's frame), None while seeking."""
        if not self.rays and self.edge_rays and self.state != "seeking":
            self.rays, self.edge_rays = self.edge_rays, []      # nothing better
        if not self.rays:
            return None
        if self._line is None:
            self._line = self._fit_line()
        a, b, tm, g = self._line
        tau = t - tm
        return a + b * tau - 0.5 * g * self.up * tau * tau

    def established(self):
        """The path is fixed by the rays alone: enough periods, two in
        stereo; the tight across gate applies from then on."""
        if not self.rays:
            return False
        self.predict(0.0)
        return self.n_periods >= ANCHOR_UNTIL and self.n_stereo >= STEREO_PERIODS

    def _step_m(self, t):
        return float(np.linalg.norm(self._line_velocity()) * self.per)

    def _line_velocity(self):
        self.predict(0.0)
        return self._line[1]

    def _add_ray(self, k, cam, t, c):
        o, d = _ray(self.rig, cam, c[:2])
        if _inside(c, margin=EDGE_MARGIN_R * c[2]):
            self.rays.append((k, t, o, d))
        else:
            # near the border a Hough centre sits up to ~12 px off: accepted
            # (the cone fit corrects it) but kept out of the prediction, where
            # it dragged the tracker off a chip near the image edge
            self.edge_rays.append((k, t, o, d))
        self._line = None

    def set_ray(self, k, cam, origin, direction):
        """The cone-centre ray of an accepted circle (the caller fits it at
        once, fast_analysis.cone_ray) replaces the Hough ray in the
        prediction: near the image edge Hough centres sit 8-14 px off the
        projected centre and dragged the prediction away (2026-12-02); the
        cone centre does not, so it counts even there."""
        o = np.asarray(origin, float).reshape(3)
        d = np.asarray(direction, float).reshape(3)
        for lst in (self.rays, self.edge_rays):
            for i, r in enumerate(lst):
                if r[0] == k and self._ray_cam(r) == cam:
                    del lst[i]
                    self.rays.append((k, r[1], o, d))
                    self._line = None
                    return True
        return False

    def _ray_cam(self, r):
        return 1 if float(np.linalg.norm(r[2])) < 1e-9 else 2

    def _anchored_seed(self, c1, c2, t1, t2):
        """(residual_m, X1, v, t_launch) of the path from the rest ball
        through one period's two rays (see _anchored)."""
        rays = [_ray(self.rig, 1, c1[:2]) + (t1,), _ray(self.rig, 2, c2[:2]) + (t2,)]
        res, v, tl = self._anchored(rays)
        return res, self.rest + v * (t1 - tl), v, tl

    def _anchored(self, rays):
        """(residual_m, v, t_launch) of the path p(t) = rest + v (t -
        t_launch) through rays [(origin, direction, t)]: for each launch
        instant on a grid up to a period (plus a slow putt's start window)
        before the candidate, v by least squares across the rays, all
        instants at once; the instant with the smallest rms residual."""
        t_first = min(r[2] for r in rays)
        lo = self.t_cand - self.per - min(START_S[self.mode], 0.1)
        step = max(SEED_STEP_S, (t_first - lo) / 60.0)
        tls = np.arange(lo, t_first - 0.0002, step)
        if len(tls) == 0:
            return float("inf"), np.zeros(3), float(lo)
        ata = np.zeros((len(tls), 3, 3))
        atb = np.zeros((len(tls), 3))
        parts = []
        for o, d, t in rays:
            P = np.eye(3) - np.outer(d, d)
            q = P @ (o - self.rest)
            sv = t - tls
            # normal equations (P is idempotent)
            ata += sv[:, None, None] ** 2 * P
            atb += sv[:, None] * q
            parts.append((P, q, sv))
        v = np.linalg.solve(ata + 1e-12 * np.eye(3), atb[:, :, None])[:, :, 0]
        ss = np.zeros(len(tls))
        for P, q, sv in parts:
            r = sv[:, None] * (v @ P.T) - q
            ss += np.sum(r * r, axis=1)
        res = np.sqrt(ss / (3.0 * len(rays)))
        i = int(np.argmin(res))
        return float(res[i]), v[i], float(tls[i])

    def _reach_m(self, t):
        return TOP_SPEED_MPS[self.mode] * max(0.0, t - self.t_cand + self.per) + BALL_R_M

    def _gate_m(self, t):
        """How far from the prediction the ball may be: loose until the path
        is established, then ACROSS_GATE_M (associate's ACROSS_TOL_M) plus a
        share of the step for every period missed."""
        if self.established():
            return ACROSS_GATE_M + GATE_STEP_SHARE * self._step_m(t) * self.misses
        return GATE_MIN_M + GATE_STEP_SHARE * self._step_m(t) * (1 + self.misses)

    # -- crops ---------------------------------------------------------------
    def boxes(self, k):
        """{cam: (x0, y0, x1, y1) or None}: where period k's ball can be.
        A seek box wider than SEEK_FIT_HALF_PX gets its fit box (see
        fit_boxes) beside it."""
        out = {}
        self._fit = {}
        for cam in (1, 2):
            t = self.t_of(k, cam)
            if self.state == "seeking":
                uv = _project(self.rig, cam, self.rest)
                r = _radius_px(self.rig, cam, self.rest)
                half = min(SEEK_MAX_HALF_PX[self.mode], 2 * r + _focal(self.rig, cam) * self._reach_m(t)
                           / float(np.linalg.norm(self.rest)))
                if half > SEEK_FIT_HALF_PX:
                    self._fit[cam] = clip_box(uv[0], uv[1], SEEK_FIT_HALF_PX, (800, 1280))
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

    def fit_boxes(self):
        """{cam: box or None} for the last boxes() call: the box round the
        rest ball a wide seek box takes its positive image's fit and scale
        from (crop_candidates' fit_box)."""
        return {cam: getattr(self, "_fit", {}).get(cam) for cam in (1, 2)}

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
            return self._backfill(h["k"]) + out
        self.pending = [h for h in self.pending if k - h["k"] < SEED_KEEP_PERIODS]
        self.pending.extend(self._hypotheses(k, c1s, c2s))
        self.pending = sorted(self.pending, key=lambda h: h["score"])[:SEED_MAX_PENDING]
        return []

    def _backfill(self, k_seed):
        """The periods before the seed, newest first, on the confirmed path:
        each camera's best circle on the prediction (the loose gate - the
        path is not established yet), while the predicted ball lies at
        least BACKFILL_FROM_M from the rest ball. A seed waits for 0.8 r of
        image offset (~17 mm of roll for a putt); without these periods the
        path missed the rest ball by more than CHORD_MAX_MISS_M and the putt
        direction switched from the chord to the velocity (2026-11-29
        putts, degrees apart). Returns the circles, also as rays."""
        out = []
        for kk in sorted((kk for kk in self.seen if kk < k_seed), reverse=True):
            t1, t2, c1s, c2s = self.seen[kk]
            got = False
            for cam, cs, t in ((1, c1s, t1), (2, c2s, t2)):
                if t <= self.t_launch:
                    # before the launch the path runs on behind the rest
                    # ball, and with the rest disc cleared out of the
                    # references the ball still lying there is a whole disc
                    # the loose gate takes (2026-12-02 chips: 6 of 14 failed)
                    continue
                p = self.predict(t)
                if float(np.linalg.norm(p - self.rest)) < BACKFILL_FROM_M:
                    continue
                scored = [(self._on_prediction(cam, c, t), c) for c in cs]
                scored = [x for x in scored if x[0] is not None]
                if not scored:
                    continue
                c = min(scored, key=lambda x: x[0])[1]
                self._add_ray(kk, cam, t, c)
                out.append((cam, kk, t, c))
                got = True
            if not got:
                break
        self.seen = {}
        return sorted(out, key=lambda a: (a[1], a[0]))

    def _confirm(self, k, c1s, c2s):
        """(hypothesis, xyz, c1, c2) of the pending seed this period's pair
        confirms best, or None. Confirmed: the path from the rest ball fits
        both periods' four rays together (one period's two rays fix the
        speed badly - the cameras look from nearly one direction, only the
        1 ms between them gives the scale: a 2026-11-29 chip seeded at
        8.5 m/s for ~4.5), the ball moved on, and the new pair's size
        matches its range."""
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        c1s = [c for c in c1s if self._left_spot(1, c) and self._seed_size(1, c)]
        c2s = [c for c in c2s if self._left_spot(2, c) and self._seed_size(2, c)]
        new1 = [_ray(self.rig, 1, c[:2]) + (t1,) for c in c1s]
        new2 = [_ray(self.rig, 2, c[:2]) + (t2,) for c in c2s]
        best = None
        for h in self.pending:
            if h["k"] >= k:
                continue
            old = [_ray(self.rig, 1, h["c1"][:2]) + (h["t1"],),
                   _ray(self.rig, 2, h["c2"][:2]) + (h["t2"],)]
            for i1, c1 in enumerate(c1s):
                for i2, c2 in enumerate(c2s):
                    if abs(c1[2] / c2[2] - 1.0) > ball_pair.MAX_RADIUS_RATIO_ERROR:
                        continue
                    res, v, tl = self._anchored(old + [new1[i1], new2[i2]])
                    if res > SEED_RESIDUAL_M or float(np.linalg.norm(v)) > TOP_SPEED_MPS[self.mode]:
                        continue
                    if self._too_steep(v):
                        continue
                    xyz = self.rest + v * (t1 - tl)
                    if xyz[2] <= 0 or not ball_pair._in_measurement_volume(xyz, in_flight=True):
                        continue
                    x_old = self.rest + v * (h["t1"] - tl)
                    if float(np.linalg.norm(x_old - self.rest)) < LEAVE_M:
                        continue        # the seed period: the ball had not left the spot yet
                    if float(np.linalg.norm(xyz - self.rest)) <= float(np.linalg.norm(x_old - self.rest)):
                        continue
                    if ball_pair._radius_error(self.rig, xyz, c1[2], c2[2]) > ball_pair.MAX_RADIUS_ERROR:
                        continue
                    if best is None or res < best[0]:
                        best = (res, dict(h, tl=tl, x1=self.rest + v * (h["t1"] - tl)), xyz, c1, c2)
        return None if best is None else best[1:]

    def _too_steep(self, d):
        """True in putt mode when direction d leaves the floor by more than
        PUTT_SEED_MAX_SLOPE_DEG: a putt rolls, a rising putter head does not."""
        if self.mode != "putt":
            return False
        n = float(np.linalg.norm(d))
        return n > 0.0 and abs(float(d @ self.up)) > n * np.sin(np.radians(PUTT_SEED_MAX_SLOPE_DEG))

    def _left_spot(self, cam, c):
        """True when circle c lies at least LEAVE_FRACTION of the rest ball's
        radius from its image: the depth of a seed is free, its image offset
        in each camera is not."""
        uv = self._rest_uv[cam]
        return float(np.hypot(c[0] - uv[0], c[1] - uv[1])) >= LEAVE_FRACTION * self._rest_r[cam]

    def _seed_size(self, cam, c):
        """A seed circle near the rest ball's size (the marks give small
        circles; each pair costs a launch-instant search)."""
        return abs(c[2] / self._rest_r[cam] - 1.0) <= SEED_SIZE_TOL

    def _hypotheses(self, k, c1s, c2s):
        t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
        out = []
        c1s = [c for c in c1s if self._left_spot(1, c) and self._seed_size(1, c)]
        c2s = [c for c in c2s if self._left_spot(2, c) and self._seed_size(2, c)]
        for c1 in c1s:
            for c2 in c2s:
                if abs(c1[2] / c2[2] - 1.0) > ball_pair.MAX_RADIUS_RATIO_ERROR:
                    continue
                res, x1, v, tl = self._anchored_seed(c1, c2, t1, t2)
                if res > SEED_RESIDUAL_M or x1[2] <= 0:
                    continue
                if not ball_pair._in_measurement_volume(x1, in_flight=True):
                    continue
                # one period fixes the distance badly (2026-12-01: 26 mm for
                # 17.7); the image offset guards here, the confirmation's
                # four-ray fit checks the distance in space
                if float(np.linalg.norm(x1 - self.rest)) > self._reach_m(t1):
                    continue
                if float(np.linalg.norm(v)) > TOP_SPEED_MPS[self.mode]:
                    continue
                if self._too_steep(x1 - self.rest):
                    continue
                size = ball_pair._radius_error(self.rig, x1, c1[2], c2[2])
                if size > ball_pair.MAX_RADIUS_ERROR:
                    continue
                out.append({"k": k, "t1": t1, "t2": t2, "c1": c1, "c2": c2, "x1": x1, "v": v,
                            "tl": tl, "score": res / SEED_RESIDUAL_M + size / ball_pair.MAX_RADIUS_ERROR})
        return out

    def _on_prediction(self, cam, c, t):
        """A score (pixel distance / radius + RADIUS_WEIGHT x radius error)
        of circle c against the prediction at t; None outside the gate or
        off the predicted radius by more than RADIUS_TOL."""
        p = self.predict(t)
        if p[2] <= 0.05:
            return None
        uv = _project(self.rig, cam, p)
        r = _radius_px(self.rig, cam, p)
        if abs(c[2] / r - 1.0) > RADIUS_TOL:
            return None
        # Hough centres sit a few pixels off the projected centre (more near
        # the image edge): HOUGH_TOL_R of the radius on top of the gate
        loose = HOUGH_TOL_R * r if self.established() else 0.6 * r
        gate_px = loose + _focal(self.rig, cam) * self._gate_m(t) / float(np.linalg.norm(p))
        d = float(np.hypot(c[0] - uv[0], c[1] - uv[1]))
        if d > gate_px:
            return None
        # the score picks among the candidates on the path: the marks'
        # circles lie near the centre too, only their size tells them apart
        return d / r + RADIUS_WEIGHT * abs(c[2] / r - 1.0)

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
                if float(np.linalg.norm(xyz - self.rest)) < last_d - 0.005:
                    continue
                # once established each camera is gated across its own ray
                # (_on_prediction) and depth is stereo's weak axis (5 px of
                # disparity = 13 mm): no 3D gate; before, the 3D miss decides
                if not self.established() and miss > max(gate * PAIR_GATE_FACTOR, GATE_MIN_M):
                    continue
                score = (self._on_prediction(1, c1, t1) + self._on_prediction(2, c2, t2)
                         if self.established() else miss)
                if best is None or score < best[0]:
                    best = (score, xyz, c1, c2)
        if best is not None:
            self.points.append((t1, best[1], True))
            self._add_ray(k, 1, t1, best[2])
            self._add_ray(k, 2, t2, best[3])
            return [(1, k, t1, best[2]), (2, k, t2, best[3])]
        # no stereo pair: each camera's circle on the projected prediction
        out = []
        for cam, cs, t, p in ((1, ok1, t1, p1), (2, ok2, t2, p2)):
            if not cs:
                continue
            c = min(cs, key=lambda c: self._on_prediction(cam, c, t))
            o, d = _ray(self.rig, cam, c[:2])
            self.points.append((t, o + float((p - o) @ d) * d, False))
            out.append((cam, k, t, c))
        for cam, kk, t, c in out:
            self._add_ray(kk, cam, t, c)
        return out

    def update(self, k, cands):
        """Accept period k's ball circles from cands = {cam: [(u, v, r)] or
        None}; returns them as [(cam, k, t, (u, v, r))] (also in .circles)."""
        if self.state == "done":
            return []
        self.last_k = k
        # a ball cut by the image border gives a wrong centre
        c1s = [c for c in (cands.get(1) or []) if _inside(c)]
        c2s = [c for c in (cands.get(2) or []) if _inside(c)]
        if self.state == "seeking":
            # kept for the backfill once a seed is confirmed
            self.seen[k] = (self.t_of(k, 1), self.t_of(k, 2), c1s, c2s)
        if self.t_of(k, 1) < self.t_cand - 0.5 * self.per:
            return []           # before the spot went (arrival jitter: half a period)
        n_most = max(len(cands.get(1) or []), len(cands.get(2) or []))
        if n_most > NOISE_CIRCLES:
            self._finish("%s (%d circles in a crop)" % (SCENE_CHANGED, n_most))
            return []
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
        elif since >= self._cap_s() - 1e-9:
            self._finish("cap")
        elif all(self._outside(cam, self.t_of(k + 1, cam)) for cam in (1, 2)):
            self._finish("left the image")

    def _cap_s(self):
        cap = CAP_S[self.mode]
        if self.mode == "putt" and float(np.linalg.norm(self._line_velocity())) > FAST_PUTT_MPS:
            return CAP_FAST_PUTT_S
        return cap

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
            self.verdict = ("no shot", why if scene_changed(why)
                            else "no ball left the rest spot")
        elif len(self.circles) < strobe_spin.MIN_TRACK_OBS:
            self.verdict = ("no shot", "lost before %d images" % strobe_spin.MIN_TRACK_OBS)
        else:
            self.verdict = ("track", list(self.circles))
