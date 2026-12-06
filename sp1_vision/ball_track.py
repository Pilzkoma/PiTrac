"""One trajectory fitted to observation rays at their own times.

The two cameras see the ball at different instants (cam2 about 1 ms after
cam1), so there are no simultaneous pairs to triangulate. Instead every
camera ray (origin o, unit direction d, time t) constrains the path p(t):
the component of p(t) - o across d must vanish. Stacking those rows over all
rays gives a linear least-squares problem for a parametric path, in camera
1's frame (X right, Y down, Z forward, metres).

Two models, both linear in their unknowns:
  flight   p(t) = p0 + v tau - 1/2 g up tau^2, g fixed (9.81 m/s^2 along
           -up); unknowns p0, v (6).
  rolling  p(t) = c + B (a + u tau + w tau^2): the ball centre stays in the
           plane parallel to the floor through the rest ball (associate;
           Floor.through) (c a point on it, B two
           in-plane basis vectors); unknowns a, u, w (6), so a putt may
           decelerate and curve.
  rolling, free (free=True): p(t) = p0 + v tau + a tau^2, unknowns 9; the
           fine fit where both cameras see the ball (free_rolling). Owner
           ruling 2026-11-24: the floor under a putt departs 1-2 mm from
           any plane, and pinned to one a flat ray turns that into 3-10 mm
           of depth and 3-6 deg of direction; the two cameras fix the
           depth themselves. One camera alone still needs the plane.
tau = t - t0.

A ray may also carry a monocular range from the ball's apparent size. That
is a weak term along the ray (its scatter is ~20x the across-ray one), added
as a row weighted by SIZE_WEIGHT.
"""
import math

import numpy as np

from sp1_vision import stereo_geometry
from sp1_vision.mark_map import BALL_RADIUS_MM

# frozen 2026-11-24, acceptance 2 (start value kept: chips and putt 3 pass with it)
SIZE_WEIGHT = 0.05
G_MPS2 = 9.81
PITCH_DEG = 1.60
ROLL_DEG = 0.36
CAMERA_HEIGHT_M = 0.1119
BALL_RADIUS_M = BALL_RADIUS_MM / 1000.0


class Floor(object):
    def __init__(self, up, height_m):
        up = np.asarray(up, float).reshape(3)
        self.up = up / np.linalg.norm(up)
        self.height_m = float(height_m)

    @classmethod
    def default(cls):
        th = math.radians(PITCH_DEG)
        ph = math.radians(ROLL_DEG)
        up = np.array([-math.sin(ph), -math.cos(th) * math.cos(ph),
                       math.sin(th) * math.cos(ph)])
        return cls(up, CAMERA_HEIGHT_M)

    def through(self, point):
        """The same floor direction, its rolling plane through point (a ball
        centre at rest): the ball rolls on whatever it lies on."""
        p = np.asarray(point, float).reshape(3)
        return Floor(self.up, BALL_RADIUS_M - float(p @ self.up))

    def roll_plane_point(self):
        """Point of the rolling plane (ball centres) straight below camera 1."""
        return -(self.height_m - BALL_RADIUS_M) * self.up

    def basis(self):
        """Two orthonormal vectors parallel to the floor, (3, 2); computed
        once (read-only - a putt's fits asked for it 42 000 times, 10 s on
        the Jetson, 2026-12-02)."""
        b = getattr(self, "_basis", None)
        if b is None:
            a = np.array([1.0, 0.0, 0.0])
            e1 = a - (a @ self.up) * self.up
            e1 /= np.linalg.norm(e1)
            e2 = np.cross(self.up, e1)
            b = np.stack([e1, e2], axis=1)
            b.setflags(write=False)
            self._basis = b
        return b


class Obs(object):
    """One camera ray at one instant.

    range_m is an APPROXIMATE range from the apparent size (fx R / r, as
    ball_unwrap.centre_from_circle): biased off axis and by the circle
    detector (Hough radii read 10-15 % small), not an exact distance along
    the ray.
    """

    def __init__(self, t, cam, origin, direction, range_m=None, k=None,
                 ref=None):
        self.t = float(t)
        self.cam = cam
        self.origin = np.asarray(origin, float).reshape(3)
        d = np.asarray(direction, float).reshape(3)
        self.direction = d / np.linalg.norm(d)
        self.range_m = None if range_m is None else float(range_m)
        self.k = k
        self.ref = ref


def obs_from_pixel(rig, cam, uv, radius_px, t, k=None, ref=None):
    """Observation from a pixel and a circle radius. The returned range_m is
    fx R / r: an approximate range (see Obs), not the distance along the ray.
    """
    import cv2
    if cam == 1:
        K, dist = rig.k1, rig.d1
        origin = np.zeros(3)
    else:
        K, dist = rig.k2, rig.d2
        origin = stereo_geometry.camera2_centre_in_camera1(rig)
    K = np.asarray(K, float)
    p = cv2.undistortPoints(np.array([[uv]], dtype=np.float64), K,
                            np.asarray(dist, float)).reshape(2)
    d = np.array([p[0], p[1], 1.0])
    d /= np.linalg.norm(d)
    rng = K[0, 0] * BALL_RADIUS_M / float(radius_px)
    if cam != 1:
        d = np.asarray(rig.r, float).T @ d
    return Obs(t, cam, origin, d, range_m=rng, k=k, ref=ref)


def _n_params(model, t_switch, free):
    if free:
        if model != "rolling":
            raise ValueError("only a rolling path can be free of the plane")
        return 9 if t_switch is None else 12
    return 6 if t_switch is None else 8


class Track(object):
    """t_switch (rolling only): the instant sliding gives way to rolling;
    the path then has 8 parameters (fit_rolling), otherwise 6. free (rolling
    only): not pinned to the plane, 9 parameters, 12 with a switch."""

    def __init__(self, model, params, t0, floor, t_switch=None, free=False):
        self.model = model
        self.params = np.asarray(params, float).reshape(-1)
        self.t0 = float(t0)
        self.floor = floor
        self.t_switch = None if t_switch is None else float(t_switch)
        self.free = bool(free)
        if len(self.params) != _n_params(model, self.t_switch, self.free):
            raise ValueError("%d parameters for a %s%s path%s" % (
                len(self.params), "free " if self.free else "", model,
                "" if self.t_switch is None else " with a switch"))

    @property
    def tau_switch(self):
        return None if self.t_switch is None else self.t_switch - self.t0

    def position(self, t):
        return _at(self, float(t) - self.t0)

    def velocity(self, t):
        tau = float(t) - self.t0
        h = 1e-6
        # exact: path is quadratic in tau, central difference is exact
        return (_at(self, tau + h) - _at(self, tau - h)) / (2 * h)


def _at(track, tau):
    return _base(track.model, track.floor, tau, track.free) \
        + _design(track.model, track.floor, tau, track.tau_switch,
                  track.free) @ track.params


def _check(model):
    if model not in ("flight", "rolling"):
        raise ValueError("model must be 'flight' or 'rolling', got %r"
                         % (model,))


def _design(model, floor, tau, tau_switch=None, free=False):
    """(3, 6) matrix M with p = base + M x; (3, 8) for a rolling path with a
    switch: the extra term max(0, tau - tau_switch)^2 changes the in-plane
    acceleration at the switch, position and velocity stay continuous.
    free: the same terms in all three directions, (3, 9) or (3, 12)."""
    _check(model)
    if model == "flight":
        return np.hstack([np.eye(3), tau * np.eye(3)])
    B = np.eye(3) if free else floor.basis()
    cols = [B, tau * B, tau * tau * B]
    if tau_switch is not None:
        cols.append(max(0.0, tau - tau_switch) ** 2 * B)
    return np.hstack(cols)


def _designs(model, floor, taus, tau_switch=None, free=False):
    """(n, 3, P): _design for every tau of an array at once (the same
    matrices; fits build their rows from these instead of one call per
    observation)."""
    _check(model)
    taus = np.asarray(taus, float).reshape(-1)
    n = len(taus)
    if model == "flight":
        D = np.zeros((n, 3, 6))
        D[:, :, :3] = np.eye(3)
        D[:, :, 3:] = taus[:, None, None] * np.eye(3)
        return D
    B = np.eye(3) if free else floor.basis()
    facs = [np.ones(n), taus, taus * taus]
    if tau_switch is not None:
        facs.append(np.maximum(0.0, taus - tau_switch) ** 2)
    return np.concatenate([f[:, None, None] * B[None, :, :] for f in facs], axis=2)


def _bases(model, floor, taus, free=False):
    """(n, 3): _base for every tau of an array at once."""
    _check(model)
    taus = np.asarray(taus, float).reshape(-1)
    if model == "flight":
        return -0.5 * G_MPS2 * floor.up[None, :] * (taus * taus)[:, None]
    point = np.zeros(3) if free else floor.roll_plane_point()
    return np.tile(point, (len(taus), 1))


def _base(model, floor, tau, free=False):
    _check(model)
    if model == "flight":
        return -0.5 * G_MPS2 * floor.up * tau * tau
    return np.zeros(3) if free else floor.roll_plane_point()


def _solve(rows, rhs):
    A = np.vstack(rows)
    if A.shape[0] < A.shape[1]:
        raise ValueError("rank-deficient system: %d rows for %d unknowns"
                         % (A.shape[0], A.shape[1]))
    # lstsq's rank with rcond=None counts the singular values above
    # eps * max(M, N) * s_max - matrix_rank's own tolerance - so one SVD
    # decides both (2026-12-02: the second SVD was a sixth of a putt's fits)
    x, _res, rank, _sv = np.linalg.lstsq(A, np.concatenate(rhs), rcond=None)
    if rank < A.shape[1]:
        raise ValueError("rank-deficient system: %d independent rows for %d "
                         "unknowns" % (rank, A.shape[1]))
    return x


class _ObsArrays(object):
    """An observation list as arrays, built once for the many fits of one
    list (fit_rolling's switch scan, the leave-one-out refits)."""

    def __init__(self, obs):
        obs = list(obs)
        self.n = len(obs)
        self.t = np.array([o.t for o in obs])
        self.cams = [o.cam for o in obs]
        self.dirs = np.array([o.direction for o in obs]).reshape(-1, 3)
        self.origins = np.array([o.origin for o in obs]).reshape(-1, 3)
        self.ranges = np.array([np.nan if o.range_m is None else o.range_m for o in obs])
        self.Pm = np.eye(3)[None, :, :] - self.dirs[:, :, None] * self.dirs[:, None, :]

    def without(self, i):
        out = _ObsArrays.__new__(_ObsArrays)
        keep = np.arange(self.n) != i
        out.n = self.n - 1
        out.t, out.dirs, out.origins = self.t[keep], self.dirs[keep], self.origins[keep]
        out.ranges, out.Pm = self.ranges[keep], self.Pm[keep]
        out.cams = [c for j, c in enumerate(self.cams) if j != i]
        return out

    def size_weight(self):
        return SIZE_WEIGHT if len(set(self.cams)) == 1 else 0.0


def fit_track(obs, model, t0, floor, size_weight=SIZE_WEIGHT, t_switch=None,
              free=False):
    return _fit_arrays(obs if isinstance(obs, _ObsArrays) else _ObsArrays(obs),
                       model, t0, floor, size_weight, t_switch, free)


def _fit_arrays(a, model, t0, floor, size_weight, t_switch, free):
    A, b = _system(a, model, t0, floor, size_weight, t_switch, free)
    return Track(model, _solve([A], [b]), t0, floor, t_switch, free)


def _system(a, model, t0, floor, size_weight, t_switch, free):
    """(A, b) of the least-squares fit: three rows per observation (its
    across projection), then one size row per observation with a range
    when size_weight > 0."""
    _check(model)
    if t_switch is not None and model != "rolling":
        raise ValueError("a switch belongs to the rolling model only")
    _n_params(model, t_switch, free)
    tau_s = None if t_switch is None else t_switch - t0
    if a.n == 0:
        raise ValueError("rank-deficient system: no observations")
    # all observations at once (2026-12-02: one call per observation was
    # most of a putt's 26 s on the Jetson); the same rows as before
    taus = a.t - t0
    D = _designs(model, floor, taus, tau_s, free)               # (n, 3, P)
    base = _bases(model, floor, taus, free)                     # (n, 3)
    rows = [np.einsum("nij,njk->nik", a.Pm, D).reshape(-1, D.shape[2])]
    rhs = [np.einsum("nij,nj->ni", a.Pm, a.origins - base).reshape(-1)]
    if size_weight > 0:
        sized = np.nonzero(~np.isnan(a.ranges))[0]
        if len(sized):
            dM = np.einsum("nj,njk->nk", a.dirs[sized], D[sized])
            rows.append(size_weight * dM)
            rhs.append(size_weight * (np.einsum("nj,nj->n", a.dirs[sized],
                                                a.origins[sized] - base[sized])
                                      + a.ranges[sized]))
    return np.vstack(rows), np.concatenate(rhs)


LOO_LAMBDA_FLOOR = 1e3        # _loo_solve: lambda_min(I - Q_S Q_S^T) counts as 0 below this x M eps


def _rank_tol(m, p, s_max):
    """lstsq's rank threshold with rcond=None: eps * max(M, P) * s_max."""
    return np.finfo(float).eps * max(m, p) * s_max


def _loo_solve(A, b, row_sets):
    """lstsq of A x = b without each row set in row_sets, all from one QR of
    A (2026-12-04: one batched SVD of every full system was most of a slow
    putt's finish). With A = QR, x the full solution and r = b - A x,
    leaving rows S out gives x - R^-1 Q_S^T (I - Q_S Q_S^T)^-1 r_S. Returns
    (X (k, P), full (k,) bool); full is False where the rows left leave the
    system rank-deficient by lstsq's threshold (its smallest singular value
    bounded from below by s_min(A) * sqrt(lambda_min(I - Q_S Q_S^T))); X
    of such a set is meaningless."""
    M, P = A.shape
    X = np.zeros((len(row_sets), P))
    full = np.zeros(len(row_sets), bool)
    sv = np.linalg.svd(A, compute_uv=False)
    if sv[-1] <= _rank_tol(M, P, sv[0]):
        return X, full
    Q, R = np.linalg.qr(A)
    x = np.linalg.solve(R, Q.T @ b)
    r = b - A @ x
    R_inv = np.linalg.inv(R)
    for j, rows in enumerate(row_sets):
        rows = np.asarray(rows, int)
        if M - len(rows) < P:
            continue
        QS = Q[rows]
        G = np.eye(len(rows)) - QS @ QS.T
        lam = float(np.linalg.eigvalsh(G)[0])
        # lam carries rounding of ~M eps: below a margin over that it is 0
        if lam <= LOO_LAMBDA_FLOOR * M * np.finfo(float).eps                 or sv[-1] * np.sqrt(lam) <= _rank_tol(M - len(rows), P, sv[0]):
            continue
        X[j] = x - R_inv @ (QS.T @ np.linalg.solve(G, r[rows]))
        full[j] = True
    return X, full


def _switch_solve(A0, Aqs, b):
    """lstsq of [A0 | Aq] x = b for each Aq in Aqs (k, M, q), x ordered as
    the columns: A0 is shared, so its QR is taken once and each system
    reduces to its q columns projected off A0's span (A0 = Q0 R0; Aq' = Aq -
    Q0 Q0^T Aq, b' = b - Q0 Q0^T b; x_q = lstsq(Aq', b'), x_0 = R0^-1 Q0^T
    (b - Aq x_q)). Returns (X (k, P0 + q), full (k,) bool), full by
    lstsq's threshold against the larger of A0's and Aq''s largest singular
    values; X of a rank-deficient system is meaningless."""
    M, P0 = A0.shape
    k, _, q = Aqs.shape
    P = P0 + q
    X = np.zeros((k, P))
    sv0 = np.linalg.svd(A0, compute_uv=False)
    if sv0[-1] <= _rank_tol(M, P, sv0[0]):
        return X, np.zeros(k, bool)
    Q0, R0 = np.linalg.qr(A0)
    c0 = Q0.T @ b
    b_perp = b - Q0 @ c0
    # matmul, not einsum: numpy 1.17's einsum runs these without BLAS
    T = np.matmul(Q0.T[None], Aqs)                              # Q0^T Aq (k, P0, q)
    Ap = Aqs - np.matmul(Q0[None], T)
    U, s, Vt = np.linalg.svd(Ap, full_matrices=False)          # (k, M, q) - small
    s_max = np.maximum(sv0[0], s[:, 0])
    full = s[:, -1] > np.finfo(float).eps * max(M, P) * s_max
    s_safe = np.where(full[:, None], s, 1.0)
    y = np.matmul(b_perp[None, None, :], U)[:, 0, :] / s_safe  # U^T b' / s (k, q)
    xq = np.matmul(Vt.transpose(0, 2, 1), y[:, :, None])[:, :, 0]
    x0 = np.linalg.solve(R0, (c0[None, :] - np.matmul(T, xq[:, :, None])[:, :, 0]).T).T
    X[:, :P0], X[:, P0:] = x0, xq
    return X, full


def fit_points(times, xyz, model, t0, floor, t_switch=None, free=False):
    _check(model)
    _n_params(model, t_switch, free)
    tau_s = None if t_switch is None else t_switch - t0
    rows, rhs = [], []
    for t, p in zip(times, np.asarray(xyz, float).reshape(-1, 3)):
        tau = float(t) - t0
        rows.append(_design(model, floor, tau, tau_s, free))
        rhs.append(p - _base(model, floor, tau, free))
    return Track(model, _solve(rows, rhs), t0, floor, t_switch, free)


# Owner ruling 2026-11-24: the fine rolling fit is free of the plane when
# both cameras see the ball in at least FREE_MIN_PERIODS periods - three
# instants fix the depth of a path quadratic in time.
FREE_MIN_PERIODS = 3


def free_rolling(obs):
    """True when both cameras have rays in at least FREE_MIN_PERIODS of the
    same periods: their stereo fixes the depth the plane would otherwise."""
    cams = {}
    for o in obs:
        cams.setdefault(_period(o), set()).add(o.cam)
    return sum(1 for c in cams.values() if len(c) >= 2) >= FREE_MIN_PERIODS


SWITCH_STEP_S = 0.0025
MIN_PHASE_PERIODS = 3
# Ruling R33: the two-phase path nests the one-phase one, so any switch lowers
# the residual; it is kept only when F (_switch_f) exceeds SWITCH_F_MIN.
# Conservative on purpose (the 1 % point of F(2, ~90) is ~4.8): the switch is
# the best of a scan, not one fixed in advance, and real ray residuals are
# correlated, not the independent errors the F distribution assumes.
# Synthetic, 25 periods, 0.3 mm noise, 50 seeds: a plain roll F 0.2-4.7; a
# 3.7 -> 2.0 m/s^2 slide F 7.6-45 (kept in 49), 3.5 -> 2.0 F 4.8-37 (45).
SWITCH_F_MIN = 10.0
# F's variance estimate is floored at (1 um)^2: below that the residuals are
# rounding (noise-free synthetic rays) and the ratio means nothing.
SWITCH_VAR_FLOOR_M2 = 1e-12


def _period(o):
    return o.k if o.k is not None else int(math.floor(o.t / PERIOD_S + 0.5))


def _switch_f(rss1, rss2, n_obs, p1, p2):
    """F for the switch's p2 - p1 extra parameters (2 in the plane, 3 free):
    ((RSS1 - RSS2) / (p2 - p1)) / (RSS2 / (n - p2)), RSS the summed squared
    across residuals (as the scan measures them) of the one-phase (1) and
    two-phase (2) path, n two rows per ray (the two components across it),
    p1, p2 their parameters. None when n <= p2."""
    n = 2 * n_obs
    if n <= p2:
        return None
    return ((rss1 - rss2) / float(p2 - p1)) / max(rss2 / (n - p2),
                                                  SWITCH_VAR_FLOOR_M2)


def fit_rolling(obs, t0, floor, size_weight=SIZE_WEIGHT, free=False):
    """The rolling path with its switch from sliding to rolling: every switch
    on a SWITCH_STEP_S grid with at least MIN_PHASE_PERIODS periods of
    observations on each side is fitted, the one with the smallest across
    residuals is the candidate. It is kept only when it lowers the across
    residuals of the one-phase path (same rays, same size weight)
    significantly, F above SWITCH_F_MIN (ruling R33); otherwise, and with
    too few periods for two phases, the one-phase path (t_switch None).

    Why two phases: a struck (or pushed) ball first slides and brakes hard,
    then rolls and brakes less. 2026-11-18 putt 3: ~3.7 m/s^2 for the first
    ~60 ms, ~2 m/s^2 after; one deceleration left those images up to 8 mm
    off and the shot was rejected. The switch is also where the spin can
    first be expected to equal |v| / r. free: the path free of the plane
    (Track.free), the same scan and rule."""
    obs = list(obs)
    first = {}
    for o in sorted(obs, key=lambda o: o.t):
        first.setdefault(_period(o), o.t)
    periods = sorted(first, key=lambda p: first[p])
    best = None
    if len(periods) >= 2 * MIN_PHASE_PERIODS:
        lo = first[periods[MIN_PHASE_PERIODS - 1]]
        hi = first[periods[-MIN_PHASE_PERIODS]]
        best = _switch_scan(_ObsArrays(obs), t0, floor, size_weight, free,
                            np.arange(lo, hi, SWITCH_STEP_S))
    one = fit_track(obs, "rolling", t0, floor, size_weight, free=free)
    if best is None:
        return one
    rss1 = float(np.sum(across_residuals_m(one, obs) ** 2))
    f = _switch_f(rss1, best[0], len(obs), len(one.params), len(best[1].params))
    return best[1] if f is not None and f > SWITCH_F_MIN else one


def _switch_scan(a, t0, floor, size_weight, free, switches):
    """The switch scan in one batched solve (2026-12-02: one lstsq per
    switch was most of a slow putt's finish): (rss, Track) of the switch
    with the smallest across residuals, the first one on a tie, or None.
    Only the switch columns differ between the systems: the term
    max(0, tau - tau_switch)^2 times the basis."""
    if len(switches) == 0:
        return None
    A, b = _system(a, "rolling", t0, floor, size_weight, float(switches[0]), free)
    B = np.eye(3) if free else floor.basis()
    q = B.shape[1]
    taus = a.t - t0
    F = np.maximum(0.0, taus[None, :] - (np.asarray(switches, float) - t0)[:, None]) ** 2
    PB = np.einsum("nij,jk->nik", a.Pm, B)                      # (n, 3, q)
    Aqs = np.zeros((len(switches), A.shape[0], q))
    Aqs[:, :3 * a.n] = (F[:, :, None, None] * PB[None]).reshape(len(switches), 3 * a.n, q)
    sized = np.nonzero(~np.isnan(a.ranges))[0] if size_weight > 0 else np.zeros(0, int)
    if len(sized):
        dB = a.dirs[sized] @ B                                  # (s, q)
        Aqs[:, 3 * a.n:] = size_weight * F[:, sized, None] * dB[None]
    X, full = _switch_solve(A[:, :-q], Aqs, b)
    if not full.any():
        return None
    # positions of every observation under every switch's fit
    D0 = _designs("rolling", floor, taus, None, free)          # (n, 3, P - q)
    base = _bases("rolling", floor, taus, free)
    n_s = len(switches)
    pos = base[None] + (D0.reshape(-1, D0.shape[2]) @ X[:, :-q].T).T.reshape(n_s, a.n, 3) \
        + F[:, :, None] * (X[:, -q:] @ B.T)[:, None, :]
    r = pos - a.origins[None]
    across = r - np.sum(r * a.dirs[None], axis=2)[:, :, None] * a.dirs[None]
    rss = np.sum(across ** 2, axis=(1, 2))
    rss = np.where(full, rss, np.inf)
    j = int(np.argmin(rss))
    return float(rss[j]), Track("rolling", X[j], t0, floor, float(switches[j]), free)


def across_residuals_m(track, obs):
    obs = list(obs)
    if not obs:
        return np.zeros(0)
    return _across_arrays(track, _ObsArrays(obs))


def across_vectors_m(track, obs):
    """(n, 3): from each ray to the track's point at its instant, the part
    across the ray (across_residuals_m are their lengths)."""
    obs = list(obs)
    if not obs:
        return np.zeros((0, 3))
    return _across_vector_arrays(track, _ObsArrays(obs))


def _across_vector_arrays(track, a):
    taus = a.t - track.t0
    pos = _bases(track.model, track.floor, taus, track.free) + np.einsum(
        "nik,k->ni", _designs(track.model, track.floor, taus, track.tau_switch, track.free),
        track.params)
    r = pos - a.origins
    d = a.dirs
    return r - np.einsum("ni,ni->n", r, d)[:, None] * d


def _across_arrays(track, a):
    return np.linalg.norm(_across_vector_arrays(track, a), axis=1)


def loo_across_m(obs, model, t0, floor, t_switch=None, free=False):
    """Across residual of each obs about the track fitted without it. Each
    refit follows R5 as every other fit does (_size_weight of its own obs):
    the size term only when those come from one camera (ruling R17)."""
    obs = list(obs)
    arr = _ObsArrays(obs)
    n = arr.n
    if n == 0:
        return np.zeros(0)
    # R5 per refit: the size term only when the rest is one camera's
    counts = {c: arr.cams.count(c) for c in set(arr.cams)}
    weights = np.array([SIZE_WEIGHT if len([c for c, m in counts.items()
                                            if m - (c == arr.cams[i]) > 0]) == 1 else 0.0
                        for i in range(n)])
    out = np.zeros(n)
    taus = arr.t - t0
    tau_s = None if t_switch is None else t_switch - t0
    D = _designs(model, floor, taus, tau_s, free)
    base = _bases(model, floor, taus, free)
    for w in sorted(set(weights)):
        idx = np.nonzero(weights == w)[0]
        if n - 1 == 0:
            raise ValueError("rank-deficient system: no observations")
        A, b = _system(arr, model, t0, floor, w, t_switch, free)
        sized = list(np.nonzero(~np.isnan(arr.ranges))[0]) if w > 0 else []
        # observation i out: its 3 across rows and its size row
        sets = [list(range(3 * i, 3 * i + 3)) + ([3 * n + sized.index(i)] if i in sized else [])
                for i in idx]
        X, full = _loo_solve(A, b, sets)
        if not full.all():
            raise ValueError("rank-deficient system: a leave-one-out set")
        p = base[idx] + np.einsum("nik,nk->ni", D[idx], X)
        r = p - arr.origins[idx]
        d = arr.dirs[idx]
        out[idx] = np.linalg.norm(r - np.einsum("ni,ni->n", r, d)[:, None] * d, axis=1)
    return out


# ---- association: which observations belong to the shot ------------------

# ACROSS_TOL_M, ALONG_TOL_FRAC: frozen 2026-11-24, acceptance 2 (start values kept)
ACROSS_TOL_M = 0.004
ALONG_TOL_FRAC = 0.25
LAUNCH_WINDOW_S = 0.03
ROLL_HEIGHT_MM = 8.0
ROLL_VZ_MPS = 0.2
MAX_PAIRS = 600
ENUMERATE_PAIRS = 200000
LAUNCH_STEP_S = 0.0005
TOP_SEEDS = 5
MIN_KEPT = 3
MIN_TRAVEL_M = 0.03
PERIOD_S = 0.01
# A rolling start's direction: the line from the rest ball to the path this
# far on in the floor (launch). 2026-11-27c putts, precise rest: the chord
# settles within 1-2 deg from 30 mm on; 0.3 mm across at 40 mm is 0.4 deg.
# 40 -> 80 mm 2026-12-02: the fast path and the reference read putts up to
# 1.34 deg apart over 40 mm (rays 0.1-0.2 mm apart), within 0.39 deg over
# 80 mm (13 bench putts); a 0.4 m/s putt covers 80 mm in its 0.3 s.
LAUNCH_CHORD_M = 0.08
CHORD_SEARCH_S = 1.0
# The chord is drawn only from a rest ball the path actually starts at: with
# the cone-fit rest the 2026-11-27c putts started 0.2-1.6 mm from it; a path
# 10 mm beside it read -14.5 deg for a putt at 0 (review 2026-11-28).
# 3 -> 6 mm 2026-12-03: with the refined rest the fast fit passed it 0.0-4.7 mm
# away (putts_fast, 27c); 3.1-4.7 mm when the first image at the rest ball
# failed the centre check and the fit extrapolated back further. The switch
# then read the velocity, +5.1..+5.9 deg where the chord (pinned 80 mm on by
# dozens of images) and the reference said 3.0 / 1.6 - the path's start, not
# the rest ball, was off. 6 mm still refuses the 10 mm case above.
CHORD_MAX_MISS_M = 0.006
# 2026-12-06: where the chord is not taken, a rolling path's direction is the
# floor-plane line from its start to the end of what was tracked, when that
# is at least PATH_MIN_M long, instead of the fitted velocity at the start.
PATH_MIN_M = 0.10


def _positions(model, floor, params, taus, tau_switch=None, free=False):
    """Path positions (n, 3) at an array of tau. With tau_switch (a rolling
    path with a switch, 8 parameters) or free (Track.free) each one through
    _at's model, the slide -> roll switch included; Track.position gives the
    same."""
    p = np.asarray(params, float)
    if tau_switch is not None or free:
        taus = np.asarray(taus, float).reshape(-1)
        return _bases(model, floor, taus, free) + np.einsum(
            "nik,k->ni", _designs(model, floor, taus, tau_switch, free), p)
    if len(p) != 6:
        raise ValueError("%d parameters need the switch time" % len(p))
    taus = np.asarray(taus, float).reshape(-1, 1)
    if model == "flight":
        return p[:3] + p[3:] * taus - 0.5 * G_MPS2 * floor.up * taus * taus
    B = floor.basis()
    q = p[:2] + p[2:4] * taus + p[4:6] * taus * taus
    return floor.roll_plane_point() + q @ B.T


def _anchored(model, floor, rest, t_imp, rays, i, j, tls):
    """Paths through the rest ball at each launch time tl in tls, fitted to
    the two rays i and j (least squares in the velocity). Returns params
    (L, 6) in the parametrisation of the models, with t0 = t_imp. Ranges
    play no part."""
    L = len(tls)
    ata = 0.0
    atb = 0.0
    B = floor.basis()
    c = floor.roll_plane_point()
    qr = B.T @ (rest - c)
    for o in (i, j):
        d = rays.D[o]
        P = np.eye(3) - np.outer(d, d)
        sv = (rays.T[o] - tls)
        if model == "flight":
            w = ((rest - rays.O[o])[None, :]
                 - 0.5 * G_MPS2 * floor.up[None, :] * (sv * sv)[:, None])
            M = P
        else:
            w = np.tile(c + B @ qr - rays.O[o], (L, 1))
            M = P @ B
        A = sv[:, None, None] * M[None, :, :]
        b = -(w @ P)
        ata = ata + np.einsum("lki,lkj->lij", A, A)
        atb = atb + np.einsum("lki,lk->li", A, b)
    v = np.einsum("lij,lj->li", np.linalg.pinv(ata, rcond=1e-9), atb)
    taul = tls - t_imp
    if model == "flight":
        p0 = (rest[None, :] - v * taul[:, None]
              - 0.5 * G_MPS2 * floor.up[None, :] * (taul * taul)[:, None])
        return np.hstack([p0, v + G_MPS2 * floor.up[None, :] * taul[:, None]])
    return np.hstack([qr[None, :] - v * taul[:, None], v, np.zeros((L, 2))])


class _Rays(object):
    def __init__(self, obs):
        self.obs = obs
        self.T = np.array([o.t for o in obs])
        self.O = np.array([o.origin for o in obs])
        self.D = np.array([o.direction for o in obs])
        self.R = np.array([np.nan if o.range_m is None else o.range_m
                           for o in obs])
        self.keys = [(o.cam, o.k if o.k is not None
                      else int(math.floor(o.t / PERIOD_S + 0.5)))
                     for o in obs]
        self.period = [k[1] for k in self.keys]

    def agree(self, model, floor, params, t0):
        """Indices agreeing with the path, one per (camera, period), and the
        across distance of every observation."""
        P = _positions(model, floor, params, self.T - t0)
        r = P - self.O
        s = np.einsum("ij,ij->i", r, self.D)
        across = np.linalg.norm(r - s[:, None] * self.D, axis=1)
        ok = (across < ACROSS_TOL_M) & (s > 0)
        has = ~np.isnan(self.R)
        R = np.where(has, self.R, 1.0)
        ok &= ~has | (np.abs(s - R) <= ALONG_TOL_FRAC * R)
        best = {}
        for i in np.nonzero(ok)[0]:
            key = self.keys[i]
            if key not in best or across[i] < across[best[key]]:
                best[key] = i
        return sorted(best.values()), across


def _size_weight(sub):
    # R5: the size term only when one camera is all there is; with both, the
    # offset rays alone fix the path and a biased range would only pull it.
    return SIZE_WEIGHT if len(set(o.cam for o in sub)) == 1 else 0.0


def _grow(rays, model, floor, t0, params):
    """Refit on the agreeing set until it stops changing. None if it fails."""
    prev, tr = None, None
    for _ in range(8):
        idx, _a = rays.agree(model, floor, params, t0)
        if len(idx) < MIN_KEPT:
            return None
        if idx == prev:
            break
        sub = [rays.obs[i] for i in idx]
        try:
            tr = fit_track(sub, model, t0, floor, _size_weight(sub))
        except ValueError:
            return None
        params, prev = tr.params, idx
    return tr, prev


def _score(rays, tr, idx):
    across = across_residuals_m(tr, [rays.obs[i] for i in idx])
    return (len(idx), -float(across.sum()))


def _travel(model, floor, params, times, t0):
    """How far the path moves over the agreeing instants. A static highlight
    near the rest ball fits a parabola that hangs at its apex; a real shot
    does not hang."""
    p = _positions(model, floor, params, np.asarray(times) - t0)
    return float(np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2).max())


def _sample_pairs(periods, rng, max_pairs):
    """Up to max_pairs index pairs (i < j) in different periods, sorted.

    Up to ENUMERATE_PAIRS possible pairs: every pair listed, max_pairs drawn
    from the list (the original draw, unchanged). Beyond that the pairs are
    drawn directly: a 0.6 s window with thousands of candidates has hundreds
    of millions of pairs, and listing them killed the Jetson (2026-11-23)."""
    n = len(periods)
    if n * (n - 1) // 2 <= ENUMERATE_PAIRS:
        pairs = [(i, j) for i in range(n) for j in range(i + 1, n)
                 if periods[i] != periods[j]]
        if len(pairs) > max_pairs:
            sel = rng.choice(len(pairs), max_pairs, replace=False)
            pairs = [pairs[s] for s in sorted(sel)]
        return pairs
    if len(set(periods)) < 2:
        return []
    got = set()
    for _ in range(50 * max_pairs):
        if len(got) == max_pairs:
            break
        i, j = rng.randint(0, n, size=2)
        if i != j and periods[i] != periods[j]:
            got.add((int(min(i, j)), int(max(i, j))))
    return sorted(got)


def _consensus(rays, model, rest, t_imp, floor, rng):
    """Hypotheses: two rays in different periods plus a launch time; the path
    runs through the rest ball at that time. Ranges are not used (they carry
    a 10-15 % bias that would move the path off the ball)."""
    pairs = _sample_pairs(rays.period, rng, MAX_PAIRS)
    tls = t_imp + np.arange(-LAUNCH_WINDOW_S,
                            LAUNCH_WINDOW_S + 1e-9, LAUNCH_STEP_S)
    cands = []
    for i, j in pairs:
        allp = _anchored(model, floor, rest, t_imp, rays, i, j, tls)
        # best launch time of this pair by a cheap vectorised vote
        taus = rays.T - t_imp
        if model == "flight":
            P = (allp[:, None, :3] + allp[:, None, 3:] * taus[None, :, None]
                 - 0.5 * G_MPS2 * floor.up * (taus * taus)[None, :, None])
        else:
            B = floor.basis()
            q = allp[:, None, :2] + allp[:, None, 2:4] * taus[None, :, None]
            P = floor.roll_plane_point() + q @ B.T
        r = P - rays.O[None]
        sc = np.einsum("lnj,nj->ln", r, rays.D)
        across = np.linalg.norm(r - sc[..., None] * rays.D[None], axis=2)
        has = ~np.isnan(rays.R)
        R = np.where(has, rays.R, 1.0)
        ok = ((across < ACROSS_TOL_M) & (sc > 0)
              & (~has | (np.abs(sc - R) <= ALONG_TOL_FRAC * R)))
        vote = ok.sum(axis=1) - 1e-3 * np.where(ok, across, 0).sum(axis=1)
        for l in np.argsort(-vote)[:1]:
            params = allp[l]
            idx, across1 = rays.agree(model, floor, params, t_imp)
            if len(idx) >= 2 and _travel(model, floor, params, rays.T[idx],
                                         t_imp) >= MIN_TRAVEL_M:
                cands.append((len(idx), -float(across1[idx].sum()), params))
    cands.sort(key=lambda c: (c[0], c[1]), reverse=True)
    best = None
    for _n, _s, params in cands[:TOP_SEEDS]:
        g = _grow(rays, model, floor, t_imp, params)
        if g is None:
            continue
        sc = _score(rays, g[0], g[1])
        if best is None or sc > best[0]:
            best = (sc, g[0], g[1])
    return best, len(pairs)


def choose_model(points_xyz, times, floor):
    """'rolling' when every point is within ROLL_HEIGHT_MM of the rolling
    plane and the vertical speed of a line fit is below ROLL_VZ_MPS."""
    pts = np.asarray(points_xyz, float).reshape(-1, 3)
    t = np.asarray(times, float)
    h = (pts - floor.roll_plane_point()) @ floor.up
    if np.abs(h).max() > ROLL_HEIGHT_MM / 1000.0:
        return "flight"
    vz = np.polyfit(t - t.mean(), h, 1)[0] if len(t) > 1 else 0.0
    return "rolling" if abs(vz) < ROLL_VZ_MPS else "flight"


def _landing(tr, t_from, t_to):
    """First time the centre returns within ROLL_HEIGHT_MM of the rolling
    plane after having left it."""
    ts = np.arange(t_from, t_to, 0.0005)
    h = (_positions(tr.model, tr.floor, tr.params, ts - tr.t0)
         - tr.floor.roll_plane_point()) @ tr.floor.up
    left = np.nonzero(h > ROLL_HEIGHT_MM / 1000.0)[0]
    if len(left) == 0:
        return None
    back = np.nonzero(h[left[0]:] <= ROLL_HEIGHT_MM / 1000.0)[0]
    return None if len(back) == 0 else float(ts[left[0] + back[0]])


def associate(obs, rest_xyz, t_imp, floor, seed=0):
    """Pick the observations that belong to the shot out of clutter.

    Returns (Track, kept_obs, info); raises ValueError when nothing
    consistent reaches the rest ball.
    """
    obs = list(obs)
    rest = np.asarray(rest_xyz, float).reshape(3)
    # The rolling plane through the rest ball, not the floor attitude's: on
    # 2026-11-18 the two differed by 3.5 mm, which is ~20 mm of depth for a
    # ray this flat (the returned track carries this floor).
    floor = floor.through(rest)
    rays = _Rays(obs)
    rng = np.random.RandomState(seed)
    results, n_hyp = {}, 0
    for model in ("flight", "rolling"):
        best, n = _consensus(rays, model, rest, t_imp, floor, rng)
        n_hyp += n
        if best is not None:
            results[model] = best
    if not results:
        raise ValueError("no trajectory through the rest ball is supported "
                         "by at least %d observations" % MIN_KEPT)
    model = max(results, key=lambda m: results[m][0])
    sc, tr, idx = results[model]
    pts = np.array([tr.position(t) for t in rays.T[idx]])
    decided = choose_model(pts, rays.T[idx], floor)
    if decided != model and decided in results:
        model = decided
        sc, tr, idx = results[model]
    tr, kept, landed = _landing_cut(tr, [rays.obs[i] for i in idx], model, t_imp, floor)
    info = {"model": model,
            "cameras": set("cam%d" % o.cam for o in kept),
            "landed_at": landed, "n_hyp": n_hyp}
    return tr, kept, info


def _landing_cut(tr, kept, model, t_imp, floor):
    """A flight is refitted without the observations after it lands (up to
    three rounds); (track, kept, landed_at). Rolling tracks pass unchanged."""
    landed = None
    if model == "flight" and kept:
        t_max = max(o.t for o in kept)
        for _ in range(3):
            la = _landing(tr, t_imp, float(t_max))
            if la is None:
                break
            landed = la
            cut = [o for o in kept if o.t <= la]
            if len(cut) < MIN_KEPT or len(cut) == len(kept):
                break
            try:
                tr = fit_track(cut, model, t_imp, floor, _size_weight(cut))
            except ValueError:
                break
            kept = cut
    return tr, kept, landed


def fit_tracked(obs, rest_xyz, t_imp, floor):
    """associate's result for observations a tracker already picked (fast
    live analysis design 2026-12-01): no consensus - the floor through the
    rest ball, both models fitted and choose_model on the better one's
    positions, that model's fit, the flight landing cut. Returns (Track, kept_obs,
    info); ValueError below MIN_KEPT."""
    obs = sorted(obs, key=lambda o: (o.t, o.cam))
    if len(obs) < MIN_KEPT:
        raise ValueError("%d tracked observations (need %d)" % (len(obs), MIN_KEPT))
    rest = np.asarray(rest_xyz, float).reshape(3)
    floor = floor.through(rest)
    w = _size_weight(obs)
    fits = {}
    for m in ("flight", "rolling"):
        try:
            tr_m = fit_track(obs, m, t_imp, floor, w)
        except ValueError:
            continue
        fits[m] = (float(np.sqrt(np.mean(across_residuals_m(tr_m, obs) ** 2))), tr_m)
    if not fits:
        raise ValueError("no path fits the tracked observations")
    # the better-fitting model's positions decide, as associate's do
    prov = min(fits.values(), key=lambda f: f[0])[1]
    times = [o.t for o in obs]
    model = choose_model(np.array([prov.position(t) for t in times]), times, floor)
    if model not in fits:
        model = prov.model
    tr = fits[model][1]
    tr, kept, landed = _landing_cut(tr, obs, model, t_imp, floor)
    info = {"model": model, "cameras": set("cam%d" % o.cam for o in kept),
            "landed_at": landed, "n_hyp": 0}
    return tr, kept, info


def _rolling_chord(track, rest, t_l, v_l):
    """The floor-plane offset of the path from rest where it first lies
    LAUNCH_CHORD_M away, searched forward from t_l (0.1 ms grid, vectorised)
    while the path still runs the way it started; None if it stops or turns
    back before."""
    up = track.floor.up
    taus = (t_l - track.t0) + np.arange(LAUNCH_STEP_S, CHORD_SEARCH_S + 1e-9,
                                        LAUNCH_STEP_S / 5.0)

    def at(tt):
        return _positions(track.model, track.floor, track.params, tt,
                          track.tau_switch, track.free)

    h_step = 1e-6
    vel = (at(taus + h_step) - at(taus - h_step)) / (2 * h_step)
    off = at(taus) - rest
    off = off - np.outer(off @ up, up)
    reached = np.nonzero(np.linalg.norm(off, axis=1) >= LAUNCH_CHORD_M)[0]
    if len(reached) == 0:
        return None
    i = int(reached[0])
    if np.any(vel[:i + 1] @ v_l <= 0.0):
        return None
    return off[i]


def _rolling_path(track, t_l, t_end, v_l):
    """The floor-plane offset of the path from t_l to t_end when it is at
    least PATH_MIN_M long and the path runs the way it started all along
    (sampled every LAUNCH_STEP_S); None otherwise."""
    if t_end is None or t_end <= t_l:
        return None
    up = track.floor.up
    taus = np.append(np.arange(t_l, t_end, LAUNCH_STEP_S), t_end) - track.t0

    def at(tt):
        return _positions(track.model, track.floor, track.params, tt,
                          track.tau_switch, track.free)

    h_step = 1e-6
    vel = (at(taus + h_step) - at(taus - h_step)) / (2 * h_step)
    if np.any(vel @ v_l <= 0.0):
        return None
    ends = at(taus[[0, -1]])
    off = ends[1] - ends[0]
    off = off - (off @ up) * up
    if np.linalg.norm(off) < PATH_MIN_M:
        return None
    return off


def launch(track, rest_xyz, chord=True, t_end=None):
    """Launch time, speed, angle and direction from the fitted path.

    Time: the start, the instant the path comes closest to the rest
    position, searched within t0 +- LAUNCH_WINDOW_S only (a slow putt's
    fitted quadratic turns round and can come back near the rest position
    later; that return is not the launch). Owner ruling 2026-11-24 (final
    review M2): speed, angle and direction are read there, not where the
    path leaves the ball-sized sphere round the rest position - a putt
    sliding at ~3.7 m/s^2 had lost 8-18 % by then, and the start is the
    number a putting user expects.
    Rolling paths (owner 2026-11-27, "mach die erste"): the direction is the
    line in the floor from the rest ball to the path LAUNCH_CHORD_M on, not
    the fitted velocity at the start - a slow putt is first seen 5-11 mm out,
    and how the fit extrapolates before that swung the direction by 4-13 deg
    between plane and free fits (2026-11-27c). The returned velocity keeps
    the fitted speed and vertical part, its horizontal part turned onto the
    chord. A path that stops or turns back before LAUNCH_CHORD_M keeps the
    velocity, and so does one that passes the rest ball more than
    CHORD_MAX_MISS_M away, and every path when chord is False (the caller's
    rest ball is only the coarse one). Flights keep the velocity.
    First of all (2026-12-06), a rolling path tracked to t_end (the last
    image the track rests on) takes the line from its start to t_end when
    that is at least PATH_MIN_M and runs one way (_rolling_path); the chord
    and then the velocity only where it is not. Why: the 80 mm chord rests
    on the rest ball's depth (stereo's weak axis, across the roll), which
    wandered up to 6.6 mm between refinements live; in the 2026-12-06 A/B
    2-6 px of circle moved the chord's direction by 0.9-4.8 deg and the
    whole path's by at most 0.2, and the putts that fell back to the
    velocity read 2.4-4.8 deg off the path. Against a taped line (16 putts,
    1.4-2.8 m/s) the path read 1.5 deg rms, the chord 1.7. A bend from a
    sloped floor within the ~0.3 m in view was below the noise.
    direction_from says which: "path", "chord" or "velocity".
    direction_deg is positive to the right seen from behind the ball
    (provisional zero, spec section 3). A motionless path: speed 0, angles 0."""
    rest = np.asarray(rest_xyz, float).reshape(3)
    floor = track.floor
    ts = track.t0 + np.arange(-LAUNCH_WINDOW_S, LAUNCH_WINDOW_S + 1e-9, 0.0005)
    dist = np.linalg.norm(_positions(track.model, floor, track.params,
                                     ts - track.t0, track.tau_switch,
                                     track.free) - rest, axis=1)
    i0 = int(np.argmin(dist))
    a, b = float(ts[max(i0 - 1, 0)]), float(ts[min(i0 + 1, len(ts) - 1)])
    for _ in range(60):     # the distance is smooth and unimodal near i0
        m1, m2 = a + (b - a) / 3.0, b - (b - a) / 3.0
        if (np.linalg.norm(track.position(m1) - rest)
                <= np.linalg.norm(track.position(m2) - rest)):
            b = m2
        else:
            a = m1
    t_l = 0.5 * (a + b)
    v = track.velocity(t_l)
    speed = float(np.linalg.norm(v))
    up = floor.up
    direction_from = "velocity"
    h = None
    if track.model == "rolling" and speed > 0.0:
        h = _rolling_path(track, t_l, t_end, v)
        if h is not None:
            direction_from = "path"
        elif (chord and float(np.linalg.norm(track.position(t_l) - rest))
                <= CHORD_MAX_MISS_M):
            h = _rolling_chord(track, rest, t_l, v)
            if h is not None:
                direction_from = "chord"
    if h is not None:
        vv = float(v @ up)
        vh_len = float(np.linalg.norm(v - vv * up))
        v = vh_len * h / float(np.linalg.norm(h)) + vv * up
    launch_deg = 0.0 if speed == 0.0 else math.degrees(
        math.asin(float(v @ up) / speed))
    vh = v - (v @ up) * up
    f = floor.basis()[:, 0]
    if f @ vh < 0:
        f = -f
    direction = -math.degrees(math.atan2(float(np.cross(f, vh) @ up),
                                         float(f @ vh)))
    return {"t_s": t_l, "speed_mps": speed, "launch_deg": launch_deg,
            "direction_deg": direction, "velocity": v, "direction_from": direction_from}
