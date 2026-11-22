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
           plane one ball radius above the floor (c a point on it, B two
           in-plane basis vectors); unknowns a, u, w (6), so a putt may
           decelerate and curve.
tau = t - t0.

A ray may also carry a monocular range from the ball's apparent size. That
is a weak term along the ray (its scatter is ~20x the across-ray one), added
as a row weighted by SIZE_WEIGHT.
"""
import math

import numpy as np

from sp1_vision import stereo_geometry
from sp1_vision.mark_map import BALL_RADIUS_MM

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

    def roll_plane_point(self):
        """Point of the rolling plane (ball centres) straight below camera 1."""
        return -(self.height_m - BALL_RADIUS_M) * self.up

    def basis(self):
        """Two orthonormal vectors parallel to the floor, (3, 2)."""
        a = np.array([1.0, 0.0, 0.0])
        e1 = a - (a @ self.up) * self.up
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(self.up, e1)
        return np.stack([e1, e2], axis=1)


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


class Track(object):
    def __init__(self, model, params, t0, floor):
        self.model = model
        self.params = np.asarray(params, float).reshape(6)
        self.t0 = float(t0)
        self.floor = floor

    def position(self, t):
        return _base(self.model, self.floor, float(t) - self.t0) \
            + _design(self.model, self.floor, float(t) - self.t0) @ self.params

    def velocity(self, t):
        tau = float(t) - self.t0
        h = 1e-6
        # exact: path is quadratic in tau, central difference is exact
        return (_at(self, tau + h) - _at(self, tau - h)) / (2 * h)


def _at(track, tau):
    return _base(track.model, track.floor, tau) \
        + _design(track.model, track.floor, tau) @ track.params


def _check(model):
    if model not in ("flight", "rolling"):
        raise ValueError("model must be 'flight' or 'rolling', got %r"
                         % (model,))


def _design(model, floor, tau):
    """(3, 6) matrix M with p = base + M x."""
    _check(model)
    if model == "flight":
        return np.hstack([np.eye(3), tau * np.eye(3)])
    B = floor.basis()
    return np.hstack([B, tau * B, tau * tau * B])[:, [0, 1, 2, 3, 4, 5]] \
        if False else np.hstack([B, tau * B, tau * tau * B])


def _base(model, floor, tau):
    _check(model)
    if model == "flight":
        return -0.5 * G_MPS2 * floor.up * tau * tau
    return floor.roll_plane_point()


def _solve(rows, rhs):
    A = np.vstack(rows)
    if A.shape[0] < A.shape[1] or np.linalg.matrix_rank(A) < A.shape[1]:
        raise ValueError("rank-deficient system: %d independent rows for %d "
                         "unknowns" % (np.linalg.matrix_rank(A), A.shape[1]))
    return np.linalg.lstsq(A, np.concatenate(rhs), rcond=None)[0]


def fit_track(obs, model, t0, floor, size_weight=SIZE_WEIGHT):
    _check(model)
    rows, rhs = [], []
    for o in obs:
        tau = o.t - t0
        M = _design(model, floor, tau)
        b = _base(model, floor, tau)
        d = o.direction
        P = np.eye(3) - np.outer(d, d)
        rows.append(P @ M)
        rhs.append(P @ (o.origin - b))
        if o.range_m is not None and size_weight > 0:
            rows.append(size_weight * (d @ M).reshape(1, 6))
            rhs.append(np.array([size_weight * (d @ (o.origin - b)
                                                + o.range_m)]))
    return Track(model, _solve(rows, rhs), t0, floor)


def fit_points(times, xyz, model, t0, floor):
    _check(model)
    rows, rhs = [], []
    for t, p in zip(times, np.asarray(xyz, float).reshape(-1, 3)):
        tau = float(t) - t0
        rows.append(_design(model, floor, tau))
        rhs.append(p - _base(model, floor, tau))
    return Track(model, _solve(rows, rhs), t0, floor)


def across_residuals_m(track, obs):
    out = []
    for o in obs:
        r = track.position(o.t) - o.origin
        out.append(np.linalg.norm(r - (r @ o.direction) * o.direction))
    return np.array(out)


def loo_across_m(obs, model, t0, floor):
    """Across residual of each obs about the track fitted without it. Each
    refit follows R5 as every other fit does (_size_weight of its own obs):
    the size term only when those come from one camera (ruling R17)."""
    obs = list(obs)
    out = []
    for i, o in enumerate(obs):
        rest = obs[:i] + obs[i + 1:]
        tr = fit_track(rest, model, t0, floor, _size_weight(rest))
        out.append(across_residuals_m(tr, [o])[0])
    return np.array(out)


# ---- association: which observations belong to the shot ------------------

ACROSS_TOL_M = 0.004
ALONG_TOL_FRAC = 0.25
LAUNCH_WINDOW_S = 0.03
ROLL_HEIGHT_MM = 8.0
ROLL_VZ_MPS = 0.2
MAX_PAIRS = 600
LAUNCH_STEP_S = 0.0005
TOP_SEEDS = 5
MIN_KEPT = 3
MIN_TRAVEL_M = 0.03
PERIOD_S = 0.01


def _positions(model, floor, params, taus):
    """Path positions (n, 3) at an array of tau."""
    taus = np.asarray(taus, float).reshape(-1, 1)
    p = np.asarray(params, float)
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
            w = (rest - rays.O[o])[None, :]                 - 0.5 * G_MPS2 * floor.up[None, :] * (sv * sv)[:, None]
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
        p0 = rest[None, :] - v * taul[:, None]             - 0.5 * G_MPS2 * floor.up[None, :] * (taul * taul)[:, None]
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


def _consensus(rays, model, rest, t_imp, floor, rng):
    """Hypotheses: two rays in different periods plus a launch time; the path
    runs through the rest ball at that time. Ranges are not used (they carry
    a 10-15 % bias that would move the path off the ball)."""
    pairs = [(i, j) for i in range(len(rays.obs))
             for j in range(i + 1, len(rays.obs))
             if rays.period[i] != rays.period[j]]
    if len(pairs) > MAX_PAIRS:
        sel = rng.choice(len(pairs), MAX_PAIRS, replace=False)
        pairs = [pairs[s] for s in sorted(sel)]
    tls = t_imp + np.arange(-LAUNCH_WINDOW_S,
                            LAUNCH_WINDOW_S + 1e-9, LAUNCH_STEP_S)
    cands = []
    for i, j in pairs:
        allp = _anchored(model, floor, rest, t_imp, rays, i, j, tls)
        # best launch time of this pair by a cheap vectorised vote
        taus = rays.T - t_imp
        if model == "flight":
            P = allp[:, None, :3] + allp[:, None, 3:] * taus[None, :, None]                 - 0.5 * G_MPS2 * floor.up * (taus * taus)[None, :, None]
        else:
            B = floor.basis()
            q = allp[:, None, :2] + allp[:, None, 2:4] * taus[None, :, None]
            P = floor.roll_plane_point() + q @ B.T
        r = P - rays.O[None]
        sc = np.einsum("lnj,nj->ln", r, rays.D)
        across = np.linalg.norm(r - sc[..., None] * rays.D[None], axis=2)
        has = ~np.isnan(rays.R)
        R = np.where(has, rays.R, 1.0)
        ok = (across < ACROSS_TOL_M) & (sc > 0)             & (~has | (np.abs(sc - R) <= ALONG_TOL_FRAC * R))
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
    landed = None
    if model == "flight":
        for _ in range(3):
            la = _landing(tr, t_imp, float(rays.T.max()))
            if la is None:
                break
            landed = la
            cut = [i for i in idx if rays.T[i] <= la]
            if len(cut) < MIN_KEPT or len(cut) == len(idx):
                break
            sub = [rays.obs[i] for i in cut]
            try:
                tr = fit_track(sub, model, t_imp, floor, _size_weight(sub))
            except ValueError:
                break
            idx = cut
    kept = [rays.obs[i] for i in idx]
    info = {"model": model,
            "cameras": set("cam%d" % o.cam for o in kept),
            "landed_at": landed, "n_hyp": n_hyp}
    return tr, kept, info


def launch(track, rest_xyz):
    """Launch time, speed, angle and direction from the fitted path.

    Time: the path leaves the ball-sized sphere round the rest position.
    direction_deg is positive to the right seen from behind the ball
    (provisional zero, spec section 3)."""
    rest = np.asarray(rest_xyz, float).reshape(3)
    floor = track.floor
    ts = track.t0 - LAUNCH_WINDOW_S + np.arange(0, 0.5, 0.0005)
    dist = np.linalg.norm(_positions(track.model, floor, track.params,
                                     ts - track.t0) - rest, axis=1)
    i0 = int(np.argmin(dist))
    out = np.nonzero(dist[i0:] > BALL_RADIUS_M)[0]
    if dist[i0] > BALL_RADIUS_M or len(out) == 0:
        t_l = float(ts[i0])
    else:
        hi = i0 + int(out[0])
        a, b = float(ts[hi - 1]), float(ts[hi])
        for _ in range(40):
            m = 0.5 * (a + b)
            if np.linalg.norm(track.position(m) - rest) > BALL_RADIUS_M:
                b = m
            else:
                a = m
        t_l = 0.5 * (a + b)
    v = track.velocity(t_l)
    speed = float(np.linalg.norm(v))
    up = floor.up
    launch_deg = math.degrees(math.asin(float(v @ up) / speed))
    vh = v - (v @ up) * up
    f = floor.basis()[:, 0]
    if f @ vh < 0:
        f = -f
    direction = -math.degrees(math.atan2(float(np.cross(f, vh) @ up),
                                         float(f @ vh)))
    return {"t_s": t_l, "speed_mps": speed, "launch_deg": launch_deg,
            "direction_deg": direction, "velocity": v}
