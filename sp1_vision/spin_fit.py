"""One rotation fitted over all the poses of a shot: spin rate and axis.

Each oriented ball image gives an absolute pose R (map frame -> camera 1's
frame, n_cam1 = R @ n_map) at its flash time t. A single pose carries ~1-3 deg
of error and, rarely, is wrong by a symmetry of the 20-site mark set (72 /
120 / 144 / 180 deg off, ball_orientation's docstring). Spin therefore never
comes from a lone pose or a lone pair: one rotation over time is fitted to a
consensus of poses, and every pose has to earn its place in it.

Models (tau = t - t0, Exp / Log the rotation-vector maps of SO(3)):
  flight   R(t) = Exp(omega tau) R0                         (6 parameters)
  rolling  R(t) = Exp(a (omega0 tau - 1/2 alpha tau^2)) R0  (7: a a fixed
           unit axis, omega0 the rate at t0, alpha the deceleration) - the
           rotation of a ball rolling with constant deceleration (spec 5.4).

Why the 1 ms pairs: 10 ms apart a ball may turn by more than half a turn
(9000 rpm is 270 deg per 10 ms), so the rate between two 10 ms poses is only
known modulo whole turns - aliasing, an anti-goal. cam2 sees the ball
dt_pair_s (1.0 ms) after cam1, so a period with a pose in both cameras gives
omega_k = Log(R2 R1^T) / dt, unique below half a turn per ms (30,000 rpm).
Such a pair is the only seed by default.

Why growth: a pair alone predicts poorly far from itself (2 deg per pose is
~470 rpm of omega error, ~28 deg of pose 10 ms away) - well inside half a
turn, far outside any tolerance. So each seed grows a set: the pose nearest
in time to the seed next, refit (Gauss-Newton on the residual rotation
vectors Log(R_i R(t_i)^T), numerical Jacobian, at most MAX_ITER
iterations), keep it if after the refit every pose of the set - the new one
included - is within tol_deg. The model is continuous in omega and each
residual is the shortest rotation (at most pi), so a refit started from an
omega that predicts the new pose within half a turn stays in the right
basin: whole turns come from the current omega, never from the 10 ms gap
and never from a separate turn count. A symmetry-wrong pose stays far
outside the tolerance after a refit over four or more poses and is
dropped; when it sits in a seed pair, that seed grows a small set and
another one wins. One step is weaker: a pair plus ONE pose is nearly an
exact fit (6 parameters, 9 residuals, the pair's omega loose by ~470 rpm),
so the first pose a seed adds is not tested by its refit - a wrong pose
next to the seed can get in and then block every right one. So a seed's
first addition must be confirmed by the rest of its grown set (refit
without it, predicted within tol_deg); if not, the seed grows again
without it (up to FIRST_POSE_RETRIES retries, the best kept). Seeds already
inside a grown set are not grown again. Largest set wins, ties the lower
rms; a last refit over it is the fine omega.

Gauss-Newton steps only in directions the poses determine (LSTSQ_RCOND):
while a rolling set holds two instants only, the deceleration is free, and
solving for it from difference noise would throw the rate whole turns away
- an aliased basin that fits every 10 ms pose.

Simultaneous recordings (dt_pair_s == 0, the 2026-11-18 putts and chips):
there is no pair that pins the rate. Only with an explicit max_rpm
(<= MAX_RPM_LIMIT, under half a turn per 10 ms) do same-camera poses in
consecutive periods seed instead, each kept only if its rate is under
max_rpm; same-period cam1/cam2 poses disagreeing by more than
STATIC_AGREE_DEG are both dropped first. The result names the assumption.

Refusals, checked in this order: no pair pins the rate; fewer than
MIN_SPIN_POSES corroborated poses; poses from one period only; a time span
under MIN_SPIN_SPAN_S; an ambiguous rate (_alias: residuals are wrapped to
at most half a turn, so across a long gap a rate whole turns per gap away
can fit as well - two 1 ms pairs 80 ms apart leave 750 rpm aliases open
against a pair's ~270 rpm); with max_rpm, a fitted rate above it anywhere
in the span (the seeds alone were filtered). A refused result has omega
None and says why.

spin_components splits omega against the flight direction (spec 6):
backspin, sidespin, axis tilt as GSPro's SpinAxis, rifle spin.
"""
import math

import numpy as np

from sp1_vision.ball_orientation import rotation_angle_deg

# SPIN_TOL_DEG, MIN_SPIN_POSES: frozen 2026-11-24, acceptance 2 (start values kept:
# 11-18 putt 3 fits 10 poses at 1.10 deg rms, none dropped)
SPIN_TOL_DEG = 4.0
MIN_SPIN_POSES = 4
MIN_SPIN_SPAN_S = 0.010
MAX_RPM_LIMIT = 3000
STATIC_AGREE_DEG = 3.0       # simultaneous cam1 / cam2 poses (spec 5.4)
MAX_ITER = 20
FIRST_POSE_RETRIES = 3       # regrowths per seed (4 growths at most), see _grow_seed
ALIAS_SHIFTS = (-2, -1, 1, 2)  # whole turns across the largest gap, see _alias
JAC_STEP = 1e-6
LSTSQ_RCOND = 1e-7           # directions the poses do not fix get no step
RAD_S_PER_RPM = 2.0 * math.pi / 60.0
MODELS = ("flight", "rolling")


class Pose(object):
    """One oriented ball image: flash time t (s), camera 1 or 2, period
    index k, R map -> camera 1's frame."""
    __slots__ = ("t", "cam", "k", "R")

    def __init__(self, t, cam, k, R):
        self.t = float(t)
        self.cam = int(cam)
        self.k = int(k)
        self.R = np.asarray(R, float).reshape(3, 3)

    def __repr__(self):
        return "Pose(t=%.4f, cam=%d, k=%d)" % (self.t, self.cam, self.k)


class SpinResult(object):
    """omega (rad/s, camera 1's frame, the fine fit, at t0) or None when
    refused; coarse: mean omega of the seed pairs in the winning set, with
    coarse_spread_rpm their sample standard deviation about it (|omega_k -
    coarse|, ddof 1; None for a single pair); alpha (rad/s^2, rolling
    only, positive slows down); R0 the pose at t0 = the earliest used pose;
    rms_deg over `used`; dropped: (Pose, miss_deg against the fit, None
    without one); refusal: the reason or None; assumption: what the rate
    rests on besides the data, or None. On a refusal after growth, `used`
    is the largest set found - the one refused."""

    def __init__(self, model, omega=None, coarse=None, coarse_spread_rpm=None,
                 rms_deg=None, used=(), dropped=(), refusal=None,
                 assumption=None, alpha=None, t0=None, R0=None):
        self.model = model
        self.omega = omega
        self.coarse = coarse
        self.coarse_spread_rpm = coarse_spread_rpm
        self.rms_deg = rms_deg
        self.used = list(used)
        self.dropped = list(dropped)
        self.refusal = refusal
        self.assumption = assumption
        self.alpha = alpha
        self.t0 = t0
        self.R0 = R0

    def __repr__(self):
        if self.refusal:
            return "SpinResult(no spin: %s)" % self.refusal
        return "SpinResult(%s, %.0f rpm, rms %.2f deg, %d used, %d dropped)" % (
            self.model, np.linalg.norm(self.omega) / RAD_S_PER_RPM,
            self.rms_deg, len(self.used), len(self.dropped))


class RotationFit(object):
    """fit_rotation's result: omega at t0 (rad/s), alpha (rolling) or None,
    R0, rms_deg, residual_deg per pose (in the order given)."""

    def __init__(self, model, omega, alpha, t0, R0, rms_deg, residual_deg):
        self.model = model
        self.omega = omega
        self.alpha = alpha
        self.t0 = t0
        self.R0 = R0
        self.rms_deg = rms_deg
        self.residual_deg = residual_deg


# --- SO(3) ------------------------------------------------------------------

def _skew(v):
    z = np.zeros(v.shape[0])
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], -1),
                     np.stack([v[:, 2], z, -v[:, 0]], -1),
                     np.stack([-v[:, 1], v[:, 0], z], -1)], -2)


def exp_so3(v):
    """Rotation matrix of the rotation vector v, (3,) -> (3, 3) or batched
    (N, 3) -> (N, 3, 3)."""
    v = np.asarray(v, float)
    single = v.ndim == 1
    v = v.reshape(-1, 3)
    th = np.linalg.norm(v, axis=1)
    small = th < 1e-6
    ths = np.where(small, 1.0, th)
    a = np.where(small, 1.0 - th * th / 6.0, np.sin(ths) / ths)
    b = np.where(small, 0.5 - th * th / 24.0, (1.0 - np.cos(ths)) / (ths * ths))
    k = _skew(v)
    r = np.eye(3)[None] + a[:, None, None] * k + b[:, None, None] * (k @ k)
    return r[0] if single else r


def log_so3(r):
    """Rotation vector (length in [0, pi]) of R, (3, 3) -> (3,) or batched
    (N, 3, 3) -> (N, 3). Well-behaved near 0 (series) and near pi (axis from
    the symmetric part, R + R^T - 2 cos(th) I = 2 (1 - cos th) a a^T)."""
    r = np.asarray(r, float)
    single = r.ndim == 2
    r = r.reshape(-1, 3, 3)
    c = np.clip((np.trace(r, axis1=1, axis2=2) - 1.0) / 2.0, -1.0, 1.0)
    vee = 0.5 * np.stack([r[:, 2, 1] - r[:, 1, 2], r[:, 0, 2] - r[:, 2, 0],
                          r[:, 1, 0] - r[:, 0, 1]], -1)
    s = np.linalg.norm(vee, axis=1)
    th = np.arctan2(s, c)
    out = np.empty((r.shape[0], 3))
    near0 = c >= 0.0
    if np.any(near0):
        th0, s0 = th[near0], s[near0]
        f = np.where(s0 < 1e-6, 1.0 + th0 * th0 / 6.0, th0 / np.where(s0 < 1e-6, 1.0, s0))
        out[near0] = vee[near0] * f[:, None]
    for i in np.nonzero(~near0)[0]:
        sym = 0.5 * (r[i] + r[i].T) - c[i] * np.eye(3)
        j = int(np.argmax(np.diag(sym)))
        a = sym[:, j] / math.sqrt(sym[j, j] * (1.0 - c[i]))
        if float(a @ vee[i]) < 0.0:
            a = -a
        out[i] = a * th[i]
    return out[0] if single else out


# --- models -----------------------------------------------------------------

def _perp_basis(a):
    h = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(a, h)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(a, e1)


class _State(object):
    """A model's parameters; perturbed() is the local parametrisation the
    Gauss-Newton steps in (R0 by a left rotation, the rolling axis in its
    tangent plane)."""

    def __init__(self, model, t0, R0, omega=None, axis=None, w0=0.0, alpha=0.0):
        self.model = model
        self.t0 = float(t0)
        self.R0 = R0
        self.omega = omega
        self.axis = axis
        self.w0 = float(w0)
        self.alpha = float(alpha)

    @classmethod
    def start(cls, model, t0, R0, omega, alpha=0.0):
        omega = np.asarray(omega, float).reshape(3)
        if model == "flight":
            return cls(model, t0, R0, omega=omega)
        w = float(np.linalg.norm(omega))
        axis = omega / w if w > 1e-9 else np.array([1.0, 0.0, 0.0])
        return cls(model, t0, R0, axis=axis, w0=w, alpha=alpha)

    def nparams(self):
        return 6 if self.model == "flight" else 7

    def predict(self, t):
        tau = np.asarray(t, float).reshape(-1) - self.t0
        if self.model == "flight":
            ang = tau[:, None] * self.omega[None]
        else:
            ang = (self.w0 * tau - 0.5 * self.alpha * tau * tau)[:, None] * self.axis[None]
        return exp_so3(ang) @ self.R0

    def perturbed(self, d):
        r0 = exp_so3(d[-3:]) @ self.R0
        if self.model == "flight":
            return _State("flight", self.t0, r0, omega=self.omega + d[:3])
        e1, e2 = _perp_basis(self.axis)
        a = self.axis + d[0] * e1 + d[1] * e2
        return _State("rolling", self.t0, r0, axis=a / np.linalg.norm(a),
                      w0=self.w0 + d[2], alpha=self.alpha + d[3])

    def rebased(self, t0):
        """The same rotation over time, referred to t0."""
        r0 = self.predict([t0])[0]
        if self.model == "flight":
            return _State("flight", t0, r0, omega=self.omega.copy())
        return _State("rolling", t0, r0, axis=self.axis.copy(),
                      w0=self.w0 - self.alpha * (t0 - self.t0), alpha=self.alpha)

    def omega_vec(self):
        return self.omega.copy() if self.model == "flight" else self.axis * self.w0


def _residuals(state, rs, ts):
    """(N, 3) rotation vectors of R_i R(t_i)^T."""
    return log_so3(rs @ np.transpose(state.predict(ts), (0, 2, 1)))


def _residual_deg(state, rs, ts):
    return np.degrees(np.linalg.norm(_residuals(state, rs, ts), axis=1))


def _arrays(poses):
    return np.array([p.R for p in poses]), np.array([p.t for p in poses])


def _gauss_newton(state, poses, iters=MAX_ITER):
    rs, ts = _arrays(poses)
    r = _residuals(state, rs, ts).ravel()
    cost = float(r @ r)
    n = state.nparams()
    for _ in range(iters):
        jac = np.empty((r.size, n))
        for j in range(n):
            d = np.zeros(n)
            d[j] = JAC_STEP
            jac[:, j] = (_residuals(state.perturbed(d), rs, ts).ravel() - r) / JAC_STEP
        # A direction the poses do not determine (the deceleration while the
        # set holds two instants only) has a singular value of forward-
        # difference noise, ~1e-6 of its column; solving for it would throw
        # the rate whole turns away. Cut it off; real directions sit far above.
        step = np.linalg.lstsq(jac, -r, rcond=LSTSQ_RCOND)[0]
        lam, moved = 1.0, False
        for _ in range(8):                     # halve the step until it helps
            cand = state.perturbed(lam * step)
            rc = _residuals(cand, rs, ts).ravel()
            cc = float(rc @ rc)
            if cc <= cost:
                moved = True
                break
            lam *= 0.5
        if not moved:
            break
        state, r, done = cand, rc, cost - cc <= 1e-9 * cost
        cost = cc
        if done:
            break
    return state


def _rms(res_deg):
    return float(np.sqrt(np.mean(np.square(res_deg)))) if len(res_deg) else 0.0


def fit_rotation(poses, model, omega, alpha=0.0):
    """Least squares for one rotation over exactly these poses, started from
    omega (and alpha) with R0 the earliest pose - no growth, no
    corroboration. fit_spin's fit step, for diagnostics and tests."""
    if model not in MODELS:
        raise ValueError("model must be one of %s" % (MODELS,))
    poses = sorted(poses, key=lambda p: p.t)
    state = _State.start(model, poses[0].t, poses[0].R, omega, alpha)
    state = _gauss_newton(state, poses)
    rs, ts = _arrays(poses)
    res = _residual_deg(state, rs, ts)
    return RotationFit(model, state.omega_vec(),
                       state.alpha if model == "rolling" else None,
                       state.t0, state.R0, _rms(res), list(res))


# --- seeds, growth ----------------------------------------------------------

def _pair_seeds(poses, dt):
    """1 ms pairs: per period every cam1 pose with every cam2 pose."""
    by_k = {}
    for p in poses:
        by_k.setdefault(p.k, {1: [], 2: []}).setdefault(p.cam, []).append(p)
    seeds = []
    for k in sorted(by_k):
        for p1 in by_k[k].get(1, []):
            for p2 in by_k[k].get(2, []):
                seeds.append((p1, p2, log_so3(p2.R @ p1.R.T) / dt))
    return seeds


def _static_check(poses):
    """Simultaneous recording: same-period cam1 / cam2 poses that disagree
    by more than STATIC_AGREE_DEG are both dropped."""
    bad = set()
    for a in poses:
        for b in poses:
            if (a.cam == 1 and b.cam == 2 and a.k == b.k
                    and rotation_angle_deg(a.R, b.R) > STATIC_AGREE_DEG):
                bad.update((id(a), id(b)))
    return [p for p in poses if id(p) not in bad], [p for p in poses if id(p) in bad]


def _ten_ms_seeds(poses, max_rpm):
    """Same-camera poses in consecutive periods, rate at most max_rpm."""
    seeds = []
    limit = max_rpm * RAD_S_PER_RPM
    for cam in (1, 2):
        mine = sorted((p for p in poses if p.cam == cam), key=lambda p: p.t)
        for a in mine:
            for b in mine:
                if b.k == a.k + 1 and b.t > a.t:
                    w = log_so3(b.R @ a.R.T) / (b.t - a.t)
                    if np.linalg.norm(w) <= limit:
                        seeds.append((a, b, w))
    return sorted(seeds, key=lambda s: s[0].t)


def _grow(seed, pool, model, tol_deg, exclude=()):
    """The set seed grows (module docstring), its fit, rms, and the first
    pose it added (None if it added none)."""
    a, b, w = seed
    state = _State.start(model, a.t, a.R, w)
    members, first = [a, b], None
    t_seed = 0.5 * (a.t + b.t)
    rest = sorted((p for p in pool
                   if p is not a and p is not b and id(p) not in exclude),
                  key=lambda p: (abs(p.t - t_seed), p.t))
    for p in rest:
        trial = members + [p]
        st = _gauss_newton(state, trial)
        rs, ts = _arrays(trial)
        if float(np.max(_residual_deg(st, rs, ts))) <= tol_deg:
            members, state = trial, st
            first = p if first is None else first
    rs, ts = _arrays(members)
    return members, state, _rms(_residual_deg(state, rs, ts)), first


def _confirmed(p, members, state, tol_deg):
    """Whether the rest of the set, refitted without p, predicts p within
    tol_deg (needs at least three other poses)."""
    others = [q for q in members if q is not p]
    if len(others) < 3:
        return False
    st = _gauss_newton(state, others)
    return float(_residual_deg(st, *_arrays([p]))[0]) <= tol_deg


def _grow_seed(seed, pool, model, tol_deg):
    """Best of one growth of the seed and up to FIRST_POSE_RETRIES regrowths,
    each without the first poses the earlier ones added. The first addition is the one pose
    growth cannot test: a pair plus one pose is nearly an exact fit (the 1 ms
    pair leaves omega loose by ~470 rpm), so a symmetry-wrong pose next to
    the seed can get in, and then every right pose after it misses. A
    first addition the rest of the set confirms (_confirmed) ends the
    retries."""
    best, exclude = None, set()
    for _ in range(1 + FIRST_POSE_RETRIES):
        members, state, rms, first = _grow(seed, pool, model, tol_deg, exclude)
        if best is None or (-len(members), rms) < (-len(best[0]), best[2]):
            best = (members, state, rms)
        if first is None or _confirmed(first, members, state, tol_deg):
            break
        exclude.add(id(first))
    return best


def _shifted(state, dw):
    """state with its rate changed by dw (rad/s) along its own axis."""
    if state.model == "flight":
        w = float(np.linalg.norm(state.omega))
        axis = state.omega / w if w > 1e-9 else np.array([1.0, 0.0, 0.0])
        return _State("flight", state.t0, state.R0, omega=state.omega + dw * axis)
    return _State("rolling", state.t0, state.R0, axis=state.axis.copy(),
                  w0=state.w0 + dw, alpha=state.alpha)


def _alias(state, members, tol_deg, limit=None):
    """Another rate that fits the whole set, or None. Across the largest gap
    G between consecutive poses, rates 2 pi / G apart predict the poses on
    either side alike; only the poses within each side tell them apart. So
    the fit is restarted from the rate shifted by ALIAS_SHIFTS whole turns
    per G along its axis; an alternative that converges elsewhere with every
    pose within tol_deg makes the rate ambiguous. limit (rad/s, the
    --max-rpm assumption of a simultaneous recording) excludes alternatives
    faster than it anywhere in the span: on an exact 10 ms grid the 6000 rpm
    aliases always fit, and ruling them out is what that assumption is.

    Bound: only |n| <= 2 whole turns across the largest gap are tried
    (ALIAS_SHIFTS); an alternative 3 or more turns away, or one only
    reachable from elsewhere than a shift along the axis, is not looked
    for. For the rolling model the shift moves w0 only (alpha, axis and R0
    stay as fitted), so a rate that differs from the fit by a changing
    number of turns over the span is found only if Gauss-Newton gets there
    from that start."""
    ts = sorted(p.t for p in members)
    gap = max(b - a for a, b in zip(ts, ts[1:]))
    turn = 2.0 * math.pi / gap
    rs, tt = _arrays(members)
    own = state.omega_vec()
    for n in ALIAS_SHIFTS:
        st = _gauss_newton(_shifted(state, n * turn), members)
        if (float(np.linalg.norm(st.omega_vec() - own)) > 0.5 * turn
                and (limit is None or _max_rate(st, members) <= limit)
                and float(np.max(_residual_deg(st, rs, tt))) <= tol_deg):
            return st
    return None


def _max_rate(state, members):
    """Largest rate (rad/s) over the set's span."""
    if state.model == "flight":
        return float(np.linalg.norm(state.omega))
    span = members[-1].t - members[0].t
    return max(abs(state.w0), abs(state.w0 - state.alpha * span))


def fit_spin(poses, model="flight", dt_pair_s=0.001, max_rpm=None, tol_deg=SPIN_TOL_DEG):
    """One rotation over the shot's poses, or a refusal (module docstring).

    dt_pair_s: cam2's flash minus cam1's; 0 for a simultaneous recording,
    which then needs max_rpm (<= MAX_RPM_LIMIT) to seed from 10 ms pairs.
    max_rpm is ignored when dt_pair_s > 0."""
    if model not in MODELS:
        raise ValueError("model must be one of %s" % (MODELS,))
    if dt_pair_s < 0:
        raise ValueError("dt_pair_s must be >= 0")
    if max_rpm is not None and not 0 < max_rpm <= MAX_RPM_LIMIT:
        raise ValueError("max_rpm must be in (0, %d]" % MAX_RPM_LIMIT)
    poses = sorted(poses, key=lambda p: p.t)
    pool, assumption = poses, None
    if dt_pair_s > 0:
        seeds = _pair_seeds(poses, dt_pair_s)
    elif max_rpm is None:
        return SpinResult(model, dropped=[(p, None) for p in poses],
                          refusal="no pair pins the rate (simultaneous recording, "
                                  "no --max-rpm)")
    else:
        pool, _ = _static_check(poses)
        seeds = _ten_ms_seeds(pool, max_rpm)
        assumption = "rate < %g rpm (--max-rpm)" % max_rpm
    if not seeds:
        return SpinResult(model, dropped=[(p, None) for p in poses],
                          refusal="no pair pins the rate", assumption=assumption)

    best, grown = None, []
    for seed in seeds:
        # a seed inside a set already grown would grow the same consensus
        if any(id(seed[0]) in g and id(seed[1]) in g for g in grown):
            continue
        members, state, rms = _grow_seed(seed, pool, model, tol_deg)
        grown.append(set(id(p) for p in members))
        if best is None or (-len(members), rms) < (-len(best[0]), best[2]):
            best = (members, state, rms)
    members, state, _ = best
    members = sorted(members, key=lambda p: p.t)
    state = _gauss_newton(state, members).rebased(members[0].t)
    rs, ts = _arrays(members)
    rms = _rms(_residual_deg(state, rs, ts))
    used_ids = set(id(p) for p in members)
    others = [p for p in poses if id(p) not in used_ids]
    dropped = []
    if others:
        ors, ots = _arrays(others)
        dropped = list(zip(others, [float(x) for x in _residual_deg(state, ors, ots)]))

    result = SpinResult(model, rms_deg=rms, used=members, dropped=dropped,
                        assumption=assumption, t0=state.t0, R0=state.R0)
    span = members[-1].t - members[0].t
    if len(members) < MIN_SPIN_POSES:
        result.refusal = "only %d corroborated poses (need %d)" % (len(members), MIN_SPIN_POSES)
    elif len(set(p.k for p in members)) < 2:
        result.refusal = "poses from one period only"
    elif span < MIN_SPIN_SPAN_S - 1e-9:
        result.refusal = "span %.1f ms < %.0f ms" % (span * 1e3, MIN_SPIN_SPAN_S * 1e3)
    else:
        limit = max_rpm * RAD_S_PER_RPM if dt_pair_s == 0 else None
        alt = _alias(state, members, tol_deg, limit)
        if alt is not None:
            result.refusal = "ambiguous rate: %.0f and %.0f rpm both fit" % (
                np.linalg.norm(state.omega_vec()) / RAD_S_PER_RPM,
                np.linalg.norm(alt.omega_vec()) / RAD_S_PER_RPM)
        elif max_rpm is not None and dt_pair_s == 0:
            top = _max_rate(state, members) / RAD_S_PER_RPM
            if top > max_rpm:
                result.refusal = "rate %.0f rpm exceeds --max-rpm %g" % (top, max_rpm)
    if result.refusal:
        return result

    agreeing = [w for a, b, w in seeds if id(a) in used_ids and id(b) in used_ids]
    result.omega = state.omega_vec()
    result.alpha = state.alpha if model == "rolling" else None
    result.coarse = np.mean(agreeing, axis=0)
    if len(agreeing) > 1:
        dev = np.array(agreeing) - result.coarse
        result.coarse_spread_rpm = float(
            math.sqrt(np.sum(dev * dev) / (len(agreeing) - 1)) / RAD_S_PER_RPM)
    return result


# --- components -------------------------------------------------------------

def spin_components(omega, v_hat, up):
    """omega (rad/s) against the flight direction v_hat and up (spec 6), rpm:
    s = (v_hat x up)/|..| to the right of the flight, u' = s x v_hat;
    backspin = omega.s (top of the ball turning back: positive), sidespin =
    -omega.u' (positive curves right), axis tilt = atan2(sidespin, backspin)
    in deg (negative curves left, as GSPro's SpinAxis), rifle = omega.v_hat."""
    omega = np.asarray(omega, float).reshape(3)
    v = np.asarray(v_hat, float).reshape(3)
    v = v / np.linalg.norm(v)
    s = np.cross(v, np.asarray(up, float).reshape(3))
    s /= np.linalg.norm(s)
    u = np.cross(s, v)
    back = float(omega @ s) / RAD_S_PER_RPM
    side = -float(omega @ u) / RAD_S_PER_RPM
    return dict(total_rpm=float(np.linalg.norm(omega)) / RAD_S_PER_RPM,
                backspin_rpm=back, sidespin_rpm=side,
                axis_tilt_deg=math.degrees(math.atan2(side, back)),
                rifle_rpm=float(omega @ v) / RAD_S_PER_RPM)
