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
    x = np.linalg.lstsq(np.vstack(rows), np.concatenate(rhs), rcond=None)[0]
    return x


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
    obs = list(obs)
    out = []
    for i, o in enumerate(obs):
        tr = fit_track(obs[:i] + obs[i + 1:], model, t0, floor)
        out.append(across_residuals_m(tr, [o])[0])
    return np.array(out)
