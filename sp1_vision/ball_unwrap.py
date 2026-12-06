"""Perspective unwrap of the camera-facing cap of a ball onto a fixed-scale
sphere image.

Output pixel at offset (x, y) from the middle: theta = hypot(x, y) / R_OUT_PX
(radians of arc from the view axis w), phi = atan2(y, x).  The surface normal
there is n = cos(theta) w + sin(theta) (cos(phi) e1 + sin(phi) e2), and the
source pixel is the projection of centre + r n.  One output pixel is the same
arc length everywhere, so a mark keeps its true size near the limb.
Pixels beyond MAX_DEG, or whose source falls outside the frame, are invalid
and zero (never border-replicated).
"""
import math

import cv2
import numpy as np

from sp1_vision.mark_map import BALL_RADIUS_MM

R_OUT_PX = 100
PX_PER_MM = R_OUT_PX / BALL_RADIUS_MM
MAX_DEG = 70.0
_MARGIN_PX = 2.0
# half-size covers MAX_DEG along the axes; the exact middle is pixel
# CENTRE_PX (integer) in both x and y, offsets (x, y) are measured from it
CENTRE_PX = int(math.ceil(R_OUT_PX * math.radians(MAX_DEG))) + 1
_SIZE = 2 * CENTRE_PX + 1


# The frame's dark floor (BLACK_PERCENTILE of a subsample of the whole frame):
# the sensor/gain offset plus the least ambient. At the fixed V4L2 gain 50 it
# is ~23 grey (2026-11-29), at gain 0 ~8; mark_detect subtracts it before it
# compares ink with ball.
BLACK_PERCENTILE = 1.0


def black_level(gray):
    return float(np.percentile(gray[::4, ::4], BLACK_PERCENTILE))


class Unwrapped(object):
    def __init__(self, image, valid, theta_deg, basis, centre_cam_m, black=0.0):
        self.black = float(black)          # the source frame's dark floor (black_level)
        self.image = image
        self.valid = valid
        self.theta_deg = theta_deg
        self.basis = basis
        self.centre_cam_m = centre_cam_m
        self.centre_px = CENTRE_PX


def _basis(centre):
    w = -np.asarray(centre, float)
    w = w / np.linalg.norm(w)
    e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 - (e1 @ w) * w
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(w, e1)
    return np.vstack([w, e1, e2])


def _normals(basis, x, y):
    theta = np.hypot(x, y) / R_OUT_PX
    phi = np.arctan2(y, x)
    w, e1, e2 = basis
    st = np.sin(theta)
    return (np.cos(theta)[..., None] * w
            + (st * np.cos(phi))[..., None] * e1
            + (st * np.sin(phi))[..., None] * e2), theta


def _grid():
    """The output grid's constant part, computed once: theta (rad) and the
    three coefficients of n = a w + b e1 + c e2 at every pixel (the same
    expressions as _normals, so the normals are bit for bit the same), and
    the flat indices of the cap (theta <= MAX_DEG), the only pixels that are
    ever projected."""
    c = float(CENTRE_PX)
    ys, xs = np.mgrid[0:_SIZE, 0:_SIZE].astype(np.float64)
    x, y = xs - c, ys - c
    theta = np.hypot(x, y) / R_OUT_PX
    phi = np.arctan2(y, x)
    st = np.sin(theta)
    theta_deg = np.degrees(theta)
    cap = np.flatnonzero(theta_deg <= MAX_DEG)
    coeff = (np.cos(theta), st * np.cos(phi), st * np.sin(phi))
    return theta_deg, cap, tuple(np.ascontiguousarray(q.ravel()[cap]) for q in coeff)


_THETA_DEG, _CAP_IDX, _CAP_COEFF = _grid()


def _project(X, Y, Z, K, dist):
    """cv2.projectPoints of the points (X, Y, Z) (1-D arrays) with rvec =
    tvec = 0, in numpy: the same pinhole + distortion model (k1, k2, p1,
    p2[, k3[, k4, k5, k6[, s1..s4]]]; no tilt) with the operations in the
    same order. Terms whose coefficient is zero are left out, which changes
    no bit (they add 0.0 or divide by 1.0). From Python, projectPoints also
    fills its 2N x 15 Jacobian, which was most of its 0.15 s per unwrap on
    the Jetson."""
    K = np.asarray(K, float)
    k = np.zeros(14)
    d = np.asarray(dist, float).ravel()
    if d.size not in (4, 5, 8, 12):
        raise ValueError("distortion vector of %d coefficients is not supported" % d.size)
    k[:d.size] = d
    if np.all(Z != 0):
        z = 1.0 / Z
    else:
        z = np.where(Z != 0, 1.0 / np.where(Z != 0, Z, 1.0), 1.0)
    x = X * z
    y = Y * z
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    a1 = 2 * x * y
    a2 = r2 + 2 * x * x
    a3 = r2 + 2 * y * y
    cdist = 1 + k[0] * r2 + k[1] * r4 + k[4] * r6
    xd = x * cdist
    yd = y * cdist
    if k[5] or k[6] or k[7]:
        icdist2 = 1.0 / (1 + k[5] * r2 + k[6] * r4 + k[7] * r6)
        xd = xd * icdist2
        yd = yd * icdist2
    xd = xd + k[2] * a1 + k[3] * a2
    yd = yd + k[2] * a3 + k[3] * a1
    if k[8] or k[9] or k[10] or k[11]:
        xd = xd + k[8] * r2 + k[9] * r4
        yd = yd + k[10] * r2 + k[11] * r4
    return xd * K[0, 0] + K[0, 2], yd * K[1, 1] + K[1, 2]


# Points per chunk of the projection. Whole-cap temporaries (47k doubles,
# 375 kB) cost more in page faults than in arithmetic on the Jetson: glibc
# hands blocks that size out by mmap or trims them off the heap top on free,
# and _project took 25 ms instead of 4 (2026-12-06). 96 kB blocks stay on
# the heap.
_CHUNK = 12000


def unwrap(gray, K, dist, centre_cam_m):
    centre = np.asarray(centre_cam_m, float).reshape(3)
    basis = _basis(centre)
    r = BALL_RADIUS_MM / 1000.0
    h, wd = gray.shape[:2]
    # pixels off the cap map far outside the frame: border value 0, and
    # they are invalid (zeroed) anyway
    mx = np.full(_SIZE * _SIZE, -1000.0, np.float32)
    my = np.full(_SIZE * _SIZE, -1000.0, np.float32)
    valid = np.zeros(_SIZE * _SIZE, bool)
    for i0 in range(0, len(_CAP_IDX), _CHUNK):
        a, b, c = (q[i0:i0 + _CHUNK] for q in _CAP_COEFF)
        # n = a w + b e1 + c e2 and centre + r n, one component at a time
        # (the same operations as the (N,3) form, without numpy's slow
        # 3-long inner loops)
        X, Y, Z = (centre[i] + r * (a * basis[0, i] + b * basis[1, i] + c * basis[2, i])
                   for i in range(3))
        u, v = _project(X, Y, Z, K, dist)
        idx = _CAP_IDX[i0:i0 + _CHUNK]
        mx[idx] = u
        my[idx] = v
        valid[idx] = ((u >= _MARGIN_PX) & (u <= wd - 1 - _MARGIN_PX)
                      & (v >= _MARGIN_PX) & (v <= h - 1 - _MARGIN_PX))
    img = cv2.remap(gray, mx.reshape(_SIZE, _SIZE), my.reshape(_SIZE, _SIZE), cv2.INTER_CUBIC,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    valid = valid.reshape(_SIZE, _SIZE)
    img = np.where(valid, img, 0).astype(np.uint8)
    return Unwrapped(img, valid, _THETA_DEG.copy(), basis, centre, black_level(gray))


def normal_at(u, x, y):
    n, _ = _normals(u.basis, np.array(float(x)), np.array(float(y)))
    return n / np.linalg.norm(n)


def tangent_at(u, x, y, dx, dy):
    """Unit tangent on the sphere for an unwrapped direction (dx, dy)."""
    eps = 1e-3
    d = np.array([dx, dy], float)
    d = d / np.linalg.norm(d)
    n0 = normal_at(u, x, y)
    n1 = normal_at(u, x + eps * d[0], y + eps * d[1])
    t = n1 - n0
    t = t - (t @ n0) * n0
    return t / np.linalg.norm(t)


def centre_from_circle(K, dist, uv, radius_px):
    """Monocular ball centre from its circle (range = fx r / radius_px)."""
    K = np.asarray(K, float)
    p = cv2.undistortPoints(np.array([[uv]], dtype=np.float64), K,
                            np.asarray(dist, float)).reshape(2)
    ray = np.array([p[0], p[1], 1.0])
    ray /= np.linalg.norm(ray)
    rng = K[0, 0] * (BALL_RADIUS_MM / 1000.0) / float(radius_px)
    return ray * rng
