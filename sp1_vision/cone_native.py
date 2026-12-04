"""sphere_fit.refine_ball_cone compiled (sp1_vision/native/cone_fit.cpp).

Why (2026-12-04): a cone fit cost ~19 ms on the Jetson, two per tracked
period - most of a putt's per-period work, nearly all of it numpy's per-call
overhead on arrays of a few dozen values. The C++ port runs the same steps
(the Canny circle seed of frame_analysis.refine_ball, then sphere_fit's
cone passes); the contrast seed (frame_analysis.refine_ball_by_contrast,
rarely needed) stays in Python. 3.4 ms instead of 18.8 ms per fit. On 309
real ball images (2026-12-05) 301 of 305 fits equal Python's to 1e-9 px and
none refuses differently; the other four jump by up to 1.0 px because the
Python fit itself is discontinuous in its seed (a 1e-9 px nudge moves it by
p95 0.45 px, max 1.6 px, and flips 3 refusals) and the native seed differs
from Python's by ~1e-9 px (tests/test_cone_native.py). Python stays the
reference and the fallback: without the built library (sp1_vision/native/build.sh), with
constants that differ from the modules', or on an OpenCV error,
refine_ball_cone is sphere_fit's.
"""

import ctypes
import os

import numpy as np

from sp1_vision import frame_analysis as fa
from sp1_vision import sphere_fit

LIB_PATH = os.environ.get("JLM_CONE_LIB", os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                       "native", "libjlm_cone.so"))

# the compiled constants, in jlm_constants' order: (module, name)
CONSTANTS = ((fa, "REFINE_RADIAL_BAND"), (fa, "REFINE_MIN_EDGE_POINTS"), (fa, "REFINE_MAX_DRIFT"),
             (fa, "REFINE_ITERATIONS"), (fa, "REFINE_MAX_RADIUS_CHANGE"), (fa, "REFINE_ANGULAR_BINS"),
             (fa, "REFINE_TRIM_K"), (fa, "REFINE_TRIM_MIN_POINTS"), (sphere_fit, "MIN_HALF_ANGLE_RAD"),
             (sphere_fit, "ANGULAR_RAYS"), (sphere_fit, "RAY_STEP_PX"), (sphere_fit, "FIRST_BAND"),
             (sphere_fit, "NEXT_BAND_PX"), (sphere_fit, "LIMB_STRENGTH"),
             (sphere_fit, "MAX_OUTLINE_GAP_RAD"), (sphere_fit, "CONVERGED_PX"))

_state = {"lib": None, "tried": False}
_DBL3 = ctypes.c_double * 3


def _load():
    if not os.path.exists(LIB_PATH):
        return None
    try:
        lib = ctypes.CDLL(LIB_PATH)
    except OSError:
        return None
    u8p, dp = ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_double)
    i, d = ctypes.c_int, ctypes.c_double
    lib.jlm_refine_ball.argtypes = [u8p, i, i, i, d, d, d, dp]
    lib.jlm_refine_ball.restype = i
    lib.jlm_cone_passes.argtypes = [u8p, i, i, i, d, d, d, d, d, d, dp, dp, i, dp]
    lib.jlm_cone_passes.restype = i
    lib.jlm_limb_pixels.argtypes = [u8p, i, i, i, d, d, dp, d, dp, dp, i, dp, i]
    lib.jlm_limb_pixels.restype = i
    lib.jlm_constants.argtypes = [dp, i]
    lib.jlm_constants.restype = i
    return lib if _constants_of(lib) == _module_constants() else None


def _constants_of(lib):
    buf = (ctypes.c_double * 64)()
    n = lib.jlm_constants(buf, 64)
    return [float(buf[k]) for k in range(n)]


def _module_constants():
    return [float(getattr(m, name)) for m, name in CONSTANTS]


def _lib():
    if not _state["tried"]:
        _state["lib"], _state["tried"] = _load(), True
    return _state["lib"]


def available():
    return _lib() is not None


def describe():
    """Which cone fit runs, for the service log."""
    if _lib() is not None:
        return "native (%s)" % LIB_PATH
    if not os.path.exists(LIB_PATH):
        return "python (%s not built: sp1_vision/native/build.sh)" % LIB_PATH
    return "python (%s did not load or its constants differ from the modules')" % LIB_PATH


def constants_match():
    lib = _lib()
    return lib is not None and _constants_of(lib) == _module_constants()


def _dptr(a):
    """A float64 C-contiguous array's data as double*."""
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def _gray_args(frame):
    gray = fa._as_gray(np.asarray(frame))
    if gray.dtype != np.uint8 or gray.ndim != 2 or gray.strides[1] != 1:
        gray = np.ascontiguousarray(gray, dtype=np.uint8)
    ptr = gray.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))
    return gray, (ptr, gray.shape[0], gray.shape[1], gray.strides[0])


def refine_ball(frame, u, v, r):
    """frame_analysis.refine_ball, compiled; the Python one without the library."""
    lib = _lib()
    if lib is None:
        return fa.refine_ball(frame, u, v, r)
    gray, args = _gray_args(frame)
    out = _DBL3()
    got = lib.jlm_refine_ball(*args, float(u), float(v), float(r), out)
    if got < 0:
        return fa.refine_ball(frame, u, v, r)
    return (out[0], out[1], out[2]) if got == 1 else None


def refine_ball_cone(frame, u, v, r, K, dist):
    """sphere_fit.refine_ball_cone, compiled (module docstring)."""
    lib = _lib()
    if lib is None:
        return sphere_fit.refine_ball_cone(frame, u, v, r, K, dist)
    gray, args = _gray_args(frame)
    out = _DBL3()
    got = lib.jlm_refine_ball(*args, float(u), float(v), float(r), out)
    if got < 0:
        return sphere_fit.refine_ball_cone(frame, u, v, r, K, dist)
    circle = (out[0], out[1], out[2]) if got == 1 else fa.refine_ball_by_contrast(gray, u, v, r)
    su, sv, sr = (float(x) for x in (circle if circle is not None else (u, v, r)))
    K9 = np.ascontiguousarray(K, dtype=np.float64).reshape(9)
    D = np.ascontiguousarray(dist, dtype=np.float64).reshape(-1)
    got = lib.jlm_cone_passes(*args, su, sv, sr, float(u), float(v), float(r),
                              _dptr(K9), _dptr(D), len(D), out)
    if got < 0:
        return sphere_fit.refine_ball_cone(frame, u, v, r, K, dist)
    return (out[0], out[1], out[2]) if got == 1 else None
