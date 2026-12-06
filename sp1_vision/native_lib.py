"""The compiled helpers in sp1_vision/native (libjlm_native.so, built on the
Jetson by sp1_vision/native/build.sh), loaded once per process.

lib() is the ctypes library with every function's signature set, or None
when it is not built or does not load; each user then falls back to its
Python code (cone_native: the cone fit; fast_track.CropReference.positive:
the positive image). Calls through ctypes release the GIL.
"""

import ctypes
import os

import numpy as np

LIB_PATH = os.environ.get("JLM_NATIVE_LIB", os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                         "native", "libjlm_native.so"))

_state = {"lib": None, "tried": False}


def _load():
    if not os.path.exists(LIB_PATH):
        return None
    try:
        lib = ctypes.CDLL(LIB_PATH)
    except OSError:
        return None
    u8p, fp, dp = (ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_float),
                   ctypes.POINTER(ctypes.c_double))
    i, li, d = ctypes.c_int, ctypes.c_long, ctypes.c_double
    lib.jlm_refine_ball.argtypes = [u8p, i, i, i, d, d, d, dp]
    lib.jlm_refine_ball.restype = i
    lib.jlm_cone_passes.argtypes = [u8p, i, i, i, d, d, d, d, d, d, dp, dp, i, dp]
    lib.jlm_cone_passes.restype = i
    lib.jlm_limb_pixels.argtypes = [u8p, i, i, i, d, d, dp, d, dp, dp, i, dp, i]
    lib.jlm_limb_pixels.restype = i
    lib.jlm_constants.argtypes = [dp, i]
    lib.jlm_constants.restype = i
    lib.jlm_positive.argtypes = [u8p, li, fp, li, fp, li, i, i, d, d, d, u8p]
    lib.jlm_positive.restype = i
    # jlm_positive_ex (2026-12-06): optional, a library built before it
    # still loads and positive_ex falls back to Python
    if hasattr(lib, "jlm_positive_ex"):
        lib.jlm_positive_ex.argtypes = [u8p, li, fp, li, fp, li, i, i, d, d, d, d, u8p, dp]
        lib.jlm_positive_ex.restype = i
    return lib


def lib():
    if not _state["tried"]:
        _state["lib"], _state["tried"] = _load(), True
    return _state["lib"]


def positive(f8, a, b, ca, cb, min_top):
    """The box's positive image (fast_track._scaled_positive) compiled: f8
    the box of the uint8 frame, a / b the boxes of the float32 reference
    halves (views with any row stride), ca / cb the fit's coefficients.
    uint8 (h, w), or None without the library."""
    lb = lib()
    if lb is None:
        return None
    h, w = f8.shape
    if (f8.dtype != np.uint8 or a.dtype != np.float32 or b.dtype != np.float32 or a.shape != f8.shape
            or b.shape != f8.shape or f8.strides[1] != 1 or a.strides[1] != 4 or b.strides[1] != 4):
        return None
    out = np.empty((h, w), np.uint8)
    if h == 0 or w == 0:
        return out
    u8p, fp = ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_float)
    got = lb.jlm_positive(f8.ctypes.data_as(u8p), f8.strides[0], a.ctypes.data_as(fp), a.strides[0],
                          b.ctypes.data_as(fp), b.strides[0], h, w, float(ca), float(cb), float(min_top),
                          out.ctypes.data_as(u8p))
    return out if got == 0 else None


def positive_ex(f8, a, b, ca, cb, min_top, fixed_top=0.0):
    """positive with the scale's top given (fixed_top > 0) or measured as
    positive does: (uint8 (h, w), top used), or None without the library
    or its jlm_positive_ex."""
    lb = lib()
    if lb is None or not hasattr(lb, "jlm_positive_ex"):
        return None
    h, w = f8.shape
    if (f8.dtype != np.uint8 or a.dtype != np.float32 or b.dtype != np.float32 or a.shape != f8.shape
            or b.shape != f8.shape or f8.strides[1] != 1 or a.strides[1] != 4 or b.strides[1] != 4):
        return None
    out = np.empty((h, w), np.uint8)
    top = ctypes.c_double(0.0)
    u8p, fp = ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_float)
    got = lb.jlm_positive_ex(f8.ctypes.data_as(u8p), f8.strides[0], a.ctypes.data_as(fp), a.strides[0],
                             b.ctypes.data_as(fp), b.strides[0], h, w, float(ca), float(cb), float(min_top),
                             float(fixed_top), out.ctypes.data_as(u8p), ctypes.byref(top))
    return (out, top.value) if got == 0 else None
