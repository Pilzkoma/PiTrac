#!/bin/sh
# Builds libjlm_native.so (cone_fit.cpp, positive.cpp) next to this script, on the Jetson:
#   sh sp1_vision/native/build.sh
# -ffp-contract=off: numpy rounds every operation; FMA contraction would
# not. -O3: gcc 10 vectorises the positive image's loops only there (0.69 ->
# 0.37 ms per tracking box, 2026-12-05); without -ffast-math it reorders no
# float operation, so the results stay numpy's. Without the library sp1_vision.native_lib.lib() is None and every
# user falls back to its Python code (cone_native, fast_track).
set -e
cd "$(dirname "$0")"
g++ -O3 -std=c++14 -ffp-contract=off -fPIC -shared -o libjlm_native.so cone_fit.cpp positive.cpp \
    $(pkg-config --cflags --libs opencv4)
rm -f libjlm_cone.so        # the cone fit's library before 2026-12-05
echo "built $(pwd)/libjlm_native.so"
