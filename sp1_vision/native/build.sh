#!/bin/sh
# Builds libjlm_cone.so (cone_fit.cpp) next to this script, on the Jetson:
#   sh sp1_vision/native/build.sh
# -ffp-contract=off: numpy rounds every operation; FMA contraction would
# not (cone_fit.cpp header). Without the library sp1_vision.cone_native
# falls back to the Python cone fit.
set -e
cd "$(dirname "$0")"
g++ -O2 -std=c++14 -ffp-contract=off -fPIC -shared -o libjlm_cone.so cone_fit.cpp \
    $(pkg-config --cflags --libs opencv4)
echo "built $(pwd)/libjlm_cone.so"
