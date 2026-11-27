"""turn_series on the side-on series (disc axis across the line of sight,
along the flight): up_cam = -X of camera 1, so 'down' is camera 1 +X (the
cameras' right) and a positive turn is counterclockwise seen from the
cameras' right - the owner's direction (counterclockwise, disc face to the
right). turn_series labels this axis "the floor normal" in its report.
Scratch, no product change."""
import glob, os, sys
import cv2, numpy as np
sys.path.insert(0, ".")
from sp1_vision import turn_series as ts, stereo_geometry, mark_map, orientation_check as oc
S = sys.argv[1]
rig = stereo_geometry.load_rig(); mmap = mark_map.load_map()
def frame(pos, cam):
    fs = sorted(glob.glob(os.path.join(S, pos, "raw", cam, "t*.jpg")))
    return cv2.imread([f for f in fs if float(os.path.basename(f)[1:-4]) > 0.6][0], 0)
ball, _ = oc.find_ball(rig, frame("pos_000", "cam1"), frame("pos_000", "cam2"))
c1 = ball.xyz_m
up = (-1.0, 0.0, 0.0)                        # down = camera 1 +X = the cameras' right
print("ball at", np.round(1000 * c1, 1), "mm; axis tested: camera 1 +X (cameras' right)")
res = ts.run(S, rig, mmap, step=5, skip_s=0.5, up_cam=up)
ts.report(res)
