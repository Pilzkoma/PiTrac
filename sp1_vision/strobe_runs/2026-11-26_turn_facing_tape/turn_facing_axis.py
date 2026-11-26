"""turn_series on the facing series with the disc axis towards the cameras:
up_cam is set so that 'down' points from the ball to camera 1; a positive
turn is then counterclockwise seen from the cameras (the owner's direction),
and the folder names count positive. Scratch, no product change."""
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
up = tuple(c1 / np.linalg.norm(c1))          # down = -up = towards camera 1
print("ball at", np.round(1000 * c1, 1), "mm; axis tested: towards camera 1")
res = ts.run(S, rig, mmap, step=5, skip_s=0.5, up_cam=up)
ts.report(res)
