#!/usr/bin/env python3
"""Rest-ball patch over time (cam1): mean of a 30x30 patch round X,Y, reduced decode.
Prints the times where the patch drops (ball leaves) and rises (ball placed)."""
import os, sys
import cv2, numpy as np
d, cam, x, y = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
names = sorted(os.listdir(os.path.join(d, "raw", cam)))
vals = []
for n in names:
    im = cv2.imdecode(np.fromfile(os.path.join(d, "raw", cam, n), np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
    p = im[y // 2 - 8:y // 2 + 8, x // 2 - 8:x // 2 + 8]
    vals.append((float(n[1:-4]), float(p.mean())))
v = np.array(vals)
np.save(os.path.join(d, "rest_%s.npy" % cam), v)
# smooth over 5 frames, report level per 0.25 s
for lo in np.arange(0, 76, 0.25):
    s = v[(v[:, 0] >= lo) & (v[:, 0] < lo + 0.25), 1]
    if len(s):
        print("%6.2f %5.0f %5.0f" % (lo, s.min(), s.max()), end="   " if int(lo * 4) % 6 != 5 else "\n")
