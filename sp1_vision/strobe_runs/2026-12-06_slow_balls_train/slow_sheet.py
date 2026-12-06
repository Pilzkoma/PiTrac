#!/usr/bin/env python3
"""Contact sheet of one camera: frames from T0 to T1 every STEP s (or every frame if STEP=0),
thumb width W, optional crop x0,y0,x1,y1 (full-res px).
    python3 slow_sheet.py DIR cam1 T0 T1 STEP W OUT.png [x0,y0,x1,y1] [cols]
"""
import os, sys
import cv2, numpy as np
d, cam, t0, t1, step, w, outp = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6]), sys.argv[7]
crop = [int(v) for v in sys.argv[8].split(",")] if len(sys.argv) > 8 and sys.argv[8] != "-" else None
cols = int(sys.argv[9]) if len(sys.argv) > 9 else 10
names = sorted(os.listdir(os.path.join(d, "raw", cam)))
ts = [float(n[1:-4]) for n in names]
pick, nxt = [], t0
for n, t in zip(names, ts):
    if t0 <= t <= t1 and (step == 0 or t >= nxt):
        pick.append((n, t)); nxt = t + step
thumbs = []
for n, t in pick:
    im = cv2.imdecode(np.fromfile(os.path.join(d, "raw", cam, n), np.uint8), cv2.IMREAD_GRAYSCALE)
    if crop:
        im = im[crop[1]:crop[3], crop[0]:crop[2]]
    h = int(round(im.shape[0] * w / im.shape[1]))
    im = cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA)
    cv2.putText(im, "%.3f" % t, (3, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, 255, 1)
    thumbs.append(im)
rows = []
for i in range(0, len(thumbs), cols):
    r = thumbs[i:i + cols]
    r += [np.zeros_like(thumbs[0])] * (cols - len(r))
    rows.append(np.hstack(r))
cv2.imwrite(outp, np.vstack(rows))
print(len(thumbs), "thumbs ->", outp)
