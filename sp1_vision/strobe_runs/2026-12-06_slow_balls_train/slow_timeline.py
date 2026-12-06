#!/usr/bin/env python3
"""Slow balls under a free-running 1.4 ms train (100 us, 8 ms exposure):
pass 1 - motion timeline per camera at half resolution (memory-light).
    python3 slow_timeline.py /tmp/slowballs_2026-12-06
"""
import json, os, sys
import cv2
import numpy as np

d = sys.argv[1]
out = {}
for cam in ("cam1", "cam2"):
    names = sorted(os.listdir(os.path.join(d, "raw", cam)))
    prev = None
    rows = []
    for nm in names:
        buf = np.fromfile(os.path.join(d, "raw", cam, nm), np.uint8)
        im = cv2.imdecode(buf, cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if im is None:
            continue
        t = float(nm[1:-4])
        if prev is not None:
            df = cv2.absdiff(im, prev)
            moving = int((df > 25).sum())
            rows.append((t, moving, float(im.mean())))
        prev = im
    out[cam] = rows
    m = np.array([r[1] for r in rows])
    print(cam, len(rows), "frames; moving px median %d p99 %d max %d" % (np.median(m), np.percentile(m, 99), m.max()))
json.dump(out, open(os.path.join(d, "timeline.json"), "w"))
# bursts in cam1: frames with moving > 150 (half-res px), grouped when < 0.3 s apart
for cam in ("cam1", "cam2"):
    rows = out[cam]
    act = [(t, m) for t, m, _ in rows if m > 150]
    bursts = []
    for t, m in act:
        if bursts and t - bursts[-1][1] < 0.3:
            bursts[-1][1] = t; bursts[-1][2] = max(bursts[-1][2], m); bursts[-1][3] += 1
        else:
            bursts.append([t, t, m, 1])
    print(cam, "bursts:")
    for b in bursts:
        print("  %7.3f-%7.3f s  max %5d px  %3d frames" % tuple(b))
