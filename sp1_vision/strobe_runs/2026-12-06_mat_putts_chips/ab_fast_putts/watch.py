import cv2, numpy as np, os, sys
sys.path.insert(0, r"d:\Users\lasse\Documents\JetsonLM")
from sp1_vision import strobe_event as se
for d in sys.argv[1:]:
    p = os.path.join(d, "raw", "cam1"); fs = sorted(os.listdir(p))
    im = cv2.imread(os.path.join(p, fs[0]), 0)
    bl = cv2.blur(im.astype(np.float32), (41, 41)); bl[:400] = 0
    _, _, _, (u, v) = cv2.minMaxLoc(bl); r = 44.0
    rows = []
    b0, l0 = se.ball_view(np.fromfile(os.path.join(p, fs[0]), np.uint8), u, v, r)
    for f in fs:
        pr, lk = se.ball_view(np.frombuffer(open(os.path.join(p, f), "rb").read(), np.uint8), u, v, r)
        rows.append((float(f[1:-4]), pr, float(lk @ l0)))
    a = np.array(rows)
    print("%s ball u%.0f v%.0f r%.0f  base %.1f" % (d, u, v, r, b0))
    gone = [(t, pr, lk) for t, pr, lk in rows if pr < 0.5 * b0 or lk < 0.5]
    print("  presence min/med %.1f/%.1f  look min/med %.2f/%.2f  gone frames %d" % (a[:,1].min(), np.median(a[:,1]), a[:,2].min(), np.median(a[:,2]), len(gone)))
    for g in gone[:8]: print("   gone t=%.3f pres %.1f look %.2f" % g)
