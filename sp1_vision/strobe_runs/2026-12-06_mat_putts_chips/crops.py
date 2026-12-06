import json, os, sys, cv2, numpy as np
d = os.path.expanduser(sys.argv[1]); out = sys.argv[2]
r = json.load(open(d + "/result.json"))
rows = {}
for im in r["images"]:
    rows.setdefault(im["cam"], []).append(im)
files = {c: sorted(os.listdir("%s/raw/cam%d" % (d, c))) for c in (1, 2)}
k0 = int(r["images"][0]["k"])
H = 120
strips = []
for c in (1, 2):
    tiles = []
    for im in rows[c]:
        x, y, rad = im["circle_px"]
        best = None
        for f in files[c]:
            g = cv2.imread("%s/raw/cam%d/%s" % (d, c, f), 0)
            yy, xx = np.ogrid[:g.shape[0], :g.shape[1]]
            rr = np.hypot(xx - x, yy - y)
            sc = g[rr < 0.8 * rad].mean() - g[(rr > 1.2 * rad) & (rr < 1.6 * rad)].mean()
            if best is None or sc > best[0]:
                best = (sc, f, g)
        _, f, g = best
        x0, y0 = int(x) - 60, int(y) - 60
        p = np.zeros((H, H), np.uint8)
        sub = g[max(0, y0):y0 + H, max(0, x0):x0 + H]
        p[max(0, -y0):max(0, -y0) + sub.shape[0], max(0, -x0):max(0, -x0) + sub.shape[1]] = sub
        p = cv2.cvtColor(cv2.convertScaleAbs(p, alpha=2.0), cv2.COLOR_GRAY2BGR)
        cv2.circle(p, (60 + int(round(x)) - int(x), 60), int(round(rad)), (0, 255, 0) if im["status"] != "centre flagged" else (0, 0, 255), 1)
        cv2.putText(p, "%.4f %s %.1f" % (im["t"], f[4:9], im["loo_mm"] or -1), (2, 12), 0, 0.35, (0, 255, 255), 1)
        tiles.append(p)
    strips.append(np.hstack(tiles + [np.zeros((H, H, 3), np.uint8)] * (13 - len(tiles))))
cv2.imwrite(out, np.vstack(strips))
