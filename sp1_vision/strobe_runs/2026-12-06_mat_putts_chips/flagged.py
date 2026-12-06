import json, sys, glob, os
for d in sorted(glob.glob(os.path.expanduser("~/shots/2026-12-06/*_putt"))) + sorted(glob.glob(os.path.expanduser("~/shots/2026-12-0[45]/*_putt"))):
    try:
        r = json.load(open(d + "/result.json"))
    except Exception as e:
        print(d, "no result", e); continue
    res = r.get("fast") or r.get("result") or r
    ims = res.get("images") or []
    st = res.get("status")
    if not ims:
        print(os.path.basename(os.path.dirname(d)), os.path.basename(d), st, "keys", list(r)[:8]); continue
    t0 = res.get("t_imp", 0)
    fl = [im for im in ims if im.get("status") == "centre flagged"]
    c1 = sum(1 for im in fl if im["cam"] in (1, "1", "cam1"))
    line = " ".join("%s%+.0f:%.1f" % ("a" if im["cam"] in (1,"1","cam1") else "b", 1000*(im["t"]-t0), im["loo_mm"] or -1) for im in ims)
    la = res.get("launch") or {}
    print(os.path.basename(os.path.dirname(d)), os.path.basename(d), (st or "")[:60], "n=%d flagged=%d (cam1 %d)" % (len(ims), len(fl), c1), "v=%s" % la.get("speed_mps"))
    print("   ", line)
