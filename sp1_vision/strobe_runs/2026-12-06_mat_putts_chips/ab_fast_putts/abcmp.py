import re, sys
def parse(p):
    out, name, live = {}, None, None
    for line in open(p, encoding="utf-8"):
        if re.match(r"^2026-\d\d-\d\d/", line) or re.match(r"^candidates?/|^\d{4}-", line):
            name = line.strip(); continue
        m = re.match(r"\s+(live|replay)\s+(.{46}) v\s+(\S+) hla\s+(\S+)(.*)", line)
        if not m or name is None: continue
        kind, st, v, h, rest = m.groups()
        d = {"st": st.strip(), "v": None if v == "-" else float(v), "h": None if h == "-" else float(h)}
        lm = re.search(r"lat (\S+) crop (\S+)", rest)
        if lm:
            d["lat"] = None if lm.group(1) == "-" else float(lm.group(1)); d["crop"] = None if lm.group(2) == "-" else float(lm.group(2))
        out.setdefault(name, {})[kind] = d
    return out
o, n = parse(sys.argv[1]), parse(sys.argv[2])
def cls(d):
    st = d["st"]
    if d["v"] is not None and not st.startswith("rejected") and not st.startswith("no track"): return "sent"
    if st.startswith("rejected"): return "rejected"
    return "none"
same = diff = 0; lat_o, lat_n, cr_o, cr_n = [], [], [], []
for k in sorted(set(o) | set(n)):
    a, b = o.get(k, {}).get("replay"), n.get(k, {}).get("replay")
    if a is None or b is None:
        print("MISSING", k, a is None, b is None); continue
    ca, cb = cls(a), cls(b)
    if a.get("lat") is not None and b.get("lat") is not None and ca == cb == "sent":
        lat_o.append(a["lat"]); lat_n.append(b["lat"]); cr_o.append(a["crop"]); cr_n.append(b["crop"])
    dv = (a["v"] is not None and b["v"] is not None and abs(a["v"] - b["v"]) > 0.05 * a["v"])
    dh = (a["h"] is not None and b["h"] is not None and abs(a["h"] - b["h"]) > 0.5)
    if ca != cb or dv or dh:
        diff += 1
        print("%-40s %-8s -> %-8s | old %s v %s hla %s lat %s | new %s v %s hla %s lat %s" % (k, ca, cb, a["st"][:28], a["v"], a["h"], a.get("lat"), b["st"][:28], b["v"], b["h"], b.get("lat")))
    else:
        same += 1
import statistics as s
print("same %d, changed %d" % (same, diff))
if lat_o:
    print("both sent: %d  latency median old %.2f new %.2f, max old %.2f new %.2f; crop median old %.2f new %.2f" % (
        len(lat_o), s.median(lat_o), s.median(lat_n), max(lat_o), max(lat_n), s.median(cr_o), s.median(cr_n)))
    dl = sorted(b - a for a, b in zip(lat_o, lat_n)); print("latency new-old: median %+.2f, p90 %+.2f, max %+.2f" % (s.median(dl), dl[int(0.9 * len(dl))], dl[-1]))
