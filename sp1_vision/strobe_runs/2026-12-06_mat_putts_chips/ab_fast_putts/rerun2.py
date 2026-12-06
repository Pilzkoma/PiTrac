"""Replay every recording with the code in cwd; one line per recording:
live status / replay status, speed, launch and direction of both."""
import sys, os, io, json, glob, contextlib
sys.path.insert(0, os.getcwd())
from sp1_vision import live_replay

pats = sys.argv[1:]
for d in sorted(sum((glob.glob(os.path.expanduser(p)) for p in pats), [])):
    try:
        live = json.load(open(d + "/result.json"))
    except Exception:
        live = {}
    shots = []
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            shots = live_replay.fast_replay(d, None, out=lambda s: None)
        except Exception as e:
            shots = [{"status": "ERROR %r" % e, "result": {}}]
    def fmt(res):
        la = (res or {}).get("launch") or {}
        return "%-46s v %5s hla %6s" % ((res or {}).get("status", "-")[:46],
            "%.2f" % la["speed_mps"] if la else "-", "%.2f" % la["direction_deg"] if la else "-")
    n_off = 0
    rep = None
    for s in shots:
        if str(s.get("status", "")).startswith("ERROR"):
            print("   ERROR", s["status"][:200], flush=True)
        if s.get("result", {}).get("launch") or rep is None:
            rep = s.get("result")
    tm = {}
    for s_ in shots:
        if s_.get("result") is rep:
            tm = s_.get("timing") or {}
    dump = os.environ.get("DUMP")
    if dump and rep:
        os.makedirs(dump, exist_ok=True)
        name = os.path.basename(os.path.dirname(d)) + "_" + os.path.basename(d)
        try:
            json.dump(rep, open(os.path.join(dump, name + ".json"), "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        except Exception as e:
            print("dump failed", e)
    if rep:
        n_off = sum(1 for im in rep.get("images", []) if im.get("status") == "off path")
    print("%s/%s\n   live   %s\n   replay %s  off-path %d  (%d cand) lat %s crop %s" % (
        os.path.basename(os.path.dirname(d)), os.path.basename(d), fmt(live), fmt(rep), n_off, len(shots), "%.2f" % tm["latency_s"] if "latency_s" in tm else "-", "%.2f" % tm["crop"] if "crop" in tm else "-"), flush=True)
