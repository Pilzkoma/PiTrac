import sys
sys.path.insert(0, r"d:\Users\lasse\Documents\JetsonLM")
from sp1_vision import live_replay as lr, fast_analysis, fast_track, stereo_geometry, ball_track, shot_times, strobe_shot, strobe_event
rig = stereo_geometry.load_rig(); floor = ball_track.Floor.default()
rec = sys.argv[1]; t_cand = float(sys.argv[2]); tp = float(sys.argv[3])
info = shot_times.load_trigger_info(rec); got = strobe_shot.load_raw(rec)
t1, b1 = strobe_event.nearest(got[1], 0.5); t2, b2 = strobe_event.nearest(got[2], t1)
objs, amb = strobe_event.rest_sample(rig, b1, b2)
prep = fast_analysis.prepare(rig, got, tp, objs[0].xyz_m)
T = fast_track.Tracker
ob, ou, oh = T.boxes, T.update, T._hypotheses
def boxes(self, k):
    b = ob(self, k); self._dbg_box = b; return b
def update(self, k, cands):
    st = self.state
    hyp_before = len(self.pending) if hasattr(self, "pending") else 0
    r = ou(self, k, cands)
    print("k %3d t1-tc %+.3f state %s->%s box1 %s box2 %s" % (k, self.t_of(k, 1) - self.t_cand, st, self.state, self._dbg_box.get(1), self._dbg_box.get(2)))
    for cam in (1, 2):
        cs = cands.get(cam) or []
        print("   cam%d %d circles: %s" % (cam, len(cs), " ".join("(%.0f,%.0f,r%.0f%s%s)" % (c[0], c[1], c[2], "" if self._left_spot(cam, c) else " nl", "" if self._seed_size(cam, c) else " sz") for c in cs[:10])))
    print("   pending %d  accepted %d  rest_uv %s r %s" % (len(getattr(self, "pending", [])), len(r), {c: tuple(int(x) for x in self._rest_uv[c]) for c in (1,2)}, {c: round(self._rest_r[c],1) for c in (1,2)}))
    return r
def hyp(self, k, c1s, c2s):
    out = oh(self, k, c1s, c2s)
    for h in out: print("   hyp k%d v %.2f m/s score %.2f x1-rest %.0f mm" % (k, (h["v"]**2).sum()**.5, h["score"], 1000*((h["x1"]-self.rest)**2).sum()**.5))
    return out
T.boxes, T.update, T._hypotheses = boxes, update, hyp
res, tm = lr.fast_shot(rig, floor, info, got, prep, t_cand, "putt", lr.cone_executor())
print(res["status"], res.get("tracker"))
