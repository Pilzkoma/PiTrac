import sys, numpy as np
sys.path.insert(0, r"d:\Users\lasse\Documents\JetsonLM")
exec(open(sys.argv[0].replace("dbg2", "dbg")).read().split("T = fast_track.Tracker")[0])
from sp1_vision import ball_pair
T = fast_track.Tracker
oc = T._confirm
def conf(self, k, c1s, c2s):
    t1, t2 = self.t_of(k, 1), self.t_of(k, 2)
    a = [c for c in c1s if self._left_spot(1, c) and self._seed_size(1, c)]
    b = [c for c in c2s if self._left_spot(2, c) and self._seed_size(2, c)]
    for h in self.pending:
        if h["k"] >= k: continue
        old = [fast_track._ray(self.rig, 1, h["c1"][:2]) + (h["t1"],), fast_track._ray(self.rig, 2, h["c2"][:2]) + (h["t2"],)]
        for c1 in a:
            for c2 in b:
                res, v, tl = self._anchored(old + [fast_track._ray(self.rig, 1, c1[:2]) + (t1,), fast_track._ray(self.rig, 2, c2[:2]) + (t2,)])
                xyz = self.rest + v * (t1 - tl)
                print("  confirm k%d<-h%d c1(%.0f,%.0f) c2(%.0f,%.0f) res %.1f mm v %.2f tl-tc %+.4f steep %s z %.3f inV %s rad %.2f ratio %.2f" % (
                    k, h["k"], c1[0], c1[1], c2[0], c2[1], 1000*res, np.linalg.norm(v), tl - self.t_cand, self._too_steep(v), xyz[2],
                    ball_pair._in_measurement_volume(xyz, in_flight=True), ball_pair._radius_error(self.rig, xyz, c1[2], c2[2]), c1[2]/c2[2]))
        print("   h%d c1 %s c2 %s" % (h["k"], np.round(h["c1"]), np.round(h["c2"])))
    return oc(self, k, c1s, c2s)
T._confirm = conf
res, tm = lr.fast_shot(rig, floor, info, got, prep, t_cand, "putt", lr.cone_executor())
print(res["status"])
