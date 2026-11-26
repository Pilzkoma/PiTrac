"""Outer tape points seen whole by one camera only: cone fit seeded at a
given pixel (r 40) over N frames, median; then the ball centre as (a) the
ray met with the plane through band_mitte parallel to the default floor and
(b) the range from the cone radius (Obs.range_m) along the ray."""
import sys
import numpy as np
from sp1_vision import ball_track as bt, sphere_fit, stereo_geometry, strobe_spin as sp, triangulate
from sp1_vision import turn_series as ts
rig = stereo_geometry.load_rig()
R = "/home/brain/recordings/2026-11-26_tape/"
def cones(d, cam, u, v, n=40):
    K, dist = (rig.k1, rig.d1) if cam == 1 else (rig.k2, rig.d2)
    got = []
    for pr in ts._frame_pairs(d, 0.5, 2)[:n]:
        c = sphere_fit.refine_ball_cone(ts._read(pr[cam]), u, v, 40.0, K, dist)
        if c is not None:
            got.append(c)
    got = np.array(got)
    m = np.median(got, axis=0)
    return m, len(got), np.median(np.abs(got - m), axis=0)
m1, n1, _ = cones(R + "band_mitte", 1, 577, 597)
m2, n2, _ = cones(R + "band_mitte", 2, 751, 608)
mid = np.asarray(triangulate.triangulate_point(rig, m1[:2], m2[:2]), float)
floor = bt.Floor.default().through(mid)
print("mitte X %+.1f Y %+.1f Z %.1f mm (%d/%d cones)" % (*(1000 * mid), n1, n2))
for name, cam, u, v in (("band_links", 1, 1114, 586), ("band_rechts", 2, 231, 606)):
    m, n, mad = cones(R + name, cam, u, v)
    o = bt.obs_from_pixel(rig, cam, m[:2], m[2], 0.0)
    up = floor.up
    s = float((mid - o.origin) @ up) / float(o.direction @ up)
    p_plane = o.origin + s * o.direction
    p_size = o.origin + o.range_m * o.direction
    for tag, p in (("plane", p_plane), ("size ", p_size)):
        d = p - mid if name == "band_links" else mid - p
        h = sp.heading(d, floor)["direction_deg"]
        print("%-11s cam%d %2d cones r %.2f MAD %.2f/%.2f px  %s X %+7.1f Y %+6.1f Z %6.1f  line rechts->links dir %+.2f deg" % (
            name, cam, n, m[2], mad[0], mad[1], tag, *(1000 * p), h))
    # sensitivity: plane 1 mm higher
    s2 = float((mid - 0.001 * up - o.origin) @ up) / float(o.direction @ up)
    print("   1 mm floor height moves this point %.1f mm" % (1000 * np.linalg.norm((s2 - s) * o.direction)))
