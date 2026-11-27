"""The four 2026-11-27c putts through the new code: rest_ball.rest_position on
the copied rest frames, the json's cone rays refitted (strobe_spin.trajectory
as in the run, plus plane and free), ball_track.launch with the chord.
Direction against the tape (+ towards the cameras) and as strobe_spin reports it."""
import glob, json, os, sys, types
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
from sp1_vision import ball_track as bt, rest_ball, stereo_geometry, strobe_shot, strobe_spin as sp
TAPE_U = np.array([-0.999876, 0.007467, -0.013861])
TAPE_C = np.array([-41.3, 125.6, 462.9]) / 1000
rig = stereo_geometry.load_rig()
got = {}
for cam in (1, 2):
    fs = sorted(glob.glob(os.path.join(HERE, "rest_frames", "raw", "cam%d" % cam, "*.jpg")))
    got[cam] = [(float(os.path.basename(f)[1:-4]), np.fromfile(f, np.uint8)) for f in fs]
NAMES = {1: "putt 1 (34.5 cm)", 6: "putt 2 (36.7 cm)", 8: "putt 3 (29.5 cm)", 11: "putt 4 (58 cm)"}
for s in (1, 6, 8, 11):
    d = json.load(open(os.path.join(HERE, "putts_c", "spin_shot%d.json" % s)))
    hough = np.array(d["rest_xyz"])
    rest, note = rest_ball.rest_position(rig, got, d["t_impact_recording_s"], hough)
    print("%s: rest %s" % (NAMES[s], note))
    f0 = bt.Floor.default().through(rest); up = f0.up
    images, rays = [], []
    for im in d["images"]:
        if im["cone_px"]:
            r = bt.obs_from_pixel(rig, im["cam"], im["cone_px"][:2], im["cone_px"][2], im["t"], k=im["k"])
            images.append({"_ray": r, "status": None}); rays.append(r)
    tr = d["track"]
    stub = types.SimpleNamespace(model=tr["model"], t0=tr["t0"], floor=f0)
    fine, passing, rms, nf = sp.trajectory(images, rays, stub, f0)
    u = TAPE_U - (TAPE_U @ up) * up; u /= np.linalg.norm(u)
    w = np.cross(up, u)
    if w @ (-TAPE_C) < 0: w = -w
    for name, track in (("run's fit (%s)" % ("free" if fine.free else "plane"), fine),
                        ("plane", bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=False)),
                        ("free", bt.fit_rolling(passing, tr["t0"], f0, 0.0, free=True))):
        la = bt.launch(track, rest)
        v = la["velocity"]; vh = v - (v @ up) * up
        if vh @ u < 0: uu = -u
        else: uu = u
        tape = np.degrees(np.arctan2(vh @ w, vh @ uu))
        print("   %-17s %.2f m/s  launch %+5.1f deg  direction %+6.2f deg (camera 1 X)  %+6.2f deg against the tape  t_s %+.1f ms" % (
            name, la["speed_mps"], la["launch_deg"], la["direction_deg"], tape, 1000 * (la["t_s"] - d["t_imp"])))
    old = d["launch"]
    print("   (run 2026-11-27c: %.2f m/s, direction %+.1f deg)" % (old["speed_mps"], old["direction_deg"]))
