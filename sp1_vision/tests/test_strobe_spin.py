"""strobe_spin: rendered shots from frames to trajectory and spin.

Both cameras are rendered at their own flash times and poses on a dark
background (15), so each image is its own positive. The chip follows
controller ruling R2: it starts near X = -0.15 m, Z = 0.42 m and travels +X
(about 240 mm over the 7 periods), in view of both cameras throughout.
"""
import json
import math
import os
import io
import tempfile
import types
import unittest
from contextlib import redirect_stdout
from unittest import mock

import numpy as np

from sp1_vision import ball_track as bt
from sp1_vision import ball_orientation, mark_map, shot_times, spin_fit, stereo_geometry
from sp1_vision import strobe_shot
from sp1_vision import strobe_spin
from sp1_vision.tests.render_ball import render_ball

PERIOD = 0.010
RPM = 2.0 * math.pi / 60.0
R_INIT = spin_fit.exp_so3(np.array([0.4, -1.1, 0.7]))


def _on_roll_plane(floor, x, z):
    """Ball centre resting on the floor at camera-1 X, Z."""
    c = floor.roll_plane_point()
    up = floor.up
    y = (float(up @ c) - up[0] * x - up[2] * z) / up[1]
    return np.array([x, y, z])


class RenderedShots(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.mmap = mark_map.load_map()
        cls.floor = bt.Floor.default()

    def render(self, path, rot, info, n):
        """frames, grid for n periods; path(t) the centre and rot(t) the pose
        (map -> camera 1) at time t."""
        rig = self.rig
        f1, f2 = shot_times.flash_times_s(info)
        frames = {"cam1": [], "cam2": []}
        for k in range(n):
            t1, t2 = k * PERIOD + f1, k * PERIOD + f2
            img1 = render_ball(self.mmap, rig.k1, rig.d1, path(t1), rot(t1))
            p2 = rig.r @ path(t2) + rig.t_m
            img2 = render_ball(self.mmap, rig.k2, rig.d2, p2, rig.r @ rot(t2))
            frames["cam1"].append((img1, img1))
            frames["cam2"].append((img2, img2))
        return frames, [(k, k, k) for k in range(n)]

    def test_rendered_offset_chip(self):
        floor = self.floor
        up, e1 = floor.up, floor.basis()[:, 0]
        rest = _on_roll_plane(floor, -0.15, 0.42)
        t_l = -0.002
        speed, angle = 4.5, math.radians(30.0)
        v0 = speed * (math.cos(angle) * e1 + math.sin(angle) * up)
        s = np.cross(v0 / speed, up)
        s /= np.linalg.norm(s)
        omega = 2500.0 * RPM * s

        def path(t):
            tau = t - t_l
            return rest + v0 * tau - 0.5 * bt.G_MPS2 * up * tau * tau

        def rot(t):
            return spin_fit.exp_so3(omega * (t - t_l)) @ R_INIT

        info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)
        frames, grid = self.render(path, rot, info, 7)
        res = strobe_spin.analyse_shot(self.rig, self.mmap, frames, grid, info,
                                       rest, 0.004, floor)
        self.assertIsNotNone(res["track"], res.get("status"))
        self.assertEqual(res["info"]["model"], "flight")
        la = res["launch"]
        # the reported launch instant: the start (owner ruling 2026-11-24)
        self.assertAlmostEqual(la["t_s"], t_l, delta=0.002)
        v_true = v0 - bt.G_MPS2 * up * (la["t_s"] - t_l)
        self.assertLess(abs(la["speed_mps"] / np.linalg.norm(v_true) - 1.0), 0.02)
        true_angle = math.degrees(math.asin(float(v_true @ up) / np.linalg.norm(v_true)))
        self.assertLess(abs(la["launch_deg"] - true_angle), 1.0)
        self.assertLess(abs(la["launch_deg"] - 30.0), 1.0)

        spin = res["spin"]
        self.assertIsNone(spin.refusal, spin.refusal)
        comp = res["components"]
        self.assertGreater(comp["backspin_rpm"], 0.0)
        self.assertLess(abs(comp["backspin_rpm"] / 2500.0 - 1.0), 0.05)
        self.assertLess(abs(comp["sidespin_rpm"]), 150.0)
        # every pose that went into the spin is the rendered truth in camera
        # 1's frame - this is what catches a missing cam2 conversion (the
        # rig's ~0.8 deg would otherwise vanish into the fine fit)
        for p in spin.used:
            self.assertLess(ball_orientation.rotation_angle_deg(p.R, rot(p.t)), 0.5,
                            "pose %r" % p)
        self.assertEqual(set(p.cam for p in spin.used), {1, 2})

        statuses = [im["status"] for im in res["images"]]
        self.assertEqual(len(res["images"]), 14)
        self.assertGreaterEqual(statuses.count("oriented"), spin_fit.MIN_SPIN_POSES)
        for im in res["images"]:
            self.assertLess(im["loo_mm"], 0.8)

        # acceptance 1's comparison: stereo positions on the true path at the
        # cam1 instants agree with the ray fit
        f1 = shot_times.flash_times_s(info)[0]
        stereo = [(k * PERIOD + f1, k, path(k * PERIOD + f1)) for k in range(7)]
        # one wrong find_ball_pair hit in a kept period: fit_motion drops it (R18)
        stereo.insert(3, (3 * PERIOD + f1, 3, path(3 * PERIOD + f1) + [0.0, 0.04, 0.0]))
        cmp = strobe_spin.compare_stereo(res, stereo, floor)
        self.assertIsNone(cmp["refusal"])
        self.assertEqual(cmp["n_outliers"], 1)
        self.assertEqual(cmp["n_used"], 7)
        self.assertLess(abs(cmp["rays"]["speed_mps"] / cmp["stereo"]["speed_mps"] - 1), 0.01)
        self.assertLess(abs(cmp["rays"]["launch_deg"] - cmp["stereo"]["launch_deg"]), 0.3)
        self.assertLess(cmp["stereo_across_rms_mm"], 0.3)
        self.assertLess(max(p["from_rays_mm"] for p in cmp["points"]), 1.0)
        # offset trigger: no two images at one instant, no cone reference
        self.assertEqual(strobe_spin.cone_stereo_points(self.rig, res), [])
        self.assertEqual(cmp["cone"]["n_pairs"], 0)
        self.assertIsNotNone(cmp["cone"]["refusal"])
        res["compare"] = cmp

        # the results file and the sheet are written from this dict
        text = json.dumps(strobe_spin.result_json(res))
        self.assertIn("backspin_rpm", text)
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "sheet.jpg")
            self.assertTrue(strobe_spin.write_sheet(res, self.mmap, p))
            self.assertTrue(os.path.isfile(p))

    def test_rendered_simultaneous_putt_needs_max_rpm(self):
        floor = self.floor
        up, e1 = floor.up, floor.basis()[:, 0]
        rest = _on_roll_plane(floor, -0.12, 0.45)
        t_l = -0.003
        s0, decel = 1.2, 0.4
        axis = np.cross(up, e1)
        axis /= np.linalg.norm(axis)

        def dist(t):
            tau = t - t_l
            return s0 * tau - 0.5 * decel * tau * tau

        def path(t):
            return rest + dist(t) * e1

        def rot(t):
            return spin_fit.exp_so3(axis * dist(t) / bt.BALL_RADIUS_M) @ R_INIT

        frames, grid = self.render(path, rot, None, 10)
        res = strobe_spin.analyse_shot(self.rig, self.mmap, frames, grid, None,
                                       rest, 0.0, floor, putt_spin=True)
        self.assertEqual(res["info"]["model"], "rolling")
        self.assertIsNotNone(res["spin"].refusal)
        self.assertIsNone(res["components"])

        res = strobe_spin.analyse_shot(self.rig, self.mmap, frames, grid, None,
                                       rest, 0.0, floor, max_rpm=3000, putt_spin=True)
        spin = res["spin"]
        self.assertIsNone(spin.refusal, spin.refusal)
        self.assertIsNotNone(spin.assumption)
        true_rate = (s0 - decel * (spin.t0 - t_l)) / bt.BALL_RADIUS_M
        self.assertLess(abs(np.linalg.norm(spin.omega) / true_rate - 1.0), 0.10)

    def test_shot_window_puts_frames_on_the_grid(self):
        blank = np.full((800, 1280), 15, np.uint8)
        a1 = [0.30 + 0.02 * i + (0.008 if j else 0.0) for i in range(60) for j in (0, 1)]
        got = {1: [(t, blank) for t in a1], 2: [(t + 0.001, blank) for t in a1]}
        info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)
        t_imp = 0.70
        w = strobe_spin.shot_window(got, info, t_imp)
        first = [t for t in a1 if t >= t_imp - strobe_spin.FLIGHT_FROM_S][0]
        self.assertAlmostEqual(w["base"], first - 0.00095, places=9)
        n = len(w["frames"]["cam1"])
        self.assertEqual(n, len([t for t in a1 if t_imp - 0.02 <= t < t_imp + 0.6]))
        self.assertEqual(w["grid"], [(k, k, k) for k in range(n)])
        gray, positive = w["frames"]["cam2"][0]
        self.assertEqual(gray.shape, (800, 1280))
        self.assertEqual(positive.shape, (800, 1280))

    def test_clutter_only_is_never_a_shot(self):
        # R16: static highlights near the rest ball, in every frame of both
        # cameras, and no ball in flight: "no track" or "rejected", no spin
        floor, rig = self.floor, self.rig
        rest = _on_roll_plane(floor, -0.15, 0.42)
        spots = [rest + np.array([0.06, -0.01, 0.0]), rest + np.array([0.03, -0.05, 0.05]),
                 _on_roll_plane(floor, -0.05, 0.40)]
        img1 = np.full((800, 1280), 15, np.uint8)
        img2 = img1.copy()
        for q in spots:
            img1 = np.maximum(img1, render_ball(self.mmap, rig.k1, rig.d1, q, R_INIT))
            img2 = np.maximum(img2, render_ball(self.mmap, rig.k2, rig.d2,
                                                rig.r @ q + rig.t_m, rig.r @ R_INIT))
        n = 8
        frames = {"cam1": [(img1, img1)] * n, "cam2": [(img2, img2)] * n}
        res = strobe_spin.analyse_shot(rig, self.mmap, frames, [(k, k, k) for k in range(n)],
                                       None, rest, 0.0, floor, max_rpm=3000)
        self.assertTrue(res["status"].startswith(("no track: ", "rejected: ")), res["status"])
        self.assertIsNone(res["spin"])
        self.assertFalse(any(im["status"] == "oriented" for im in res["images"]))
        json.dumps(strobe_spin.result_json(res))

    def test_shot_gate(self):
        la = {"speed_mps": 4.0, "t_s": 0.003}
        self.assertIsNone(strobe_spin.shot_rejection(6, la, 0.0, 0.3))
        self.assertIn("images", strobe_spin.shot_rejection(5, la, 0.0, 0.3))
        self.assertIn("across rms", strobe_spin.shot_rejection(9, la, 0.0, 0.9))
        self.assertIn("cone", strobe_spin.shot_rejection(9, la, 0.0, None))
        self.assertIn("centre check", strobe_spin.shot_rejection(9, la, 0.0, 0.3, 4, 12))
        self.assertIsNone(strobe_spin.shot_rejection(9, la, 0.0, 0.3, 3, 12))
        self.assertIn("speed", strobe_spin.shot_rejection(
            9, {"speed_mps": 0.25, "t_s": 0.003}, 0.0, 0.3))
        self.assertIn("edge", strobe_spin.shot_rejection(
            9, {"speed_mps": 0.9, "t_s": -0.030}, 0.0, 0.3))

    def chip_rays(self, scatter_m, seed=3):
        """A chip's rays from both cameras (cam2 1 ms later, 7 periods), each
        moved scatter_m across at the ball in a random direction:
        (obs, rest, velocity of the true path at t)."""
        floor, rig = self.floor, self.rig
        up, e1 = floor.up, floor.basis()[:, 0]
        rest = _on_roll_plane(floor, -0.15, 0.42)
        v0 = 4.5 * (math.cos(math.radians(30)) * e1 + math.sin(math.radians(30)) * up)
        c2 = stereo_geometry.camera2_centre_in_camera1(rig)
        rng = np.random.RandomState(seed)
        obs = []
        for k in range(7):
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, c2, 0.001)):
                t = k * PERIOD + 0.00095 + dt
                tau = t + 0.002
                p = rest + v0 * tau - 0.5 * bt.G_MPS2 * up * tau * tau
                d = (p - origin) / np.linalg.norm(p - origin)
                a = np.cross(d, rng.normal(size=3))
                q = p + scatter_m * a / np.linalg.norm(a)
                obs.append(bt.Obs(t, cam, origin, q - origin, k=k))
        return obs, rest, lambda t: v0 - bt.G_MPS2 * up * (t + 0.002)

    def through_trajectory(self, obs, rest):
        """obs through strobe_spin.trajectory and the gate, started from a
        plain fit as associate would hand it over: (images, track, passing,
        rms, launch, rejection)."""
        start = bt.fit_track(obs, "flight", 0.0, self.floor, 0.0)
        images = [{"_ray": o, "status": None, "loo_mm": None, "across_mm": None}
                  for o in obs]
        fine, passing, rms, n_flagged = strobe_spin.trajectory(images, obs, start, self.floor)
        la = bt.launch(fine, rest)
        return (images, fine, passing, rms, la,
                strobe_spin.shot_rejection(len(passing), la, 0.0, rms, n_flagged, len(obs)))

    def test_shot_gate_on_ray_scatter(self):
        # R20: rays scattering ~1.5 mm across (clutter-like) are no shot,
        # ~0.3 mm (a real chip on the 2026-11-12 recording) is
        obs, rest, _v = self.chip_rays(0.0017)
        tr = bt.fit_track(obs, "flight", 0.0, self.floor, 0.0)
        rms = 1000.0 * float(np.sqrt(np.mean(bt.across_residuals_m(tr, obs) ** 2)))
        self.assertGreater(rms, 1.2)
        self.assertLess(rms, 1.8)
        why = strobe_spin.shot_rejection(14, bt.launch(tr, rest), 0.0, rms)
        self.assertIsNotNone(why)
        self.assertTrue(why.startswith("across rms"), why)
        # through trajectory: scattered throughout, it is not one track with
        # a bad image - peeling stops at MAX_FLAGGED_SHARE and the gate says so
        why = self.through_trajectory(obs, rest)[5]
        self.assertIsNotNone(why)
        self.assertIn("fail the centre check", why)
        obs, rest, _v = self.chip_rays(0.00035)
        _im, _tr, passing, rms, _la, why = self.through_trajectory(obs, rest)
        self.assertGreater(rms, 0.2)
        self.assertLess(rms, 0.4)
        self.assertEqual(len(passing), 14)
        self.assertIsNone(why)

    def test_one_bad_image_does_not_cost_the_shot(self):
        # R21, the reviewer's case: a clean chip (0.25 mm scatter) with one
        # cam1 image's ray moved 3 or 4 mm across - inside associate's 4 mm,
        # enough to push the whole fit's rms over 0.8 mm. The leave-one-out
        # check flags it, the track is refitted without it, the shot stays.
        for move in (0.003, 0.004):
            obs, rest, v_true = self.chip_rays(0.00025)
            bad = 6
            o = obs[bad]
            self.assertEqual(o.cam, 1)
            p = o.origin + o.direction * 0.45
            a = np.cross(o.direction, [0.0, 0.0, 1.0])
            obs[bad] = bt.Obs(o.t, o.cam, o.origin, p + move * a / np.linalg.norm(a) - o.origin,
                              k=o.k)
            images, fine, passing, rms, la, why = self.through_trajectory(obs, rest)
            self.assertIsNone(why, "moved %.0f mm: %s" % (move * 1000, why))
            self.assertEqual(images[bad]["status"], "centre flagged")
            self.assertEqual([im["status"] for k, im in enumerate(images) if k != bad],
                             [None] * 13)
            self.assertEqual(len(passing), 13)
            self.assertLess(rms, 0.4)
            true = float(np.linalg.norm(v_true(la["t_s"])))
            self.assertLess(abs(la["speed_mps"] / true - 1.0), 0.01)

    def moved(self, obs, i, offset_m):
        """obs with ray i re-aimed at its point 0.45 m out moved by offset_m."""
        o = obs[i]
        p = o.origin + o.direction * 0.45 + np.asarray(offset_m, float)
        obs = list(obs)
        obs[i] = bt.Obs(o.t, o.cam, o.origin, p - o.origin, k=o.k)
        return obs

    def test_a_ball_off_its_path_in_both_cameras_does_not_cost_the_shot(self):
        # 2026-12-06 mat putts: hard putts lost to the centre check had their
        # flagged images in pairs - both cameras off the track at the same
        # instant by the same amount (2.4 / 2.5 mm), the neighbours clean.
        # Two instants here (4 of 14 images, over MAX_FLAGGED_SHARE), the
        # ball 2.5 mm above its path: the images are right, the ball is off,
        # and the shot stays, the instants left out as "off path".
        obs, rest, v_true = self.chip_rays(0.00025)
        up = self.floor.up
        hop = [i for i, o in enumerate(obs) if o.k in (2, 4)]
        self.assertEqual(len(hop), 4)
        for i in hop:
            obs = self.moved(obs, i, 0.0025 * up)
        images, fine, passing, rms, la, why = self.through_trajectory(obs, rest)
        self.assertIsNone(why)
        self.assertEqual([images[i]["status"] for i in hop], ["off path"] * 4)
        self.assertEqual([im["status"] for i, im in enumerate(images) if i not in hop],
                         [None] * 10)
        self.assertEqual(len(passing), 10)
        self.assertLess(rms, 0.4)
        true = float(np.linalg.norm(v_true(la["t_s"])))
        self.assertLess(abs(la["speed_mps"] / true - 1.0), 0.01)

    def test_bad_centres_in_one_camera_still_fail_the_shot(self):
        # the same number of bad images, but each in one camera only (the
        # other camera's image of the instant clean): bad centres, not the
        # ball - over MAX_FLAGGED_SHARE the shot is rejected as before
        obs, rest, _v = self.chip_rays(0.00025)
        bad = [i for i, o in enumerate(obs) if (o.k, o.cam) in ((1, 1), (2, 2), (3, 1), (5, 2))]
        self.assertEqual(len(bad), 4)
        for i in bad:
            a = np.cross(obs[i].direction, [0.0, 0.0, 1.0])
            obs = self.moved(obs, i, 0.003 * a / np.linalg.norm(a))
        images, _f, _p, _r, _la, why = self.through_trajectory(obs, rest)
        self.assertIsNotNone(why)
        self.assertIn("fail the centre check", why)
        self.assertNotIn("off path", [im["status"] for im in images])

    def test_both_cameras_off_in_different_directions_is_not_off_path(self):
        # both images of an instant flagged, but each displaced its own way:
        # two bad centres, which the pair rule must not excuse
        obs, rest, _v = self.chip_rays(0.00025)
        up = self.floor.up
        for k in (2, 4):
            i1, i2 = [i for i, o in enumerate(obs) if o.k == k]
            obs = self.moved(obs, i1, 0.0025 * up)
            obs = self.moved(obs, i2, -0.0025 * up)
        images, _f, _p, _r, _la, why = self.through_trajectory(obs, rest)
        self.assertIsNotNone(why)
        self.assertNotIn("off path", [im["status"] for im in images])

    def test_off_path_instants_are_limited(self):
        # a track the ball leaves at most instants is not the ball's path:
        # off-path pairs plus bad images at most MAX_REMOVED_SHARE of the rays
        # (the two off-path instants of the case above, 4 of 14 rays, under
        # a limit of 3)
        obs, rest, _v = self.chip_rays(0.00025)
        up = self.floor.up
        for i, o in enumerate(obs):
            if o.k in (2, 4):
                obs = self.moved(obs, i, 0.0025 * up)
        with mock.patch.object(strobe_spin, "MAX_REMOVED_SHARE", 0.25):
            images, _f, passing, _r, _la, why = self.through_trajectory(obs, rest)
        self.assertIsNotNone(why)
        self.assertEqual(passing, [])

    def test_one_failing_shot_does_not_end_the_run(self):
        # R19: shot 1 raises, shot 2 is still analysed
        calls = []

        def one(args, rec, rig, mmap, floor, info, got, n, t_imp, ball0):
            calls.append(n)
            if n == 1:
                raise RuntimeError("boom")

        out = io.StringIO()
        ev = strobe_spin.strobe_event
        with tempfile.TemporaryDirectory() as d:
            with mock.patch.object(strobe_spin.strobe_shot, "load_raw", return_value={}):
                with mock.patch.object(ev, "find_rest_balls", return_value=[]):
                    with mock.patch.object(ev, "find_impacts",
                                           return_value=[(1.0, None), (2.0, None)]):
                        with mock.patch.object(strobe_spin, "analyse_recorded_shot",
                                               side_effect=one):
                            with redirect_stdout(out):
                                self.assertEqual(strobe_spin.main([d]), 0)
        self.assertEqual(calls, [1, 2])
        self.assertIn("shot 1 failed: RuntimeError: boom", out.getvalue())

    def test_the_shot_is_analysed_from_the_refined_rest_ball(self):
        # 2026-11-27c: the Hough rest ball lay up to 10 mm off in depth; the
        # shot starts from rest_ball's cone-fit position, the coarse one and
        # the note go into the report and the json
        seen = {}

        def shot(rig, mmap, frames, grid, info, rest_xyz, t_grid, floor, max_rpm=None,
                 rest_refined=None, putt_spin=None):
            seen["rest"] = np.asarray(rest_xyz, float)
            seen["refined"] = rest_refined
            return {"t_imp": t_grid, "rest_xyz": np.asarray(rest_xyz, float), "track": None,
                    "spin": None, "status": "no track: test", "n_obs": 0, "noise_frames": 0}

        ball0 = types.SimpleNamespace(xyz_m=np.array([-0.09, 0.10, 0.47]))
        fine = np.array([-0.09, 0.10, 0.46])
        args = types.SimpleNamespace(max_rpm=None, compare_stereo=False, sheet=False)
        out = io.StringIO()
        with tempfile.TemporaryDirectory() as d:
            with mock.patch.object(strobe_spin, "shot_window",
                                   return_value={"frames": {}, "grid": [], "base": 0.5}):
                with mock.patch.object(strobe_spin.rest_ball, "rest_position",
                                       return_value=(fine, "refined from test")) as rp:
                    with mock.patch.object(strobe_spin, "analyse_shot", side_effect=shot):
                        with redirect_stdout(out):
                            strobe_spin.analyse_recorded_shot(args, d, "rig", None, None, None,
                                                              {1: [], 2: []}, 1, 3.0, ball0)
            with open(os.path.join(d, "spin_shot1.json")) as fh:
                js = json.load(fh)
        self.assertEqual(rp.call_args[0][2], 3.0)          # the impact in recording time
        np.testing.assert_allclose(seen["rest"], fine)
        self.assertIs(seen["refined"], True)       # the chord may be drawn from it
        np.testing.assert_allclose(js["rest_hough_xyz"], ball0.xyz_m)
        self.assertEqual(js["rest_note"], "refined from test")
        self.assertIn("rest ball refined from test", out.getvalue())

    def test_a_free_rolling_track_is_launched_from_the_plane(self):
        # owner 2026-11-28 "nehmen wir Ebene": the free fit's start carries ~2
        # deg of vertical noise (putts starting into the floor, 2026-11-27c);
        # the launch is read from the same rays refitted on the rolling plane
        rig = stereo_geometry.load_rig()
        c2 = stereo_geometry.camera2_centre_in_camera1(rig)
        f = bt.Floor.default()
        B = f.basis()
        rest = f.roll_plane_point() + B @ np.array([-0.09, 0.46])
        d = np.array([np.cos(np.radians(3.0)), np.sin(np.radians(3.0))])
        path = lambda t: rest + B @ (d * (0.5 * t - 0.8 * t * t))
        rays = []
        for k in range(12):
            for cam, origin, dt in ((1, np.zeros(3), 0.0), (2, c2, 0.001)):
                t = 0.01 * k + dt
                p = path(t)
                r = float(np.linalg.norm(p - origin))
                rays.append(bt.Obs(t, cam, origin, (p - origin) / r, range_m=r, k=k))
        free = bt.fit_rolling(rays, 0.0, f.through(rest), 0.0, free=True)
        self.assertTrue(free.free)
        tr = strobe_spin.launch_track(free, rays)
        self.assertEqual((tr.model, tr.free), ("rolling", False))
        L = bt.launch(tr, rest)
        self.assertAlmostEqual(L["speed_mps"], 0.5, delta=0.005)
        self.assertAlmostEqual(L["launch_deg"], 0.0, places=6)
        plane = bt.fit_rolling(rays, 0.0, f.through(rest), 0.0, free=False)
        self.assertIs(strobe_spin.launch_track(plane, rays), plane)
        flight = types.SimpleNamespace(model="flight", free=False)
        self.assertIs(strobe_spin.launch_track(flight, rays), flight)
        self.assertIs(strobe_spin.launch_track(free, []), free)

    def test_spin_of_a_putt_is_fitted_on_the_rolling_phase(self):
        # 2026-11-18 putt 3: poses from +11 to +131 ms through slide -> roll,
        # one constant-deceleration rate overshot v/r by 12 % at the end
        # (the ball spins UP while it slides). Owner ruling 2026-11-24: only
        # poses at or after the track's switch go into the spin.
        track = types.SimpleNamespace(t_switch=0.100)
        posed = [(spin_fit.Pose(t, 1, k, np.eye(3)), {"t": t})
                 for k, t in enumerate((0.05, 0.09, 0.10, 0.12, 0.15))]
        fitted, sliding = strobe_spin.rolling_phase(posed, track)
        self.assertEqual([p.t for p, _ in fitted], [0.10, 0.12, 0.15])
        self.assertEqual([p.t for p, _ in sliding], [0.05, 0.09])
        fitted, sliding = strobe_spin.rolling_phase(posed, types.SimpleNamespace(t_switch=None))
        self.assertEqual(len(fitted), 5)
        self.assertEqual(sliding, [])

    def test_analyse_shot_leaves_the_sliding_poses_out(self):
        fine = types.SimpleNamespace(model="rolling", t_switch=0.100, floor=self.floor)
        images = [{"t": t, "status": None} for t in (0.05, 0.12, 0.15)]
        posed = [(spin_fit.Pose(im["t"], 1, k, np.eye(3)), im) for k, im in enumerate(images)]
        seen = []

        def fake_fit(poses, model, dt_pair_s=0.0, max_rpm=None):
            seen.extend(p.t for p in poses)
            return types.SimpleNamespace(used=list(poses), dropped=[], refusal=None,
                                         omega=None, coarse=None)

        launch = {"t_s": 0.0, "speed_mps": 1.0, "velocity": np.array([1.0, 0, 0])}
        rest = _on_roll_plane(self.floor, -0.15, 0.42)
        with mock.patch.object(bt, "associate", return_value=(fine, [], {"model": "rolling"})),              mock.patch.object(strobe_spin, "observations", return_value=([], 0)),              mock.patch.object(strobe_spin, "_cone_rays", return_value=(images, [])),              mock.patch.object(strobe_spin, "trajectory", return_value=(fine, [], 0.3, 0)),              mock.patch.object(bt, "launch", return_value=launch),              mock.patch.object(strobe_spin, "shot_rejection", return_value=None),              mock.patch.object(strobe_spin, "_orient", return_value=posed),              mock.patch.object(spin_fit, "fit_spin", side_effect=fake_fit):
            res = strobe_spin.analyse_shot(self.rig, self.mmap, {}, [], None,
                                           rest, 0.0, self.floor, putt_spin=True)
        self.assertEqual(seen, [0.12, 0.15])
        self.assertEqual([im.get("spin") for im in images],
                         ["sliding, not fitted", "used", "used"])
        self.assertEqual(res["status"], "spin")

    def test_a_rolling_shot_gets_no_spin_by_default(self):
        # owner 2026-11-29: a putt's spin plays no part (the simulator takes
        # speed and direction); orienting ~120 images per putt is skipped
        rest = _on_roll_plane(self.floor, -0.15, 0.42)
        qr = self.floor.basis().T @ (rest - self.floor.roll_plane_point())
        fine = bt.Track("rolling", np.concatenate([qr, [1.0, 0.0], [-0.5, 0.0]]), 0.0,
                        self.floor)
        images = [{"t": t, "status": None} for t in (0.05, 0.12, 0.15)]
        launch = {"t_s": 0.0, "speed_mps": 1.0, "velocity": np.array([1.0, 0, 0])}
        with mock.patch.object(bt, "associate", return_value=(fine, [], {"model": "rolling"})),                 mock.patch.object(strobe_spin, "observations", return_value=([], 0)),                 mock.patch.object(strobe_spin, "_cone_rays", return_value=(images, [])),                 mock.patch.object(strobe_spin, "trajectory", return_value=(fine, [], 0.3, 0)),                 mock.patch.object(bt, "launch", return_value=launch),                 mock.patch.object(strobe_spin, "shot_rejection", return_value=None),                 mock.patch.object(strobe_spin, "_orient") as orient:
            res = strobe_spin.analyse_shot(self.rig, self.mmap, {}, [], None,
                                           rest, 0.0, self.floor)
        orient.assert_not_called()
        self.assertIsNone(res["spin"])
        self.assertTrue(res["status"].startswith("rolling"), res["status"])
        out = io.StringIO()
        res.update(info={"cameras": {"cam1"}, "landed_at": None}, n_track_rays=0,
                   across_rms_mm=0.3,
                   fine_fit=True, launch=dict(launch, launch_deg=0.0, direction_deg=0.0))
        for im in res["images"]:
            im.update(cam=1, k=0, loo_mm=None, across_mm=None, orientation=None, spin=None)
        with redirect_stdout(out):
            strobe_spin.print_shot(1, res)          # the report copes with no spin
        self.assertIn("no spin for a rolling ball", out.getvalue())
        json.dumps(strobe_spin.result_json(res))

    def _projected_shot(self, path, times, dt2=0.0):
        """A res dict as analyse_shot leaves it: passing cone rays of exact
        projections of path(t) in both cameras (cam2 dt2 later)."""
        import cv2
        rig = self.rig
        rvec2, _ = cv2.Rodrigues(np.asarray(rig.r, float))
        images, rays = [], []
        for k, t in enumerate(times):
            for cam, tc in ((1, t), (2, t + dt2)):
                x = path(tc).reshape(1, 3)
                if cam == 1:
                    uv, _ = cv2.projectPoints(x, np.zeros(3), np.zeros(3), rig.k1, rig.d1)
                    rng, fx = float(np.linalg.norm(x)), rig.k1[0][0]
                else:
                    uv, _ = cv2.projectPoints(x, rvec2, np.asarray(rig.t_m, float),
                                              rig.k2, rig.d2)
                    x2 = np.asarray(rig.r, float) @ x.reshape(3) + np.asarray(rig.t_m, float).reshape(3)
                    rng, fx = float(np.linalg.norm(x2)), rig.k2[0][0]
                uv = uv.reshape(2)
                # radius consistent with the range, as the size term expects
                cone = [float(uv[0]), float(uv[1]), float(fx) * bt.BALL_RADIUS_M / rng]
                ray = bt.obs_from_pixel(rig, cam, cone[:2], cone[2], tc, k=k)
                images.append({"t": tc, "cam": cam, "k": k, "cone_px": cone, "_ray": ray})
                rays.append(ray)
        return {"images": images, "_rays": rays}

    def test_cone_stereo_points_triangulate_the_cone_centres(self):
        # acceptance 1's reference (owner, 2026-11-24): the passing cone
        # centres of both cameras at one instant, triangulated pairwise
        rest = _on_roll_plane(self.floor, -0.12, 0.50)
        v = np.array([1.5, 0.0, 0.1])

        def path(t):
            return rest + v * t

        times = [0.01 * k for k in range(6)]
        res = self._projected_shot(path, times)
        pts = strobe_spin.cone_stereo_points(self.rig, res)
        self.assertEqual([k for _, k, _ in pts], list(range(6)))
        for t, _k, x in pts:
            self.assertLess(float(np.linalg.norm(x - path(t))), 1e-5)
        # a flagged image (not among the passing rays) costs its period
        res["_rays"] = [r for r in res["_rays"] if not (r.k == 2 and r.cam == 2)]
        self.assertEqual([k for _, k, _ in strobe_spin.cone_stereo_points(self.rig, res)],
                         [0, 1, 3, 4, 5])
        # offset recording: cam2 1 ms later is not the same instant
        res = self._projected_shot(path, times, dt2=0.001)
        self.assertEqual(strobe_spin.cone_stereo_points(self.rig, res), [])

    def test_compare_judges_against_the_cone_reference(self):
        up, e1 = self.floor.up, self.floor.basis()[:, 0]
        rest = _on_roll_plane(self.floor, -0.15, 0.45)
        v0 = 4.0 * (math.cos(0.5) * e1 + math.sin(0.5) * up)

        def path(t):
            return rest + v0 * t - 0.5 * bt.G_MPS2 * up * t * t

        res = self._projected_shot(path, [0.01 * k for k in range(7)])
        res["track"] = bt.fit_track(res["_rays"], "flight", 0.0, self.floor)
        cone = strobe_spin.cone_stereo_points(self.rig, res)
        # no Hough positions at all (11-12 chip 2): the cone side still compares
        cmp = strobe_spin.compare_stereo(res, [], self.floor, cone)
        self.assertIsNotNone(cmp["refusal"])
        c = cmp["cone"]
        self.assertIsNone(c["refusal"])
        self.assertEqual(c["n_pairs"], 7)
        self.assertLess(abs(c["heading"]["speed_mps"] / cmp["rays"]["speed_mps"] - 1), 1e-3)
        self.assertLess(abs(c["heading"]["direction_deg"] - cmp["rays"]["direction_deg"]), 0.05)
        self.assertLess(c["across_rms_mm"], 0.05)
        self.assertEqual(len(c["points"]), 7)
        out = io.StringIO()
        with redirect_stdout(out):
            strobe_spin.print_compare(cmp, 0.0)
        self.assertIn("judged against the cone centres", out.getvalue())
        json.dumps(strobe_spin._plain(cmp))

    def _sunk_putt(self, rest):
        # a putt whose floor falls 2 mm below the plane through the rest
        # ball over 0.24 s (owner ruling 2026-11-24: rolling free of the plane)
        up, e1 = self.floor.up, self.floor.basis()[:, 0]

        def path(t):
            return (rest + e1 * (1.2 * t - 1.25 * t * t)
                    - up * 0.002 * (t / 0.24) ** 2)
        return path

    def test_trajectory_frees_the_plane_with_both_cameras(self):
        rest = _on_roll_plane(self.floor, -0.12, 0.45)
        path = self._sunk_putt(rest)
        res = self._projected_shot(path, [0.01 * k for k in range(25)], dt2=0.001)
        rays = res["_rays"]
        start = bt.fit_track(rays, "rolling", 0.0, self.floor, 0.0)
        for subset, free in ((rays, True), ([r for r in rays if r.cam == 1], False)):
            images = [{"_ray": o, "status": None, "loo_mm": None, "across_mm": None}
                      for o in subset]
            fine, passing, rms, _n = strobe_spin.trajectory(images, subset, start, self.floor)
            self.assertEqual(fine.free, free)
            if free:
                self.assertEqual(len(passing), 50)
                self.assertLess(rms, 0.01)
                self.assertLess(max(np.linalg.norm(fine.position(t) - path(t))
                                    for t in (0.0, 0.1, 0.2)), 1e-5)

    def test_compare_on_a_free_rolling_track(self):
        rest = _on_roll_plane(self.floor, -0.12, 0.45)
        path = self._sunk_putt(rest)
        res = self._projected_shot(path, [0.01 * k for k in range(25)])
        res["track"] = bt.fit_rolling(res["_rays"], 0.0, self.floor, 0.0, free=True)
        self.assertTrue(res["track"].free)
        cone = strobe_spin.cone_stereo_points(self.rig, res)
        c = strobe_spin.compare_stereo(res, [], self.floor, cone)["cone"]
        self.assertIsNone(c["refusal"])
        self.assertLess(c["across_rms_mm"], 0.05)
        self.assertLess(abs(c["heading"]["direction_deg"]
                            - strobe_spin.compare_stereo(res, [], self.floor, cone)
                            ["rays"]["direction_deg"]), 0.05)

    def test_no_ball_is_no_track(self):
        blank = np.full((800, 1280), 15, np.uint8)
        frames = {"cam1": [(blank, blank)] * 3, "cam2": [(blank, blank)] * 3}
        grid = [(k, k, k) for k in range(3)]
        rest = _on_roll_plane(self.floor, -0.15, 0.42)
        res = strobe_spin.analyse_shot(self.rig, self.mmap, frames, grid, None,
                                       rest, 0.0, self.floor)
        self.assertIsNone(res["track"])
        self.assertTrue(res["status"].startswith("no track: "), res["status"])
        self.assertEqual(res["images"], [])
        self.assertIsNone(res["spin"])
        json.dumps(strobe_spin.result_json(res))


if __name__ == "__main__":
    unittest.main()
