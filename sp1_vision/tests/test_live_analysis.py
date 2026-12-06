"""live_analysis: the strobe_spin pipeline on the live (short) window
(live shots design 2026-11-30, "Fast analysis").

A rendered offset chip as a recording would hold it: raw JPEGs per camera
with arrival times (flash + a constant latency), the ball at rest before the
impact (the positive reference window) and in flight after it."""

import math
import unittest

import cv2
import numpy as np

from sp1_vision import ball_track as bt
from sp1_vision import live_analysis, mark_map, shot_times, spin_fit, stereo_geometry
from sp1_vision import strobe_shot, strobe_spin
from sp1_vision.tests.render_ball import render_ball
from sp1_vision.tests.test_strobe_spin import R_INIT, RPM, _on_roll_plane

PERIOD = 0.010
LATENCY = 0.014          # arrival - flash, the same for both cameras


def jpeg(img):
    ok, buf = cv2.imencode(".jpg", np.clip(img, 0, 255).astype(np.uint8),
                           [cv2.IMWRITE_JPEG_QUALITY, 95])
    return buf.reshape(-1)


class RenderedRecording(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rig = stereo_geometry.load_rig()
        cls.mmap = mark_map.load_map()
        cls.floor = bt.Floor.default()
        floor = cls.floor
        up, e1 = floor.up, floor.basis()[:, 0]
        cls.rest = _on_roll_plane(floor, -0.15, 0.42)
        cls.t_l = 0.0
        speed, angle = 4.5, math.radians(30.0)
        cls.v0 = speed * (math.cos(angle) * e1 + math.sin(angle) * up)
        s = np.cross(cls.v0 / speed, up)
        s /= np.linalg.norm(s)
        omega = 2500.0 * RPM * s
        rest, v0, t_l = cls.rest, cls.v0, cls.t_l

        def path(t):
            tau = max(t - t_l, 0.0)
            return rest + v0 * tau - 0.5 * bt.G_MPS2 * up * tau * tau

        def rot(t):
            return spin_fit.exp_so3(omega * max(t - t_l, 0.0)) @ R_INIT

        cls.info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)
        f1, f2 = shot_times.flash_times_s(cls.info)
        rig = cls.rig
        got = {1: [], 2: []}
        still = {}
        for k in range(-120, 60):
            for cam, f in ((1, f1), (2, f2)):
                t = k * PERIOD + f
                if t < t_l and cam in still:
                    buf = still[cam]
                else:
                    if cam == 1:
                        img = render_ball(cls.mmap, rig.k1, rig.d1, path(t), rot(t))
                    else:
                        img = render_ball(cls.mmap, rig.k2, rig.d2, rig.r @ path(t) + rig.t_m,
                                          rig.r @ rot(t))
                    buf = jpeg(img)
                    if t < t_l:
                        still[cam] = buf
                got[cam].append((t + LATENCY, buf))
        cls.got = got
        cls.t_imp = 0.004 + LATENCY          # recording time, as find_impacts reports it

    def analyse(self, mode):
        return live_analysis.analyse_window(self.rig, self.mmap, self.floor, self.info, self.got,
                                            self.t_imp, self.rest, True, mode)

    def test_short_window_matches_the_full_window(self):
        live = self.analyse("short")
        w = strobe_spin.shot_window(self.got, self.info, self.t_imp)
        full = strobe_spin.analyse_shot(self.rig, self.mmap, w["frames"], w["grid"], self.info,
                                        self.rest, self.t_imp - w["base"], self.floor)
        self.assertEqual(live["status"], "spin", live["status"])
        self.assertEqual(full["status"], "spin", full["status"])
        a, b = live["launch"], full["launch"]
        self.assertLess(abs(a["speed_mps"] / b["speed_mps"] - 1.0), 0.01)
        self.assertLess(abs(a["launch_deg"] - b["launch_deg"]), 0.5)
        self.assertLess(abs(a["direction_deg"] - b["direction_deg"]), 0.5)
        self.assertLess(abs(live["components"]["backspin_rpm"] / full["components"]["backspin_rpm"]
                            - 1.0), 0.03)
        self.assertLess(abs(a["speed_mps"] / 4.5 - 1.0), 0.02)
        self.assertEqual(live["mode"], "short")
        self.assertAlmostEqual(live["t_impact_recording_s"], self.t_imp)
        self.assertEqual(set(live["timing"]), {"window", "analyse"})

    def test_replay_finds_the_rendered_chip(self):
        import json
        import os
        import tempfile
        from sp1_vision import live_replay
        with tempfile.TemporaryDirectory() as d:
            strobe_shot.save_raw(d, self.got, -1.5)          # names from 0: load_raw sorts by name
            with open(os.path.join(d, "trigger.json"), "w") as fh:
                json.dump(self.info, fh)
            lines = []
            shots = live_replay.replay(d, mode="short", compare=True, out=lines.append)
        self.assertEqual(len(shots), 1, "\n".join(lines))
        (s,) = shots
        self.assertAlmostEqual(s["t_imp"] - 1.5, self.t_imp, delta=0.012)
        self.assertTrue(s["sendable"], s["status"])
        self.assertEqual(s["spin_source"], "measured")
        self.assertLess(abs(s["ball"]["Speed"] / (4.5 * 2.2369363) - 1.0), 0.02)
        self.assertEqual(s["verdict"], "PASS", s.get("why"))
        self.assertGreater(s["latency_s"], live_analysis.flight_s("short"))
        self.assertTrue(any("PASS" in line for line in lines))

    def test_fast_replay_sends_the_rendered_chip(self):
        """live_replay --fast: the live fast path over the recording, judged
        against the reference (fast live analysis design 2026-12-01)."""
        import json
        import os
        import tempfile
        from sp1_vision import live_replay
        with tempfile.TemporaryDirectory() as d:
            strobe_shot.save_raw(d, self.got, -1.5)
            with open(os.path.join(d, "trigger.json"), "w") as fh:
                json.dump(self.info, fh)
            lines = []
            shots = live_replay.fast_replay(d, mode="short", compare=True, out=lines.append)
        sent = [s for s in shots if s["sendable"]]
        self.assertEqual(len(sent), 1, "\n".join(lines))
        (s,) = sent
        self.assertAlmostEqual(s["t_cand"] - 1.5, self.t_imp, delta=0.012)
        self.assertEqual(s["spin_source"], "estimated")
        self.assertLess(abs(s["ball"]["Speed"] / (4.5 * 2.2369363) - 1.0), 0.02)
        self.assertEqual(s["verdict"], "PASS", s.get("why"))
        self.assertIn("lag_s", s["timing"])
        self.assertTrue(any(line.startswith("acceptance fast:") for line in lines), lines)

    def _moved_ball_recording(self):
        """(got, shift, b_xyz): a ball put down at B, picked up, put down at
        A and hit from there; shift moves the chip's times."""
        rig = self.rig
        b_xyz = self.rest + np.array([0.12, 0.0, 0.02])
        f1, f2 = shot_times.flash_times_s(self.info)
        b1 = jpeg(render_ball(self.mmap, rig.k1, rig.d1, b_xyz, R_INIT))
        b2 = jpeg(render_ball(self.mmap, rig.k2, rig.d2, rig.r @ b_xyz + rig.t_m, rig.r @ R_INIT))
        empty = jpeg(np.full((800, 1280), 15, np.uint8))
        # first put down at B, picked up, then put down at A (the old spot B
        # never shows a ball again) and hit from there
        a1, a2 = self.got[1][0][1], self.got[2][0][1]
        segments = [((b1, b2), 1.5), ((empty, empty), 0.3), ((a1, a2), 2.0)]
        got, t0 = {1: [], 2: []}, self.got[1][0][0]
        t = t0
        for (c1, c2), dur in segments:
            for k in range(int(round(dur / PERIOD))):
                got[1].append((t + k * PERIOD, c1))
                got[2].append((t + k * PERIOD + (f2 - f1), c2))
            t += dur
        shift = t - t0
        for cam in (1, 2):
            got[cam] += [(ft + shift, b) for ft, b in self.got[cam]]
        return got, shift, b_xyz

    def _fast_replay(self, got):
        import json
        import os
        import tempfile
        from sp1_vision import live_replay
        with tempfile.TemporaryDirectory() as d:
            strobe_shot.save_raw(d, got, -1.5)
            with open(os.path.join(d, "trigger.json"), "w") as fh:
                json.dump(self.info, fh)
            lines = []
            shots = live_replay.fast_replay(d, mode="short", compare=True, out=lines.append)
        return shots, lines

    def test_fast_replay_rearms_when_the_ball_is_moved(self):
        """The ball picked up and put down elsewhere, then hit from there:
        the old spot never shows the ball again, so after REARM_S the fast
        replay searches the rest anew (live: rest_lost -> armed), and the
        chip is still found."""
        got, shift, _ = self._moved_ball_recording()
        shots, lines = self._fast_replay(got)
        sent = [s for s in shots if s["sendable"]]
        self.assertEqual(len(sent), 1, "\n".join(lines))
        self.assertAlmostEqual(sent[0]["t_cand"] - 1.5, self.t_imp + shift, delta=0.012)
        self.assertEqual(sent[0]["verdict"], "PASS", sent[0].get("why"))
        self.assertFalse([s for s in shots if s.get("verdict") == "FAIL"], "\n".join(lines))

    def test_a_rest_that_never_refines_does_not_block_the_next_ball(self):
        """2026-12-03, acc9 chips: a rest whose first prep came back unrefined
        (a ball still settling, a hand) was never ready; the replay skipped
        its "hit" without re-arming and found nothing for the rest of the
        recording - and live, ARMED with that pending ball, ignored every
        new rest ball. An unrefined first prep now drops the ball and the
        rest is searched anew, like a failed one."""
        from unittest import mock
        from sp1_vision import fast_analysis
        got, shift, b_xyz = self._moved_ball_recording()
        real = fast_analysis.prepare

        def prepare(rig, g, t_p, seed_xyz):
            p = real(rig, g, t_p, seed_xyz)
            if np.linalg.norm(np.asarray(seed_xyz, float) - b_xyz) < 0.03:
                p.rest_refined = False      # spot B never refines
            return p
        with mock.patch.object(fast_analysis, "prepare", prepare):
            shots, lines = self._fast_replay(got)
        sent = [s for s in shots if s["sendable"]]
        self.assertEqual(len(sent), 1, "\n".join(lines))
        self.assertAlmostEqual(sent[0]["t_cand"] - 1.5, self.t_imp + shift, delta=0.012)
        self.assertEqual(sent[0]["verdict"], "PASS", sent[0].get("why"))

    def test_putt_window_is_longer(self):
        f = live_analysis.flight_s("putt")
        self.assertEqual(f, 0.60)
        w = strobe_spin.shot_window(self.got, self.info, self.t_imp, flight_s=f)
        last = max(t for t, _ in self.got[1] if t < self.t_imp + f)
        self.assertEqual(len(w["frames"]["cam1"]),
                         sum(1 for t, _ in self.got[1]
                             if self.t_imp - strobe_spin.FLIGHT_FROM_S <= t <= last))
        self.assertEqual(live_analysis.flight_s("short"), 0.25)
        self.assertEqual(live_analysis.flight_s(None), live_analysis.LIVE_FLIGHT_S["full"])



class FastReplayHelpers(unittest.TestCase):
    def test_a_seeded_or_scene_changed_candidate_searches_the_rest_anew(self):
        # 2026-12-03, 27c: a scene change kept on the old spot missed two
        # putts and sent a phantom
        from sp1_vision import live_replay
        self.assertTrue(live_replay.rest_search_anew({"seeded": True, "ended_by": "lost"}))
        self.assertTrue(live_replay.rest_search_anew(
            {"seeded": False, "ended_by": "scene changed (49 circles in a crop)"}))
        self.assertFalse(live_replay.rest_search_anew({"seeded": False, "ended_by": "start window"}))

    def test_match_candidates_within_20_ms(self):
        from sp1_vision import live_replay
        m = live_replay.match_impacts([1.000, 5.000, 9.000], [0.990, 5.015, 7.0, 9.030])
        self.assertEqual(m, {0: 0, 1: 1})
        m2 = live_replay.match_impacts([1.0], [1.019, 1.005])
        self.assertEqual(m2, {0: 1})

    def test_judge_fast_ignores_spin(self):
        from sp1_vision import live_replay
        la = {"speed_mps": 4.5, "launch_deg": 30.0, "direction_deg": 1.0}
        a = {"status": "no spin: estimated (fast path)", "launch": la, "components": None}
        b = {"status": "spin", "launch": dict(la), "components": {"total_rpm": 2500.0}}
        self.assertEqual(live_replay.judge_fast(a, b), ("PASS", ""))
        c = dict(a, launch=dict(la, speed_mps=4.6))
        self.assertEqual(live_replay.judge_fast(c, b)[0], "FAIL")
        d = {"status": "rejected: x", "launch": None, "components": None}
        self.assertEqual(live_replay.judge_fast(d, b)[0], "FAIL")

    def test_slow_putts_are_judged_by_an_absolute_speed_limit(self):
        """Owner 2026-12-02: 1 % of a 0.43 m/s putt is too tight; under
        1 m/s the speed passes within 0.02 m/s."""
        from sp1_vision import live_replay

        def shot(v):
            return {"status": "rolling: no spin for a rolling ball", "components": None,
                    "launch": {"speed_mps": v, "launch_deg": 0.0, "direction_deg": 2.0}}
        for judge in (live_replay.judge_fast, live_replay.judge):
            self.assertEqual(judge(shot(0.421), shot(0.430))[0], "PASS")
            self.assertEqual(judge(shot(0.405), shot(0.430))[0], "FAIL")
            self.assertEqual(judge(shot(0.985), shot(1.000))[0], "FAIL")   # 1 m/s and up: 1 %
            self.assertEqual(judge(shot(0.995), shot(1.000))[0], "PASS")

    def test_backfilled_periods_keep_their_frames(self):
        # 2026-12-02 Jetson: KeyError (2, 11) - the tracker's backfill
        # returned circles of periods whose frames fast_shot had dropped
        from unittest import mock
        from sp1_vision import fast_analysis, fast_track, live_replay, stereo_geometry
        blank = jpeg(np.full((800, 1280), 15, np.uint8))
        got = {1: [(10.0 + 0.01 * k, blank) for k in range(40)],
               2: [(10.001 + 0.01 * k, blank) for k in range(40)]}
        info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)

        class Late(object):
            def __init__(self, *a):
                self.state, self.points, self.circles, self.verdict, self.ended_by = \
                    "seeking", [], [], None, None

            def boxes(self, k):
                return {1: None, 2: None}

            def fit_boxes(self):
                return {1: None, 2: None}

            def update(self, k, cands):
                if k == 9:      # the seed confirmed at period 9 hands back period 1
                    self.state, self.points = "tracking", [1]
                    self.circles = [(1, 1, 0.01, (5.0, 5.0, 40.0)), (1, 9, 0.09, (6.0, 6.0, 40.0))]
                    return list(self.circles)
                if k == 12:
                    self.stop("lost")
                return []

            def stop(self, why):
                if self.state != "done":
                    self.state, self.ended_by = "done", why
                    self.verdict = ("track", self.circles)

            def set_ray(self, *a):
                return True

        seen = []

        class Recorder(object):
            def __init__(self, executor=None):
                pass

            def submit(self, rig, cam, gray, c, t, k, period=None):
                seen.append((cam, k, gray is not None))

            def due(self, period):
                return []

            def wait_all(self):
                return []

        prep = type("P", (), {"rest_xyz": np.zeros(3), "rest_refined": True, "rest_note": "x",
                              "t_p": 9.5, "cost_s": 0.1, "ref": lambda self, cam: None})()
        with mock.patch.object(fast_track, "Tracker", Late), \
                mock.patch.object(fast_track, "crop_candidates", lambda *a: []), \
                mock.patch.object(fast_analysis, "ConeWorkers", Recorder), \
                mock.patch.object(fast_analysis, "finish",
                                  lambda *a: {"status": "rejected: x", "track": None, "launch": None,
                                              "components": None, "timing": {}, "tracker": {}}):
            live_replay.fast_shot(stereo_geometry.load_rig(), bt.Floor.default(), info, got, prep,
                                  10.0, "putt")
        self.assertIn((1, 1, True), seen)

    def test_both_cameras_are_cropped_at_once(self):
        # the live service decodes and crops a period's two frames in two
        # threads; the replay's clock must see the same (2026-12-02: serial
        # crops doubled the putts' lag in the replay)
        import threading
        from unittest import mock
        from sp1_vision import fast_analysis, fast_track, live_replay, stereo_geometry
        blank = jpeg(np.full((800, 1280), 15, np.uint8))
        got = {1: [(10.0 + 0.01 * k, blank) for k in range(12)],
               2: [(10.001 + 0.01 * k, blank) for k in range(12)]}
        info = strobe_shot.trigger_info(10, 900, 100, 5, 1000)

        class Stops(object):
            def __init__(self, *a):
                self.state, self.points, self.circles, self.verdict, self.ended_by = \
                    "seeking", [], [], ("no shot", "x"), None

            def boxes(self, k):
                return {1: None, 2: None}

            def fit_boxes(self):
                return {1: None, 2: None}

            def update(self, k, cands):
                if k >= 3:
                    self.state, self.ended_by = "done", "lost"
                return []

            def stop(self, why):
                self.state = "done"

        barrier = threading.Barrier(2, timeout=2.0)
        met = []

        def crop(*a):
            barrier.wait()          # raises BrokenBarrierError when alone
            met.append(1)
            return []

        prep = type("P", (), {"rest_xyz": np.zeros(3), "rest_refined": True, "rest_note": "x",
                              "t_p": 9.5, "cost_s": 0.1, "ref": lambda self, cam: None})()
        with mock.patch.object(fast_track, "Tracker", Stops), \
                mock.patch.object(fast_track, "crop_candidates", crop), \
                mock.patch.object(fast_analysis, "finish",
                                  lambda *a: {"status": "rejected: x", "track": None, "launch": None,
                                              "components": None, "timing": {}, "tracker": {}}):
            live_replay.fast_shot(stereo_geometry.load_rig(), bt.Floor.default(), info, got, prep,
                                  10.0, "putt")
        self.assertGreaterEqual(len(met), 2)

    def test_simulated_clock(self):
        from sp1_vision import live_replay
        self.assertAlmostEqual(live_replay.advance(0.0, 1.0, 0.005, 0.02), 1.025)
        self.assertAlmostEqual(live_replay.advance(1.100, 1.0, 0.005, 0.02), 1.105)


if __name__ == "__main__":
    unittest.main()
