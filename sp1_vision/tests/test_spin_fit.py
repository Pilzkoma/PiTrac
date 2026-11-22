import math
import unittest

import cv2
import numpy as np

from sp1_vision import spin_fit as sf

PERIOD = 0.010
DT_PAIR = 0.001
RPM = 2.0 * math.pi / 60.0          # rad/s per rpm
UP = np.array([-math.sin(math.radians(0.36)),
               -math.cos(math.radians(1.60)) * math.cos(math.radians(0.36)),
               math.sin(math.radians(1.60)) * math.cos(math.radians(0.36))])


def _exp(v):
    r, _ = cv2.Rodrigues(np.asarray(v, np.float64).reshape(3, 1))
    return r


def _angle_deg(ra, rb):
    c = (np.trace(ra @ rb.T) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


R0_TRUE = _exp([0.4, -1.1, 0.7])


def make_poses(angle_of_t, axis, n_periods=9, keep=0.6, seed=1, err_deg=2.0,
               dt=DT_PAIR):
    """Poses of a ball turning by angle_of_t(t) about axis, cam1 at k*10 ms,
    cam2 dt later, each with a random err_deg error rotation, a random
    fraction `keep` of them kept."""
    rng = np.random.RandomState(seed)
    axis = _unit(axis)
    out = []
    for k in range(n_periods):
        for cam, off in ((1, 0.0), (2, dt)):
            t = k * PERIOD + off
            r_true = _exp(axis * angle_of_t(t)) @ R0_TRUE
            e = _unit(rng.normal(size=3)) * math.radians(err_deg)
            r = _exp(e) @ r_true
            if rng.rand() < keep:
                out.append(sf.Pose(t, cam, k, r))
    return out


def complete_pairs(poses):
    ks = {}
    for p in poses:
        ks.setdefault(p.k, set()).add(p.cam)
    return sorted(k for k, c in ks.items() if c == {1, 2})


def constant(rpm):
    w = rpm * RPM
    return lambda t: w * t


class SpinFitTest(unittest.TestCase):
    def assert_spin(self, omega, omega_true, rate_tol=0.01, axis_tol_deg=2.0):
        self.assertIsNotNone(omega)
        rate, rate_true = np.linalg.norm(omega), np.linalg.norm(omega_true)
        self.assertLess(abs(rate - rate_true) / rate_true, rate_tol)
        c = float(np.clip(_unit(omega) @ _unit(omega_true), -1, 1))
        self.assertLess(math.degrees(math.acos(c)), axis_tol_deg)

    def test_flight_spin_is_recovered(self):
        axis = _unit([0.25, 0.9, -0.35])
        poses = make_poses(constant(3000), axis, seed=3)
        self.assertGreaterEqual(len(complete_pairs(poses)), 2)
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.refusal)
        self.assertIsNone(res.assumption)
        omega_true = axis * 3000 * RPM
        self.assert_spin(res.omega, omega_true)
        self.assertEqual(len(res.used), len(poses))
        self.assertEqual(res.dropped, [])
        self.assertLess(res.rms_deg, 3.0)
        self.assertIsNotNone(res.coarse_spread_rpm)
        miss_rpm = np.linalg.norm(res.coarse - omega_true) / RPM
        self.assertLess(miss_rpm, 2.0 * res.coarse_spread_rpm)

    def test_fast_spin_is_not_aliased(self):
        axis = _unit([0.1, -0.2, 1.0])
        poses = make_poses(constant(9000), axis, seed=5)
        self.assertGreaterEqual(len(complete_pairs(poses)), 2)
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.refusal)
        self.assert_spin(res.omega, axis * 9000 * RPM)

    def test_a_symmetry_wrong_pose_in_the_first_pair_is_dropped(self):
        axis = _unit([0.25, 0.9, -0.35])
        poses = make_poses(constant(3000), axis, seed=3)
        pairs = complete_pairs(poses)
        self.assertGreaterEqual(len(pairs), 2)
        # A misidentification maps the site set onto itself: R @ S with S a
        # 72 deg turn about a symmetry axis in the map frame. The fit cannot
        # tell that axis from any other; the 72 deg is what matters.
        s = _exp(_unit([0.3, -0.5, 0.81]) * math.radians(72.0))
        wrong = [p for p in poses if p.k == pairs[0] and p.cam == 2][0]
        wrong.R = wrong.R @ s
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.refusal)
        self.assert_spin(res.omega, axis * 3000 * RPM)
        self.assertNotIn(wrong, res.used)
        dropped = dict((id(p), miss) for p, miss in res.dropped)
        self.assertIn(id(wrong), dropped)
        self.assertLess(abs(dropped[id(wrong)] - 72.0), 5.0)
        self.assertEqual(len(res.dropped), 1)

    def test_a_symmetry_wrong_pose_next_to_the_other_seed_is_dropped(self):
        # Seed 6 keeps pairs in periods 3 and 4 only: the wrong pose (period
        # 3, cam2) is the nearest candidate of the good seed, and a pair plus
        # one pose is nearly an exact fit - it got in and blocked the rest.
        axis = _unit([0.25, 0.9, -0.35])
        s = _exp(_unit([0.3, -0.5, 0.81]) * math.radians(72.0))
        for seed in range(8):
            poses = make_poses(constant(3000), axis, seed=seed)
            pairs = complete_pairs(poses)
            if len(pairs) < 2:
                continue
            wrong = [p for p in poses if p.k == pairs[0] and p.cam == 2][0]
            wrong.R = wrong.R @ s
            res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
            self.assertIsNone(res.refusal, (seed, res.refusal))
            self.assert_spin(res.omega, axis * 3000 * RPM)
            self.assertEqual([p for p, _ in res.dropped], [wrong], seed)

    def test_ten_ms_only_is_refused_by_default(self):
        axis = _unit([0.25, 0.9, -0.35])
        poses = make_poses(constant(3000), axis, keep=1.0, seed=3)
        poses = [p for p in poses if p.cam == (1 if p.k % 2 == 0 else 2)]
        self.assertEqual(complete_pairs(poses), [])
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.omega)
        self.assertTrue(res.refusal.startswith("no pair pins the rate"), res.refusal)

    def test_simultaneous_needs_max_rpm(self):
        axis = _unit([-1.0, 0.05, 0.1])     # a ball rolling along +-Z
        poses = make_poses(constant(450), axis, n_periods=31, seed=7, dt=0.0)
        res = sf.fit_spin(poses, model="rolling", dt_pair_s=0.0)
        self.assertIsNone(res.omega)
        self.assertTrue(res.refusal.startswith("no pair pins the rate"), res.refusal)
        res = sf.fit_spin(poses, model="rolling", dt_pair_s=0.0, max_rpm=3000)
        self.assertIsNone(res.refusal)
        self.assert_spin(res.omega, axis * 450 * RPM, rate_tol=0.02)
        self.assertEqual(res.assumption, "rate < 3000 rpm (--max-rpm)")
        self.assertIsNotNone(res.coarse)
        with self.assertRaises(ValueError):
            sf.fit_spin(poses, model="rolling", dt_pair_s=0.0, max_rpm=3001)

    def test_rolling_deceleration(self):
        w0, w1, span = 500 * RPM, 400 * RPM, 0.3
        alpha = (w0 - w1) / span
        axis = _unit([-1.0, 0.05, 0.1])
        poses = make_poses(lambda t: w0 * t - 0.5 * alpha * t * t, axis,
                           n_periods=31, seed=11)
        res = sf.fit_spin(poses, model="rolling", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.refusal)
        self.assertAlmostEqual(res.t0, min(p.t for p in res.used))
        t0 = res.t0
        self.assert_spin(res.omega, axis * (w0 - alpha * t0), rate_tol=0.02)
        self.assertLess(abs(res.alpha - alpha) / alpha, 0.05)
        flight = sf.fit_rotation(res.used, "flight", res.omega)
        self.assertGreater(flight.rms_deg, sf.SPIN_TOL_DEG)

    def test_a_gap_that_leaves_whole_turns_open_is_refused_not_aliased(self):
        # Two 1 ms pairs 80 ms apart, nothing between: a pair alone leaves
        # ~270 rpm along the axis, the aliases across the gap sit 750 rpm
        # apart. Every seed must give the right rate or the refusal.
        axis = _unit([0.25, 0.9, -0.35])
        refused = 0
        for seed in range(10):
            rng = np.random.RandomState(seed)
            poses = []
            for k in (0, 8):
                for cam, off in ((1, 0.0), (2, DT_PAIR)):
                    t = k * PERIOD + off
                    e = _unit(rng.normal(size=3)) * math.radians(2.0)
                    r = _exp(e) @ _exp(axis * 3000 * RPM * t) @ R0_TRUE
                    poses.append(sf.Pose(t, cam, k, r))
            res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
            if res.refusal is not None:
                self.assertTrue(res.refusal.startswith("ambiguous rate: "),
                                (seed, res.refusal))
                self.assertIsNone(res.omega)
                refused += 1
                continue
            rate = np.linalg.norm(res.omega) / RPM
            self.assertLess(abs(rate - 3000) / 3000, 0.02, (seed, rate))
        self.assertGreater(refused, 0)

    def test_static_disagreement_drops_both_poses(self):
        axis = _unit([-1.0, 0.05, 0.1])
        poses = make_poses(constant(450), axis, n_periods=31, keep=1.0,
                           seed=7, dt=0.0, err_deg=0.5)
        a = [p for p in poses if p.k == 10 and p.cam == 1][0]
        b = [p for p in poses if p.k == 10 and p.cam == 2][0]
        b.R = _exp(_unit([0.2, 0.7, -0.3]) * math.radians(6.0)) @ b.R
        res = sf.fit_spin(poses, model="rolling", dt_pair_s=0.0, max_rpm=3000)
        self.assertIsNone(res.refusal)
        self.assertNotIn(a, res.used)
        self.assertNotIn(b, res.used)
        self.assertEqual(set(p for p, _ in res.dropped), {a, b})

    def test_ten_ms_seed_above_max_rpm_is_rejected(self):
        axis = _unit([-1.0, 0.05, 0.1])
        poses = make_poses(constant(1500), axis, n_periods=31, keep=1.0,
                           seed=7, dt=0.0, err_deg=0.5)
        res = sf.fit_spin(poses, model="flight", dt_pair_s=0.0, max_rpm=1000)
        self.assertIsNone(res.omega)
        self.assertEqual(res.refusal, "no pair pins the rate")

    def test_fine_rate_above_max_rpm_is_refused(self):
        # a ball speeding up from 900 to 1300 rpm: the early seeds pass the
        # 1000 rpm filter, the fit over the whole span does not
        w0, w1, span = 900 * RPM, 1300 * RPM, 0.3
        alpha = (w0 - w1) / span
        axis = _unit([-1.0, 0.05, 0.1])
        poses = make_poses(lambda t: w0 * t - 0.5 * alpha * t * t, axis,
                           n_periods=31, keep=1.0, seed=7, dt=0.0, err_deg=0.5)
        res = sf.fit_spin(poses, model="rolling", dt_pair_s=0.0, max_rpm=1000)
        self.assertIsNone(res.omega)
        self.assertRegex(res.refusal, r"^rate 1[23]\d\d rpm exceeds --max-rpm 1000$")

    def test_max_rpm_does_not_seed_offset_recordings(self):
        axis = _unit([0.25, 0.9, -0.35])
        poses = make_poses(constant(450), axis, keep=1.0, seed=3)
        poses = [p for p in poses if p.cam == (1 if p.k % 2 == 0 else 2)]
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR, max_rpm=3000)
        self.assertIsNone(res.omega)
        self.assertEqual(res.refusal, "no pair pins the rate")
        self.assertIsNone(res.assumption)

    def test_too_few_poses(self):
        axis = _unit([0.25, 0.9, -0.35])
        poses = make_poses(constant(3000), axis, keep=1.0, n_periods=2)[:3]
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.omega)
        self.assertEqual(res.refusal, "only 3 corroborated poses (need 4)")

    def test_one_period_only(self):
        axis = _unit([0.25, 0.9, -0.35])
        rot = constant(3000)
        poses = [sf.Pose(t, cam, 0, _exp(axis * rot(t)) @ R0_TRUE)
                 for t, cam in ((0.0, 1), (0.001, 2), (0.004, 1), (0.005, 2))]
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.omega)
        self.assertEqual(res.refusal, "poses from one period only")

    def test_short_span(self):
        axis = _unit([0.25, 0.9, -0.35])
        rot = constant(3000)
        poses = [sf.Pose(t, cam, k, _exp(axis * rot(t)) @ R0_TRUE)
                 for t, cam, k in ((0.004, 1, 0), (0.005, 2, 0),
                                   (0.010, 1, 1), (0.011, 2, 1))]
        res = sf.fit_spin(poses, model="flight", dt_pair_s=DT_PAIR)
        self.assertIsNone(res.omega)
        self.assertEqual(res.refusal, "span 7.0 ms < 10 ms")

    def test_log_near_pi_and_zero(self):
        for ang in (0.0, 1e-9, 1e-4, math.pi - 1e-6, math.pi):
            v = _unit([0.3, -0.4, 0.86]) * ang
            w = sf.log_so3(sf.exp_so3(v))
            self.assertLess(_angle_deg(sf.exp_so3(w), _exp(v)), 1e-5)
            self.assertLessEqual(np.linalg.norm(w), math.pi + 1e-12)


class SpinComponentsTest(unittest.TestCase):
    def setUp(self):
        self.v_hat = np.array([1.0, 0.0, 0.0])
        s = np.cross(self.v_hat, UP)
        self.s = s / np.linalg.norm(s)

    def test_spin_components_signs(self):
        self.assertGreater(-self.s[2], 0.99)          # s points to -Z
        c = sf.spin_components(self.s * 3000 * RPM, self.v_hat, UP)
        self.assertAlmostEqual(c["backspin_rpm"], 3000.0, places=6)
        self.assertAlmostEqual(c["total_rpm"], 3000.0, places=6)
        self.assertAlmostEqual(c["axis_tilt_deg"], 0.0, places=6)
        self.assertAlmostEqual(c["sidespin_rpm"], 0.0, places=6)
        self.assertAlmostEqual(c["rifle_rpm"], 0.0, places=6)
        # counter-clockwise from above (omega along +up): curves left
        c = sf.spin_components((3000 * self.s + 500 * UP) * RPM, self.v_hat, UP)
        self.assertLess(c["sidespin_rpm"], 0.0)
        self.assertLess(c["axis_tilt_deg"], 0.0)
        self.assertAlmostEqual(c["axis_tilt_deg"],
                               -math.degrees(math.atan2(500, 3000)), places=1)
        # clockwise from above (omega along -up): curves right
        c = sf.spin_components((3000 * self.s - 500 * UP) * RPM, self.v_hat, UP)
        self.assertGreater(c["sidespin_rpm"], 0.0)
        self.assertGreater(c["axis_tilt_deg"], 0.0)
        c = sf.spin_components(self.v_hat * 100 * RPM, self.v_hat, UP)
        self.assertAlmostEqual(c["rifle_rpm"], 100.0, places=6)


if __name__ == "__main__":
    unittest.main()
