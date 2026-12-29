"""Deterministic regression tests for HumanMotionKalman and HumanVelocityTracker."""

import importlib.util
import math
from pathlib import Path
import random
import sys
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'human_motion_kalman.py'
SPEC = importlib.util.spec_from_file_location('human_motion_kalman_under_test', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)

HumanMotionKalman = MODULE.HumanMotionKalman
HumanVelocityTracker = MODULE.HumanVelocityTracker


class HumanMotionKalmanTest(unittest.TestCase):
    """Verify planar Kalman velocity estimation, timestamp ordering, and identity reset."""

    def test_constant_velocity_irregular_timestamps_converges(self):
        true_vx, true_vy = 1.2, -0.4
        dt_sequence = [0.08, 0.14, 0.05, 0.21, 0.11, 0.09, 0.17, 0.12, 0.07, 0.15]
        stamp = 100.0
        kf = HumanMotionKalman()
        self.assertTrue(kf.update(0.0, 0.0, stamp))

        for dt in dt_sequence:
            stamp += dt
            elapsed = stamp - 100.0
            accepted = kf.update(true_vx * elapsed, true_vy * elapsed, stamp)
            self.assertTrue(accepted)

        self.assertAlmostEqual(kf.velocity[0], true_vx, delta=0.15)
        self.assertAlmostEqual(kf.velocity[1], true_vy, delta=0.15)

    def test_noisy_positions_reduce_velocity_error_vs_finite_difference(self):
        rng = random.Random(42)
        true_vx, true_vy = 0.9, 0.3
        dt = 0.10
        noise_std = 0.08
        stamp = 10.0

        noisy_points = []
        for idx in range(25):
            t = idx * dt
            px = true_vx * t + rng.gauss(0.0, noise_std)
            py = true_vy * t + rng.gauss(0.0, noise_std)
            noisy_points.append((stamp + t, px, py))

        kf = HumanMotionKalman()
        self.assertTrue(kf.update(noisy_points[0][1], noisy_points[0][2], noisy_points[0][0]))
        kf_errors = []
        fd_errors = []

        for idx in range(1, len(noisy_points)):
            t_cur, x_cur, y_cur = noisy_points[idx]
            t_prev, x_prev, y_prev = noisy_points[idx - 1]
            self.assertTrue(kf.update(x_cur, y_cur, t_cur))

            fd_vx = (x_cur - x_prev) / (t_cur - t_prev)
            fd_vy = (y_cur - y_prev) / (t_cur - t_prev)

            if idx >= 5:
                kf_err = math.hypot(kf.velocity[0] - true_vx, kf.velocity[1] - true_vy)
                fd_err = math.hypot(fd_vx - true_vx, fd_vy - true_vy)
                kf_errors.append(kf_err)
                fd_errors.append(fd_err)

        mean_kf_err = sum(kf_errors) / len(kf_errors)
        mean_fd_err = sum(fd_errors) / len(fd_errors)
        self.assertLess(mean_kf_err, mean_fd_err * 0.5)

    def test_duplicate_or_older_timestamp_does_not_update(self):
        kf = HumanMotionKalman()
        self.assertTrue(kf.update(0.5, 1.0, 20.0))
        self.assertTrue(kf.update(0.6, 1.0, 20.1))

        saved_state = kf.state.copy()
        saved_stamp = kf.last_observed_stamp

        self.assertFalse(kf.update(0.7, 1.0, 20.1))
        self.assertFalse(kf.update(0.7, 1.0, 20.05))
        self.assertEqual(kf.last_observed_stamp, saved_stamp)
        self.assertTrue((kf.state == saved_state).all())

    def test_stop_and_turn_tracks_new_motion(self):
        kf = HumanMotionKalman()
        t = 0.0
        x, y = 0.0, 0.0
        self.assertTrue(kf.update(x, y, t))

        # Walk along +X at 1.0 m/s for 1.0 s.
        for _ in range(10):
            t += 0.1
            x += 0.1
            self.assertTrue(kf.update(x, y, t))

        # Stop for 0.8 s.
        for _ in range(8):
            t += 0.1
            self.assertTrue(kf.update(x, y, t))
        self.assertLess(math.hypot(kf.velocity[0], kf.velocity[1]), 0.35)

        # Turn 90 deg and walk along +Y at 1.0 m/s for 1.5 s.
        for _ in range(15):
            t += 0.1
            y += 0.1
            self.assertTrue(kf.update(x, y, t))
        self.assertAlmostEqual(kf.velocity[0], 0.0, delta=0.25)
        self.assertGreater(kf.velocity[1], 0.7)

    def test_raw_id_change_and_gap_reinitialize_tracker_without_old_velocity(self):
        tracker = HumanVelocityTracker(reset_gap_s=1.0)

        # Person A (identity=10) builds +X velocity.
        for idx in range(6):
            vx, vy, vz = tracker.update(10, 0.12 * idx, 0.0, 1.0 + 0.1 * idx)
        self.assertGreater(vx, 0.7)
        self.assertEqual(vz, 0.0)

        # A different raw identity starts with zero velocity.
        vx_b, vy_b, vz_b = tracker.update(25, 3.0, 2.0, 2.0)
        self.assertEqual((vx_b, vy_b, vz_b), (0.0, 0.0, 0.0))

        # Exceeding reset_gap_s resets even the same identity.
        vx_gap, vy_gap, vz_gap = tracker.update(10, 5.0, 4.0, 4.0)
        self.assertEqual((vx_gap, vy_gap, vz_gap), (0.0, 0.0, 0.0))

        # retain() drops identities not currently active.
        tracker.retain([25])
        self.assertEqual(set(tracker.filters.keys()), {25})


if __name__ == '__main__':
    unittest.main()
