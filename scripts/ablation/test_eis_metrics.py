"""Unit tests of eis_metrics on synthetic sequences with known answers.

  python3 -m unittest scripts/ablation/test_eis_metrics.py
"""
import math
import os
import sys
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eis_metrics as em  # noqa: E402

FPS = 30.0
N = 600  # 20 s


def frames(r_true, r_est, r_tgt, overshoot=None, t=None, band=None):
    t = np.arange(N) / FPS if t is None else t
    overshoot = np.full(len(t), -1.0) if overshoot is None else overshoot
    band = np.zeros(len(t)) if band is None else band
    return em.Frames(t, r_true, r_est, r_tgt, overshoot, np.full(len(t), 10.0), band)


def about(axis, angles_rad):
    v = np.zeros((len(angles_rad), 3))
    v[:, axis] = angles_rad
    return Rotation.from_rotvec(v)


class MetricsTest(unittest.TestCase):
    def test_constant_roll_rate_is_measured_on_the_roll_axis(self):
        rate = math.radians(0.5) * FPS  # 0.5 deg per frame about the optical axis
        r = about(2, rate * np.arange(N) / FPS)
        m = em.compute(frames(r, r, r), warmup_s=0)  # raw: tgt = est = true
        self.assertAlmostEqual(m.jitter_roll_deg, 0.5, places=6)
        self.assertAlmostEqual(m.jitter_pitch_deg, 0.0, places=9)
        self.assertAlmostEqual(m.jitter_yaw_deg, 0.0, places=9)
        self.assertAlmostEqual(m.jitter_total_deg, 0.5, places=6)

    def test_pitch_and_yaw_axes(self):
        r = about(0, math.radians(0.2) * np.arange(N))
        m = em.compute(frames(r, r, r), warmup_s=0)
        self.assertAlmostEqual(m.jitter_pitch_deg, 0.2, places=6)
        r = about(1, math.radians(0.3) * np.arange(N))
        m = em.compute(frames(r, r, r), warmup_s=0)
        self.assertAlmostEqual(m.jitter_yaw_deg, 0.3, places=6)

    def test_perfect_stabilization_has_no_jitter(self):
        rng = np.random.default_rng(1)
        r_true = Rotation.from_rotvec(rng.normal(0, 0.05, (N, 3)))
        r_tgt = Rotation.from_rotvec(np.tile([0.0, 0.0, 0.1], (N, 1)))
        m = em.compute(frames(r_true, r_true, r_tgt), warmup_s=0)
        self.assertLess(m.jitter_total_deg, 1e-9)
        self.assertLess(m.shake_deg, 1e-9)

    def test_constant_estimator_offset_cancels(self):
        # The estimate is off by a fixed world yaw (yaw has no reference);
        # the target follows the estimate. The image is still steady.
        rng = np.random.default_rng(2)
        r_true = Rotation.from_rotvec(rng.normal(0, 0.05, (N, 3)))
        offset = Rotation.from_euler("z", 40, degrees=True)
        r_est = offset * r_true
        r_tgt = Rotation.from_rotvec(np.tile([0.0, 0.0, 0.1], (N, 1)))
        m = em.compute(frames(r_true, r_est, offset * r_tgt), warmup_s=0)
        self.assertLess(m.jitter_total_deg, 1e-9)

    def test_estimator_error_shows_up_in_the_output(self):
        # Perfect smoothing on a noisy estimate: the output shakes with
        # the estimate's error.
        r_true = Rotation.identity(N)
        err = math.radians(0.1) * np.where(np.arange(N) % 2 == 0, 1.0, -1.0)
        r_est = about(2, err)
        r_tgt = Rotation.identity(N)
        m = em.compute(frames(r_true, r_est, r_tgt), warmup_s=0)
        self.assertAlmostEqual(m.jitter_roll_deg, 0.2, places=6)

    def test_pairs_across_dropped_frames_are_skipped(self):
        t = np.arange(N) / FPS
        t[300:] += 5.0 / FPS  # 5 frames missing
        r = about(2, math.radians(0.5) * t * FPS)
        m = em.compute(frames(r, r, r, t=t), warmup_s=0)
        self.assertEqual(m.pairs, N - 2)
        self.assertAlmostEqual(m.jitter_roll_deg, 0.5, places=6)

    def test_shake_ignores_slow_motion(self):
        t = np.arange(N) / FPS
        slow = about(0, math.radians(5) * np.sin(2 * math.pi * 0.1 * t))
        fast = about(0, math.radians(5) * np.sin(2 * math.pi * 0.1 * t) +
                     math.radians(1) * np.sin(2 * math.pi * 6.0 * t))
        m_slow = em.compute(frames(slow, slow, slow), warmup_s=0)
        m_fast = em.compute(frames(fast, fast, fast), warmup_s=0)
        self.assertLess(m_slow.shake_deg, 0.02)
        self.assertAlmostEqual(m_fast.shake_deg, 1 / math.sqrt(2), delta=0.05)

    def test_follow_error_of_a_frozen_view(self):
        # The drone leans 7 deg and stays there; a view frozen at level
        # misses the lean by 7 deg, a view that follows it does not.
        r_true = about(0, np.radians(np.where(np.arange(N) < 30, 0.0, 7.0)))
        frozen = em.compute(frames(r_true, r_true, Rotation.identity(N)), warmup_s=5)
        follows = em.compute(frames(r_true, r_true, r_true), warmup_s=5)
        self.assertAlmostEqual(frozen.follow_err_deg, 7.0, delta=0.2)
        self.assertLess(follows.follow_err_deg, 0.2)

    def test_border_and_warmup(self):
        overshoot = np.full(N, -1.0)
        overshoot[-60:] = 3.0  # last 2 s
        r = Rotation.identity(N)
        m = em.compute(frames(r, r, r, overshoot=overshoot), warmup_s=10)
        self.assertEqual(m.frames, 300)
        self.assertAlmostEqual(m.border_pct, 20.0)
        self.assertEqual(m.border_max_px, 3.0)

    def test_band_share(self):
        band = np.zeros(N)
        band[::4] = 0.5  # every 4th frame in the band
        r = Rotation.identity(N)
        m = em.compute(frames(r, r, r, band=band), warmup_s=0)
        self.assertAlmostEqual(m.band_pct, 25.0)
        self.assertAlmostEqual(m.band_mean, 0.125)

    def sway(self, seed=2):
        rng = np.random.default_rng(seed)
        return Rotation.from_rotvec(np.cumsum(rng.normal(0, 0.003, (N, 3)), axis=0))

    def test_estimator_error_ignores_the_world_offset(self):
        r_true = self.sway()
        offset = Rotation.from_rotvec([0.1, -0.2, 1.3])  # yaw starts anywhere
        e = em.estimator_error(frames(r_true, offset * r_true, r_true))
        self.assertLess(e.err_deg, 1e-6)
        self.assertLess(e.step_deg, 1e-6)
        self.assertLess(e.align_ratio, 1e-3)

    def test_estimator_error_of_a_slow_drift(self):
        r_true = self.sway()
        drift = about(0, math.radians(0.01) * np.arange(N))  # 0.01 deg per frame
        e = em.estimator_error(frames(r_true, drift * r_true, r_true))
        self.assertAlmostEqual(e.step_deg, 0.01, places=4)
        self.assertGreater(e.err_deg, 1.0)  # +-3 deg ramp around its mean
        self.assertLess(e.align_ratio, 0.3)

    def test_estimate_one_frame_late_fails_the_alignment(self):
        r_true = self.sway()
        r_est = Rotation.concatenate([r_true[:1], r_true[:-1]])  # est[k] = true[k-1]
        self.assertEqual(em.estimator_error(frames(r_true, r_est, r_true)).align_ratio,
                         math.inf)

    def test_wrong_axes_fail_the_alignment(self):
        r_true = self.sway()
        swap = Rotation.from_euler("z", 90, degrees=True)  # x and y mixed up
        r_est = swap * r_true * swap.inv()
        self.assertGreater(em.estimator_error(frames(r_true, r_est, r_true)).align_ratio, 0.5)

    def test_alignment_without_motion_is_unknown(self):
        r = Rotation.identity(N)
        self.assertTrue(math.isnan(em.estimator_error(frames(r, r, r)).align_ratio))

    def test_csv_round_trip(self):
        r = about(2, math.radians(0.5) * np.arange(N))
        header = ("t,true_w,true_x,true_y,true_z,est_w,est_x,est_y,est_z,"
                  "tgt_w,tgt_x,tgt_y,tgt_z,overshoot_px,correction_rad,update_us\n")
        q = r.as_quat()  # x,y,z,w
        with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as f:
            f.write(header)
            for i in range(N):
                w = f"{q[i,3]},{q[i,0]},{q[i,1]},{q[i,2]}"
                f.write(f"{i / FPS},{w},{w},{w},-1,0,10\n")
        try:
            m = em.compute(em.load_frames(f.name), warmup_s=0)
        finally:
            os.unlink(f.name)
        self.assertAlmostEqual(m.jitter_roll_deg, 0.5, places=6)


if __name__ == "__main__":
    unittest.main()
