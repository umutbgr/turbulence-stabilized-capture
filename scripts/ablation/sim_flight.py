#!/usr/bin/env python3
"""Synthetic hover flight in the CSV format of export_bag.py, to check the
ablation tool chain (replay + analysis) without SITL, and to try filter
ideas before a SITL run (docs/ablation_plan.md, section 11).

  python3 scripts/ablation/sim_flight.py OUT_DIR --std R P Y --step R P Y \
      [--lean DEG] [--seconds 80] [--seed 1] [--gt-step 1] [--gyro-bias X Y Z]

Per axis (roll, pitch, yaw): a smooth slow sway (low-passed Gauss-Markov)
with the given attitude std (deg), plus fast jitter tuned so the RMS
frame-to-frame step of the camera equals --step (deg/frame). Calibrated
presets (std from the wind-torque retune, steps from the live raw jitter,
docs/optimization_plan.md; low std and all of "high" are guesses):

  low     --std 1.0 1.5 1.2  --step 0.073 0.059 0.208 --lean 1.5
  medium  --std 1.7 3.4 1.7  --step 0.139 0.142 0.289 --lean 4
  high    --std 7.5 8.9 9.5  --step 0.40  0.40  0.60  --lean 7

IMU at 250 Hz; each gyro sample is the mean rate over the interval that
ENDS at its stamp (AttitudeEstimator integrates it over the preceding dt;
the other convention adds a 4 ms lag and inflated the estimator error by
~60% in a test). Ground truth at 250 / --gt-step Hz. Forward camera
1280x960, HFOV 1.74 rad, 30 fps. This is a model, not the simulator:
use it to check code and compare ideas, never as a result.
"""
import argparse
import math
import os

import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial.transform import Rotation

FS = 250.0
FPS = 30.0


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out")
    p.add_argument("--std", nargs=3, type=float, required=True, metavar=("R", "P", "Y"))
    p.add_argument("--step", nargs=3, type=float, required=True, metavar=("R", "P", "Y"))
    p.add_argument("--lean", type=float, default=0.0, help="steady roll lean, deg")
    p.add_argument("--seconds", type=float, default=80.0)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--gt-step", type=int, default=1, help="ground truth every N IMU samples")
    p.add_argument("--gyro-bias", nargs=3, type=float, default=[0.0, 0.0, 0.0])
    a = p.parse_args()

    rng = np.random.default_rng(a.seed)
    n = int(a.seconds * FS)
    t = np.arange(n) / FS

    def gauss_markov(tau):
        x = np.zeros(n)
        phi = math.exp(-1.0 / (FS * tau))
        s = math.sqrt(1.0 - phi * phi)
        w = rng.normal(0.0, 1.0, n)
        for i in range(1, n):
            x[i] = phi * x[i - 1] + s * w[i]
        return x

    b, aa = butter(2, 0.6 / (FS / 2.0))
    frame_step = int(FS / FPS)
    ang = np.zeros((n, 3))
    for k in range(3):
        slow = filtfilt(b, aa, gauss_markov(2.0))
        slow *= math.radians(a.std[k]) / slow.std()
        fast = gauss_markov(0.08)
        fast /= fast.std()
        s_slow = np.sqrt(np.mean(np.diff(slow[::frame_step]) ** 2))
        s_fast = np.sqrt(np.mean(np.diff(fast[::frame_step]) ** 2))
        amp = math.sqrt(max(math.radians(a.step[k]) ** 2 - s_slow ** 2, 0.0)) / s_fast
        ang[:, k] = slow + amp * fast
    ang[:, 0] += math.radians(a.lean)
    r = Rotation.from_euler("ZYX", ang[:, ::-1])  # body FLU -> world, z up

    rates = (r[:-1].inv() * r[1:]).as_rotvec() * FS
    gyro = np.vstack([rates[:1], rates]) + np.array(a.gyro_bias) + rng.normal(0, 0.003, (n, 3))
    acc_world = np.column_stack([0.3 * gauss_markov(0.5), 0.3 * gauss_markov(0.5),
                                 0.15 * gauss_markov(0.5)])
    acc_world[:, 2] += 9.80665
    accel = r.inv().apply(acc_world) + rng.normal(0, 0.05, (n, 3))

    os.makedirs(a.out, exist_ok=True)

    def save(name, header, data):
        np.savetxt(os.path.join(a.out, name), data, delimiter=",", header=header,
                   comments="", fmt="%.9g")

    save("imu.csv", "t,gx,gy,gz,ax,ay,az", np.column_stack([t, gyro, accel]))
    q = r.as_quat()
    save("gt.csv", "t,qw,qx,qy,qz",
         np.column_stack([t, q[:, 3], q[:, 0], q[:, 1], q[:, 2]])[::a.gt_step])
    save("frames.csv", "t", np.arange(0.5, a.seconds - 0.5, 1.0 / FPS) + 0.0007)
    f = 640.0 / math.tan(1.74 / 2.0)
    with open(os.path.join(a.out, "camera.csv"), "w") as fh:
        fh.write(",".join([f"k{i}" for i in range(9)] +
                          ["width", "height", "mount_roll", "mount_pitch", "mount_yaw"]) + "\n")
        fh.write(",".join(map(str, [f, 0, 640, 0, f, 480, 0, 0, 1, 1280, 960, 0, 0, 0])) + "\n")


if __name__ == "__main__":
    main()
