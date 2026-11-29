#!/usr/bin/env python3
"""Writes the configuration grid of the ablation study as CSV for
`ablation_replay` (docs/ablation_plan.md, section 5).

  python3 scripts/ablation/make_configs.py main   > configs_main.csv
  python3 scripts/ablation/make_configs.py sweep  > configs_sweep.csv
  python3 scripts/ablation/make_configs.py robust > configs_robust.csv
  python3 scripts/ablation/make_configs.py all    > configs_all.csv

DEFAULT (C4_full and the sweeps / robustness rows built on it) is the
causal crop_aware mode with crop 0.8: the node default until 2026-11-28.
The node default since then (config/params.yaml: crop 0.7, inner 0.85,
lookahead_frames 15) is the C7 group; C4 stays so that older tables keep
their meaning. C1 (roll_fusion) needs
images and optical flow, so it is not replayed here: run the node in
roll_fusion mode on the image bags (`ros2 bag play`) and measure it with
scripts/measure_jitter.py (M5).
"""
import csv
import sys

COLUMNS = ["id", "smoothing", "crop", "inner_region", "decay", "beta", "ema_alpha",
           "level_horizon", "time_constant_s", "accel_tolerance", "interpolate", "oracle",
           "gyro_bias_rad_s", "gyro_noise_std_rad_s", "time_offset_s", "frame_step",
           "arrival_delay_s", "seed", "lookahead_frames"]

# Node default until 2026-11-28 (gyro_homography, causal crop_aware, crop
# 0.8) + no perturbation. The current node default is NODE_DEFAULT (C7).
DEFAULT = dict(smoothing="crop_aware", crop=0.8, inner_region=0.9, decay=0.95, beta=2.0,
               ema_alpha=0.15, level_horizon=1, time_constant_s=3.0, accel_tolerance=0.15,
               interpolate=1, oracle=0, gyro_bias_rad_s=0.0, gyro_noise_std_rad_s=0.0,
               time_offset_s=0.0, frame_step=1,
               # assumed delay from image stamp to its arrival at the node;
               # decides which IMU samples exist when the frame is processed
               arrival_delay_s=0.02, seed=1,
               # smoothing="lookahead" only: output delay in frames (H2)
               lookahead_frames=0)


def cfg(id_, **changes):
    unknown = set(changes) - set(DEFAULT)
    if unknown:
        raise KeyError(f"{id_}: unknown keys {unknown}")
    return {"id": id_, **DEFAULT, **changes}


def inner_for(crop):
    """Inner region halfway between the crop and the frame edge (0.8 -> 0.9)."""
    return round(crop + (1.0 - crop) / 2.0, 4)


def main_group():
    return [
        cfg("C0_raw", smoothing="none"),
        cfg("C2_ema_nocrop", smoothing="ema", crop=1.0, inner_region=1.0),
        cfg("C3_ema_crop80", smoothing="ema"),
        cfg("C4_full"),
        cfg("C4a_no_accel", time_constant_s=1e6),
        cfg("C4b_no_interp", interpolate=0),
        cfg("C4c_oracle", oracle=1),
        # H2: look-ahead smoothing, 6 frames = 200 ms output delay at 30 fps
        cfg("C5_lookahead6", smoothing="lookahead", lookahead_frames=6),
        # H2 hybrid: crop_aware on the look-ahead-smoothed path, 2 frames = 67 ms
        cfg("C6_la_crop2", smoothing="lookahead_crop_aware", lookahead_frames=2),
    ] + default_group() + tune_group()


# config/params.yaml since 2026-11-28: crop_aware on the look-ahead path.
NODE_DEFAULT = dict(smoothing="lookahead_crop_aware", crop=0.7, inner_region=0.85,
                    lookahead_frames=15)


def default_group():
    """C7 = the node default, with the same leave-one-out rows as C4."""
    return [
        cfg("C7_default", **NODE_DEFAULT),
        cfg("C7a_no_accel", **NODE_DEFAULT, time_constant_s=1e6),
        cfg("C7b_no_interp", **NODE_DEFAULT, interpolate=0),
        cfg("C7c_oracle", **NODE_DEFAULT, oracle=1),
    ]


def tune_group():
    """Crop x look-ahead delay at every wind (choice of the default).
    0 frames = crop_aware alone (no added delay)."""
    out = []
    for crop in (0.70, 0.75, 0.80):
        for frames in (0, 2, 6, 9, 15):
            changes = dict(crop=crop, inner_region=inner_for(crop))
            if frames:
                changes.update(smoothing="lookahead_crop_aware", lookahead_frames=frames)
            out.append(cfg(f"T_c{int(crop * 100)}_d{frames}f", **changes))
    return out


def sweep_group():
    out = []
    for crop in (0.70, 0.75, 0.80, 0.85, 0.90):
        out.append(cfg(f"S_crop{int(crop * 100)}", crop=crop, inner_region=inner_for(crop)))
    for decay in (0.90, 0.95, 0.98):
        out.append(cfg(f"S_decay{int(decay * 100)}", decay=decay))
    for inner in (0.85, 0.90, 0.95):
        out.append(cfg(f"S_inner{int(inner * 100)}", inner_region=inner))
    # Look-ahead delay (H2): jitter vs added latency, 30 fps.
    for frames in (2, 3, 6, 9, 15):
        out.append(cfg(f"L_delay{frames}f", smoothing="lookahead", lookahead_frames=frames))
        out.append(cfg(f"L_cadelay{frames}f", smoothing="lookahead_crop_aware",
                       lookahead_frames=frames))
    # Accelerometer correction time constant (hypothesis H4 in the plan).
    for tc in (1.0, 3.0, 10.0):
        out.append(cfg(f"S_tc{tc:g}s", time_constant_s=tc))
    return out


def robust_group():
    out = []
    for bias in (0.0, 0.01, 0.05):
        out.append(cfg(f"R_bias{bias:g}", gyro_bias_rad_s=bias))
    # Extra white noise on top of the simulated IMU noise, rad/s.
    for noise in (0.0, 0.005, 0.02):
        out.append(cfg(f"R_noise{noise:g}", gyro_noise_std_rad_s=noise, seed=7))
    # Negative offsets too: if the jitter is lowest away from 0 ms, the
    # recorded IMU and camera stamps are not aligned (H7).
    for ms in (-10, -5, -2, 0, 2, 5, 10, 20, 40):
        out.append(cfg(f"R_offset{ms}ms", time_offset_s=ms / 1000.0))
    out.append(cfg("R_15hz", frame_step=2))
    out.append(cfg("R_15hz_raw", smoothing="none", frame_step=2))
    return out


GROUPS = {"main": main_group, "sweep": sweep_group, "robust": robust_group}


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "main"
    if which == "all":
        rows = [r for g in GROUPS.values() for r in g()]
    elif which in GROUPS:
        rows = GROUPS[which]()
    else:
        raise SystemExit(f"usage: {sys.argv[0]} main|sweep|robust|all")
    ids = [r["id"] for r in rows]
    if len(ids) != len(set(ids)):
        raise SystemExit("duplicate configuration ids")
    w = csv.DictWriter(sys.stdout, COLUMNS, lineterminator="\n")
    w.writeheader()
    w.writerows(rows)


if __name__ == "__main__":
    main()
