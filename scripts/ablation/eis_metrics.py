"""Metrics of the EIS ablation study (docs/ablation_plan.md, section 3).

Input: one per-frame CSV of `ablation_replay` (orientations camera optical
frame -> world). The image the stabilizer outputs shows

    R_out = R_true * R_est^T * R_tgt

(the homography renders the real image as if seen from R_tgt, assuming the
camera was at R_est while it was really at R_true). R_out is in the true
world frame, so a constant offset of the estimator (its yaw starts anywhere)
cancels, while a drifting estimate shows up, as it would in the image.

Optical frame axes: x right, y down, z forward, so a frame-to-frame rotation
about z is image roll, about x pitch (tilt) and about y yaw (pan).
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, asdict

import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial.transform import Rotation

GAP_FACTOR = 1.5          # frame pairs with a stamp gap above this x period are skipped
HIGHPASS_HZ = 1.0         # M1b: shake = motion above this frequency
FOLLOW_LOWPASS_HZ = 0.3   # M3: "intended" motion = true orientation below this


@dataclass
class Frames:
    t: np.ndarray
    r_true: Rotation
    r_est: Rotation
    r_tgt: Rotation
    overshoot_px: np.ndarray
    update_us: np.ndarray
    band_w: np.ndarray  # crop_aware band weight, 0 = view held still


def _quat(rows, prefix):
    # CSV order w,x,y,z; scipy wants x,y,z,w.
    return Rotation.from_quat(np.array(
        [[float(r[f"{prefix}_x"]), float(r[f"{prefix}_y"]), float(r[f"{prefix}_z"]),
          float(r[f"{prefix}_w"])] for r in rows]))


def load_frames(path) -> Frames:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 3:
        raise ValueError(f"{path}: only {len(rows)} frames")
    return Frames(
        t=np.array([float(r["t"]) for r in rows]),
        r_true=_quat(rows, "true"),
        r_est=_quat(rows, "est"),
        r_tgt=_quat(rows, "tgt"),
        overshoot_px=np.array([float(r["overshoot_px"]) for r in rows]),
        update_us=np.array([float(r["update_us"]) for r in rows]),
        band_w=np.array([float(r.get("band_w") or 0.0) for r in rows]),
    )


def output_orientation(fr: Frames) -> Rotation:
    return fr.r_true * fr.r_est.inv() * fr.r_tgt


def trim(fr: Frames, warmup_s: float) -> Frames:
    keep = fr.t >= fr.t[0] + warmup_s
    if keep.sum() < 3:
        raise ValueError("fewer than 3 frames after the warm-up")
    return Frames(fr.t[keep], fr.r_true[keep], fr.r_est[keep], fr.r_tgt[keep],
                  fr.overshoot_px[keep], fr.update_us[keep], fr.band_w[keep])


def frame_period(t: np.ndarray) -> float:
    gaps = np.diff(t)
    gaps = gaps[gaps > 0]
    if len(gaps) == 0:
        raise ValueError("no increasing timestamps")
    return float(np.median(gaps))


def frame_to_frame(r: Rotation, t: np.ndarray) -> np.ndarray:
    """Rotation vectors (rad, optical axes) between consecutive frames,
    only pairs whose stamp gap is a normal frame period."""
    gaps = np.diff(t)
    ok = (gaps > 0) & (gaps < GAP_FACTOR * frame_period(t))
    d = (r[:-1].inv() * r[1:]).as_rotvec()
    return d[ok]


def lowpass(r: Rotation, t: np.ndarray, cutoff_hz: float) -> Rotation:
    """Zero-phase low-pass of an orientation sequence (offline only).
    Filters the quaternion components after making their sign continuous;
    fine for the small angles of hover sway."""
    q = r.as_quat()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    fs = 1.0 / frame_period(t)
    b, a = butter(2, min(cutoff_hz / (fs / 2.0), 0.99))
    if len(q) <= 3 * max(len(a), len(b)):
        raise ValueError("sequence too short for the low-pass filter")
    qf = filtfilt(b, a, q, axis=0)
    return Rotation.from_quat(qf / np.linalg.norm(qf, axis=1, keepdims=True))


def rms_deg(x: np.ndarray) -> float:
    return float(np.degrees(np.sqrt(np.mean(np.square(x))))) if len(x) else float("nan")


@dataclass
class Metrics:
    frames: int
    pairs: int
    jitter_roll_deg: float     # M1, per frame
    jitter_pitch_deg: float
    jitter_yaw_deg: float
    jitter_total_deg: float
    shake_deg: float           # M1b: RMS angle above HIGHPASS_HZ
    border_pct: float          # M2: frames with visible border
    border_max_px: float
    follow_err_deg: float      # M3
    band_pct: float            # frames in the outer band (view follows), crop_aware
    band_mean: float           # mean band weight (0 hold .. 1 follow fully)
    update_p50_us: float       # replay update() time, M4 is measured live
    update_p95_us: float

    def as_dict(self):
        return asdict(self)


def compute(fr: Frames, warmup_s: float = 5.0) -> Metrics:
    fr = trim(fr, warmup_s)
    r_out = output_orientation(fr)
    d = frame_to_frame(r_out, fr.t)
    angles = np.linalg.norm(d, axis=1)
    try:
        shake = rms_deg((lowpass(r_out, fr.t, HIGHPASS_HZ).inv() * r_out).magnitude())
        follow = rms_deg((lowpass(fr.r_true, fr.t, FOLLOW_LOWPASS_HZ).inv() * r_out).magnitude())
    except ValueError:
        shake = follow = float("nan")
    return Metrics(
        frames=len(fr.t),
        pairs=len(d),
        jitter_roll_deg=rms_deg(d[:, 2]),
        jitter_pitch_deg=rms_deg(d[:, 0]),
        jitter_yaw_deg=rms_deg(d[:, 1]),
        jitter_total_deg=rms_deg(angles),
        shake_deg=shake,
        border_pct=float(100.0 * np.mean(fr.overshoot_px > 0)),
        border_max_px=float(max(0.0, fr.overshoot_px.max())),
        follow_err_deg=follow,
        band_pct=float(100.0 * np.mean(fr.band_w > 0)),
        band_mean=float(np.mean(fr.band_w)),
        update_p50_us=float(np.percentile(fr.update_us, 50)),
        update_p95_us=float(np.percentile(fr.update_us, 95)),
    )
