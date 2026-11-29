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
class EstimatorError:
    err_deg: float        # RMS angle of E = R_true R_est^T after removing its mean
    step_deg: float       # RMS frame-to-frame change of E (what reaches the image)
    align_ratio: float    # step_deg / min(step with R_true shifted by -1 or +1 frame)


def _error_step(fr: Frames, shift: int) -> float:
    """RMS frame-to-frame change of R_true[k + shift] * R_est[k]^T."""
    n = len(fr.t)
    a, b = max(0, -shift), min(n, n - shift)
    if b - a < 3:
        return float("nan")
    e = fr.r_true[a + shift:b + shift] * fr.r_est[a:b].inv()
    return rms_deg(np.linalg.norm(frame_to_frame(e, fr.t[a:b]), axis=1))


def estimator_error(fr: Frames) -> EstimatorError:
    """Error of the attitude estimate against ground truth, free of the
    constant offset between the two world frames (the estimator's yaw starts
    anywhere).

    E = R_true * R_est^T is the rotation the stabilizer gets wrong; only its
    changes reach the image (R_out = E * R_tgt). align_ratio checks the
    time alignment and axes of the pipeline: with the right stamps E changes
    much less than with the truth shifted by one frame (synthetic runs: 0.08;
    a 10 ms stamp offset: 0.63). Wrong axes make E follow the motion, so the
    ratio goes to about 1."""
    e = fr.r_true * fr.r_est.inv()
    err = rms_deg((e.mean().inv() * e).magnitude())
    step = _error_step(fr, 0)
    shifted = [s for s in (_error_step(fr, -1), _error_step(fr, 1)) if not np.isnan(s)]
    if not shifted or np.isnan(step):
        ratio = float("nan")
    elif min(shifted) > 0.0:
        ratio = step / min(shifted)
    else:
        # a shifted truth fits exactly: off by a whole frame (inf), or no
        # motion at all, so alignment cannot be judged (nan)
        ratio = float("inf") if step > 0.0 else float("nan")
    return EstimatorError(err, step, float(ratio))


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
    est_err_deg: float         # estimator error, see estimator_error()
    est_err_step_deg: float
    est_align_ratio: float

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
    est = estimator_error(fr)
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
        est_err_deg=est.err_deg,
        est_err_step_deg=est.step_deg,
        est_align_ratio=est.align_ratio,
    )
