#!/usr/bin/env python3
"""Tables, statistics and plots of the EIS ablation study
(docs/ablation_plan.md, sections 3, 6 and 7).

  python3 scripts/ablation/analyze_ablation.py OUT_ROOT [--warmup 5]

Reads OUT_ROOT/w<WIND>_s<SEED>/replay/<config>.csv (from ablation_replay),
writes OUT_ROOT/runs.csv (one row per run x config), OUT_ROOT/report.md and,
if matplotlib is installed, OUT_ROOT/fig_*.png.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import re
import sys
from collections import defaultdict

import numpy as np
from scipy import stats

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eis_metrics as em  # noqa: E402

WIND_MS = {"0": 0.0, "low": 3.0, "medium": 8.0, "high": 14.0}
RUN_RE = re.compile(r"^w(?P<wind>[^_]+)_s(?P<seed>\d+)$")
MAIN = ["C0_raw", "C2_ema_nocrop", "C3_ema_crop80", "C4_full", "C5_lookahead6", "C6_la_crop2",
        "C7_default"]
# leave-one-out groups: C4 = old causal default (crop 0.8), C7 = node default
LOO = {"C4_full": ["C4_full", "C4a_no_accel", "C4b_no_interp", "C4c_oracle"],
       "C7_default": ["C7_default", "C7a_no_accel", "C7b_no_interp", "C7c_oracle"]}
KEY = "jitter_total_deg"
# Sanity limits (see sanity()). Synthetic runs (LOG.md 2026-11-29 (3)):
# oracle error 0; align 0.03-0.09 without perturbation, 0.21 with gyro bias
# 0.05 rad/s, 0.36-0.39 with a +-5 ms stamp offset, 0.60-0.66 with +-10 ms
# (medium wind). 0.3 catches +-5 ms, which already costs a third of the
# jitter reduction (H7). Calibrated on synthetic data only: check it on the
# SITL grid before trusting a FAIL or a PASS near the limit.
ORACLE_TOL_DEG = 1e-3
ALIGN_RATIO_MAX = 0.3
EST_ERR_MAX_DEG = 10.0


def wind_ms(label: str) -> float:
    return WIND_MS[label] if label in WIND_MS else float(label)


def collect(root: str, warmup: float):
    rows = []
    for run_dir in sorted(glob.glob(os.path.join(root, "w*_s*"))):
        m = RUN_RE.match(os.path.basename(run_dir))
        if not m:
            continue
        for path in sorted(glob.glob(os.path.join(run_dir, "replay", "*.csv"))):
            config = os.path.splitext(os.path.basename(path))[0]
            try:
                metrics = em.compute(em.load_frames(path), warmup_s=warmup)
            except ValueError as e:
                print(f"skip {path}: {e}", file=sys.stderr)
                continue
            rows.append({"wind": m["wind"], "wind_ms": wind_ms(m["wind"]),
                         "seed": int(m["seed"]), "config": config, **metrics.as_dict()})
    return rows


def mean_ci(values):
    v = np.asarray([x for x in values if not math.isnan(x)], float)
    if len(v) == 0:
        return float("nan"), float("nan"), 0
    if len(v) == 1:
        return float(v[0]), float("nan"), 1
    half = stats.t.ppf(0.975, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))
    return float(v.mean()), float(half), len(v)


def fmt(mean, half, digits=3):
    if math.isnan(mean):
        return "-"
    return f"{mean:.{digits}f}" if math.isnan(half) else f"{mean:.{digits}f} ± {half:.{digits}f}"


class Table:
    """runs indexed as value[(wind, config)][seed] = metrics row"""

    def __init__(self, rows):
        self.by = defaultdict(dict)
        for r in rows:
            self.by[(r["wind"], r["config"])][r["seed"]] = r
        self.winds = sorted({r["wind"] for r in rows}, key=wind_ms)
        self.configs = sorted({r["config"] for r in rows})

    def values(self, wind, config, key):
        return [r[key] for r in self.by.get((wind, config), {}).values()]

    def paired(self, wind, a, b, key):
        ra, rb = self.by.get((wind, a), {}), self.by.get((wind, b), {})
        seeds = sorted(set(ra) & set(rb))
        return np.array([ra[s][key] for s in seeds]), np.array([rb[s][key] for s in seeds])

    def reduction(self, wind, config, key=KEY, ref="C0_raw"):
        x, x0 = self.paired(wind, config, ref, key)
        ok = x0 > 0
        return mean_ci(list(100.0 * (1.0 - x[ok] / x0[ok])))

    def wilcoxon(self, wind, a, b, key=KEY):
        x, y = self.paired(wind, a, b, key)
        if len(x) < 5 or np.allclose(x, y):
            return float("nan")
        return float(stats.wilcoxon(x, y).pvalue)


def md_table(header, body):
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(c) for c in row) + " |" for row in body]
    return "\n".join(lines)


def report(t: Table) -> str:
    out = ["# EIS ablation results", "",
           f"Mean ± 95% CI over seeds. Jitter = RMS frame-to-frame angle of the output "
           f"orientation (deg/frame, ground truth). Reduction = paired, vs C0_raw. "
           f"p = Wilcoxon signed-rank (paired).", ""]

    out += ["## T1 - main configurations", ""]
    body = []
    for w in t.winds:
        for c in MAIN:
            if not t.values(w, c, KEY):
                continue
            red = t.reduction(w, c) if c != "C0_raw" else (float("nan"),) * 3
            p = t.wilcoxon(w, c, "C0_raw") if c != "C0_raw" else float("nan")
            body.append([w, c,
                         fmt(*mean_ci(t.values(w, c, KEY))[:2]),
                         fmt(*mean_ci(t.values(w, c, "jitter_roll_deg"))[:2]),
                         fmt(*mean_ci(t.values(w, c, "jitter_pitch_deg"))[:2]),
                         fmt(*mean_ci(t.values(w, c, "jitter_yaw_deg"))[:2]),
                         fmt(*red[:2], digits=1),
                         "-" if math.isnan(p) else f"{p:.3g}",
                         fmt(*mean_ci(t.values(w, c, "border_pct"))[:2], digits=1),
                         fmt(*mean_ci(t.values(w, c, "follow_err_deg"))[:2], digits=2),
                         fmt(*mean_ci(t.values(w, c, "band_pct"))[:2], digits=1),
                         len(t.values(w, c, KEY))])
    out += [md_table(["wind", "config", "jitter", "roll", "pitch", "yaw", "reduction %",
                      "p vs raw", "border %", "follow err deg", "in band %", "n"], body), ""]

    for base, group in LOO.items():
        out += [f"## T2 - leave-one-out (vs {base})", ""]
        body = []
        for w in t.winds:
            for c in group:
                if not t.values(w, c, KEY):
                    continue
                p = t.wilcoxon(w, c, base) if c != base else float("nan")
                body.append([w, c, fmt(*mean_ci(t.values(w, c, KEY))[:2]),
                             fmt(*t.reduction(w, c)[:2], digits=1),
                             "-" if math.isnan(p) else f"{p:.3g}",
                             fmt(*mean_ci(t.values(w, c, "shake_deg"))[:2]),
                             fmt(*mean_ci(t.values(w, c, "band_pct"))[:2], digits=1)])
        out += [md_table(["wind", "config", "jitter", "reduction %", f"p vs {base}",
                          "shake deg", "in band %"], body), ""]

    out += ["## E - attitude estimator error", "",
            "E = R_true R_est^T with its mean removed (the world frames differ by a "
            "constant). error = RMS angle of E, step = RMS change of E per frame (what "
            "reaches the image), align = step / step with the truth shifted by one frame "
            "(time and axis check, small is good).", ""]
    body = []
    est_configs = [c for g in LOO.values() for c in g if not c.endswith("_oracle")]
    for w in t.winds:
        for c in est_configs:
            if t.values(w, c, "est_err_deg"):
                body.append([w, c, fmt(*mean_ci(t.values(w, c, "est_err_deg"))[:2], digits=2),
                             fmt(*mean_ci(t.values(w, c, "est_err_step_deg"))[:2], digits=4),
                             fmt(*mean_ci(t.values(w, c, "est_align_ratio"))[:2])])
    out += [md_table(["wind", "config", "error deg", "step deg/frame", "align"], body), ""]

    for title, prefix in (("L - look-ahead delay (H2)", "L_"), ("S - parameter sweeps", "S_"),
                          ("T - crop x look-ahead delay", "T_"), ("R - robustness", "R_")):
        configs = [c for c in t.configs if c.startswith(prefix)]
        if not configs:
            continue
        out += [f"## {title}", ""]
        body = []
        for w in t.winds:
            for c in configs:
                if t.values(w, c, KEY):
                    body.append([w, c, fmt(*mean_ci(t.values(w, c, KEY))[:2]),
                                 fmt(*t.reduction(w, c)[:2], digits=1),
                                 fmt(*mean_ci(t.values(w, c, "border_pct"))[:2], digits=1),
                                 fmt(*mean_ci(t.values(w, c, "band_pct"))[:2], digits=1)])
        out += [md_table(["wind", "config", "jitter", "reduction %", "border %", "in band %"],
                         body), ""]

    out += ["## Sanity checks", ""]
    if "0" in t.winds:
        for c in ("C0_raw", "C4_full"):
            out.append(f"- 0 m/s, {c}: jitter {fmt(*mean_ci(t.values('0', c, KEY))[:2])} "
                       "(should be near zero)")
    out += sanity(t)
    out += ["- M1 vs M5 (optical flow) and replay determinism: check by hand, "
            "see docs/ablation_plan.md section 6.", ""]
    return "\n".join(out)


def sanity(t: Table):
    """Pass/fail checks of the pipeline (axes, stamps, ground truth), plus
    oracle vs estimator as information only: crop_aware is a non-linear,
    position-dependent filter, so a better estimate does not always give
    less jitter on a single run (LOG.md 2026-11-29 (2))."""
    out = []
    fails = 0

    def check(ok, text):
        nonlocal fails
        fails += 0 if ok else 1
        out.append(f"- {'PASS' if ok else 'FAIL'}: {text}")

    for base, group in LOO.items():
        oracle = group[-1]
        for w in t.winds:
            err = t.values(w, oracle, "est_err_deg") + t.values(w, oracle, "est_err_step_deg")
            if err:
                check(max(err) < ORACLE_TOL_DEG,
                      f"wind {w}, {oracle}: estimate = ground truth (max error "
                      f"{max(err):.2g} deg, limit {ORACLE_TOL_DEG:g})")
            ratio = [r for r in t.values(w, base, "est_align_ratio") if not math.isnan(r)]
            if ratio:
                check(max(ratio) < ALIGN_RATIO_MAX,
                      f"wind {w}, {base}: stamps and axes aligned in {len(ratio)} runs "
                      f"(align max {max(ratio):.3f}, limit {ALIGN_RATIO_MAX:g})")
            err = t.values(w, base, "est_err_deg")
            if err:
                check(max(err) < EST_ERR_MAX_DEG,
                      f"wind {w}, {base}: estimator error max {max(err):.2f} deg "
                      f"(limit {EST_ERR_MAX_DEG:g})")
    out.insert(0, f"**{fails} check(s) failed.**" if fails else "**All checks pass.**")
    out.append("")

    out.append("Oracle vs estimator (information, not a check; one-sided paired "
               "Wilcoxon, H1: oracle has more jitter):")
    out.append("")
    for base, group in LOO.items():
        oracle = group[-1]
        for w in t.winds:
            x, y = t.paired(w, oracle, base, KEY)
            if not len(x):
                continue
            diff = mean_ci(list(x - y))
            p = (float(stats.wilcoxon(x, y, alternative="greater").pvalue)
                 if len(x) >= 5 and not np.allclose(x, y) else float("nan"))
            out.append(f"- wind {w}, {oracle} - {base}: {fmt(*diff[:2], digits=4)} deg/frame, "
                       f"oracle worse in {int(np.sum(x > y))}/{len(x)} runs, "
                       f"p = {'-' if math.isnan(p) else f'{p:.3g}'}")
    return out


def plots(t: Table, root: str, runs_root: str):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: plots skipped", file=sys.stderr)
        return []
    written = []

    # F1: jitter vs wind
    fig, ax = plt.subplots(figsize=(6, 4))
    for c in MAIN + ["C4c_oracle"]:
        pts = [(wind_ms(w), *mean_ci(t.values(w, c, KEY))[:2]) for w in t.winds
               if t.values(w, c, KEY)]
        if pts:
            x, m, h = map(np.array, zip(*pts))
            ax.errorbar(x, m, yerr=np.nan_to_num(h), marker="o", capsize=3, label=c)
    ax.set(xlabel="mean wind (m/s)", ylabel="jitter (deg/frame)", title="F1 jitter vs wind")
    ax.grid(alpha=0.3)
    ax.legend()
    written.append(_save(fig, root, "fig_f1_jitter_vs_wind.png"))

    # F2: crop Pareto (sweep runs)
    crops = sorted(c for c in t.configs if re.fullmatch(r"S_crop\d+", c))
    for w in t.winds:
        pts = [(int(c[6:]) / 100.0, mean_ci(t.values(w, c, KEY))[0],
                mean_ci(t.values(w, c, "border_pct"))[0]) for c in crops if t.values(w, c, KEY)]
        if len(pts) < 2:
            continue
        x, m, b = map(np.array, zip(*pts))
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.plot(x, m, "-", color="0.6")
        sc = ax.scatter(x, m, c=b, cmap="viridis", s=60, zorder=3)
        fig.colorbar(sc, label="border visible (%)")
        ax.set(xlabel="output crop (fraction of the frame kept)", ylabel="jitter (deg/frame)",
               title=f"F2 crop trade-off, wind {w}")
        ax.grid(alpha=0.3)
        written.append(_save(fig, root, f"fig_f2_crop_w{w}.png"))

    # F3: IMU-camera time offset
    offs = sorted((c for c in t.configs if re.fullmatch(r"R_offset-?\d+ms", c)),
                  key=lambda c: int(c[8:-2]))
    for w in t.winds:
        pts = [(int(c[8:-2]), *mean_ci(t.values(w, c, KEY))[:2]) for c in offs
               if t.values(w, c, KEY)]
        if len(pts) < 2:
            continue
        x, m, h = map(np.array, zip(*pts))
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.errorbar(x, m, yerr=np.nan_to_num(h), marker="o", capsize=3, label="C4_full")
        raw = mean_ci(t.values(w, "C0_raw", KEY))[0]
        if not math.isnan(raw):
            ax.axhline(raw, color="r", ls="--", label="raw")
        ax.set(xlabel="IMU-camera time offset (ms)", ylabel="jitter (deg/frame)",
               title=f"F3 time offset sensitivity, wind {w}")
        ax.grid(alpha=0.3)
        ax.legend()
        written.append(_save(fig, root, f"fig_f3_offset_w{w}.png"))

    # F5: look-ahead delay vs jitter (H2), with crop_aware as reference
    series = (("look-ahead", r"L_delay(\d+)f"), ("look-ahead + crop_aware", r"L_cadelay(\d+)f"))
    for w in t.winds:
        fig, ax = plt.subplots(figsize=(6, 4))
        drawn = 0
        for label, pattern in series:
            pts = sorted((1000.0 * int(m.group(1)) / 30.0, *mean_ci(t.values(w, c, KEY))[:2])
                         for c in t.configs if (m := re.fullmatch(pattern, c))
                         and t.values(w, c, KEY))
            if len(pts) >= 2:
                x, mu, h = map(np.array, zip(*pts))
                ax.errorbar(x, mu, yerr=np.nan_to_num(h), marker="o", capsize=3, label=label)
                drawn += 1
        if not drawn:
            plt.close(fig)
            continue
        for ref, style in (("C4_full", "g--"), ("C0_raw", "r--")):
            v = mean_ci(t.values(w, ref, KEY))[0]
            if not math.isnan(v):
                ax.axhline(v, color=style[0], ls="--", label=ref)
        ax.set(xlabel="added output delay (ms, 30 fps)", ylabel="jitter (deg/frame)",
               title=f"F5 look-ahead delay vs jitter, wind {w}")
        ax.grid(alpha=0.3)
        ax.legend()
        written.append(_save(fig, root, f"fig_f5_lookahead_w{w}.png"))

    # F4: 10 s time series of the windiest run with seed 1
    for w in reversed(t.winds):
        base = os.path.join(runs_root, f"w{w}_s1", "replay")
        if os.path.exists(os.path.join(base, "C4_full.csv")):
            fr = em.trim(em.load_frames(os.path.join(base, "C4_full.csv")), 5.0)
            keep = fr.t < fr.t[0] + 10.0
            t0 = fr.t[keep] - fr.t[keep][0]
            r_out = em.output_orientation(fr)[keep]
            fig, axes = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
            for ax, idx, name in ((axes[0], 0, "pitch (about image x)"),
                                  (axes[1], 2, "roll (about optical axis)")):
                ref = fr.r_true[keep][0]
                ax.plot(t0, np.degrees((ref.inv() * fr.r_true[keep]).as_rotvec()[:, idx]),
                        label="raw (true camera)")
                ax.plot(t0, np.degrees((ref.inv() * r_out).as_rotvec()[:, idx]),
                        label="stabilized output")
                ax.set_ylabel(f"{name} (deg)")
                ax.grid(alpha=0.3)
            axes[0].legend()
            axes[1].set_xlabel("time (s)")
            axes[0].set_title(f"F4 wind {w}, seed 1, C4_full")
            written.append(_save(fig, root, f"fig_f4_timeseries_w{w}.png"))
            break
    return written


def _save(fig, root, name):
    path = os.path.join(root, name)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    import matplotlib.pyplot as plt
    plt.close(fig)
    return path


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("root")
    p.add_argument("--warmup", type=float, default=5.0, help="seconds trimmed at the start")
    args = p.parse_args()

    rows = collect(args.root, args.warmup)
    if not rows:
        sys.exit(f"ERROR: no replay CSVs under {args.root}/w*_s*/replay/")
    with open(os.path.join(args.root, "runs.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    t = Table(rows)
    text = report(t)
    figs = plots(t, args.root, args.root)
    if figs:
        text += "\n## Figures\n\n" + "\n".join(
            f"![{os.path.basename(f)}]({os.path.basename(f)})" for f in figs) + "\n"
    with open(os.path.join(args.root, "report.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print(f"{len(rows)} run x config rows -> {args.root}/runs.csv, report.md, {len(figs)} figures")


if __name__ == "__main__":
    main()
