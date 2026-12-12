"""Generate publication-quality Eb/N0 sensitivity, PER waterfall, and estimation accuracy plots.

Plots the verified Monte Carlo test results from `sim/tests/montecarlo/test_sensitivity_and_metrics.py`
alongside exact theoretical coherent BPSK/Manchester 112-bit CRC-24 bounds:
  Eb_data / N0 [dB] = C_avg / N0 [dB-Hz] - 10*log10(2 * 1e6) = C_avg / N0 - 63.0103 dB

Usage:
    uv run python -m sim.plot_ebn0_curves --out-dir doc/figures
    uv run python -m sim.plot_ebn0_curves --out-dir doc/figures --run-live
"""

from __future__ import annotations

import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np
from scipy.special import comb, erfc

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Exact offset from C_avg/N0 [dB-Hz] to Eb_data/N0 [dB] (50% data power, 1 Mbps bit rate)
CN0_TO_EBN0_DB = 10.0 * math.log10(2.0 * 1_000_000.0)  # 63.01029995663981 dB

# Verified Step 1 Monte Carlo test results (200 frames/pt sensitivity + 80 frames/pt linearity)
# Source: `uv run pytest -v -s -m montecarlo sim/tests/montecarlo/` (commit 98277ed)
VERIFIED_TEST_DATA: dict[str, Any] = {
    "sensitivity": [
        # (cn0_dbhz, float_rate, fix_cuckoo_rate, fix_chase_rate, toa_rms_ns, dtoa_p99_ns, dfreq_p99_hz, cn0_bias_db, cn0_p95_db)
        (63.0, 0.000, 0.000, 0.000, None, None, None, None, None),
        (64.0, 0.030, 0.020, 0.025, 11.3, 1.6, 101.8, -0.27, 0.56),
        (65.0, 0.135, 0.120, 0.235, 7.5, 2.3, 174.9, -0.02, 0.85),
        (66.0, 0.380, 0.355, 0.515, 8.7, 2.7, 162.3, +0.06, 0.91),
        (67.0, 0.750, 0.725, 0.835, 9.6, 24.0, 203.5, +0.05, 0.81),
        (68.0, 0.955, 0.940, 0.975, 8.1, 12.3, 159.9, -0.06, 0.63),
        (69.0, 1.000, 0.990, 1.000, 8.7, 24.1, 153.8, -0.08, 0.68),
        (70.0, 1.000, 1.000, 1.000, 7.5, 10.5, 149.1, +0.01, 0.54),
        (72.0, 1.000, 1.000, 1.000, 6.7, 1.1, 166.0, -0.05, 0.45),
        (74.0, 1.000, 1.000, 1.000, 5.9, 1.2, 135.9, -0.05, 0.34),
    ],
    "linearity": [
        # (cn0_dbhz, toa_rms_ns, freq_truth_p99_hz, cn0_bias_db, cn0_p95_db)
        (72.0, 6.0, 267.0, -0.021, 0.379),
        (75.0, 5.7, 191.0, +0.131, 0.349),
        (80.0, 5.6, 120.2, -0.121, 0.281),
        (85.0, 5.6, 97.7, +0.004, 0.180),
    ],
    "knees": {
        "fl_50": 66.32,
        "fx_50": 66.39,
        "ch_50": 65.95,
        "fl_90": 67.73,
        "fx_90": 67.81,
        "ch_90": 67.46,
    },
}


def theoretical_coherent_decode_prob(ebn0_db: np.ndarray, max_err_bits: int, n_bits: int = 112) -> np.ndarray:
    """Exact coherent antipodal Manchester (BPSK) 112-bit frame decode probability for <=t bit errors."""
    gamma = 10.0 ** (ebn0_db / 10.0)
    p_b = 0.5 * erfc(np.sqrt(gamma))
    prob = np.zeros_like(ebn0_db, dtype=np.float64)
    for k in range(max_err_bits + 1):
        prob += comb(n_bits, k, exact=False) * (p_b**k) * ((1.0 - p_b) ** (n_bits - k))
    return np.clip(prob, 0.0, 1.0)


def _run_live_sweep() -> dict[str, Any]:
    """Run fresh multi-core Monte Carlo sweep using the exact pytest workers."""
    from sim.golden_model.reference import interpolate_cn0_at_rate
    from sim.tests.montecarlo.test_sensitivity_and_metrics import (
        _eval_linearity_point,
        _eval_sensitivity_point,
    )

    cn0_grid = [63.0, 64.0, 65.0, 66.0, 67.0, 68.0, 69.0, 70.0, 72.0, 74.0]
    workers = max(1, min(os.cpu_count() or 1, 10))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        sens_res = list(pool.map(_eval_sensitivity_point, [(i, c, 200) for i, c in enumerate(cn0_grid)]))
        lin_res = list(pool.map(_eval_linearity_point, [72.0, 75.0, 80.0, 85.0]))

    sens_rows = []
    fl_rates, fx_rates, ch_rates = [], [], []
    for cn0, m_fx, m_fl, m_ch, cmp_ref in sens_res:
        fl_rates.append(m_fl.decode_rate)
        fx_rates.append(m_fx.decode_rate)
        ch_rates.append(m_ch.decode_rate)
        sens_rows.append(
            (
                cn0,
                m_fl.decode_rate,
                m_fx.decode_rate,
                m_ch.decode_rate,
                None if math.isnan(m_fx.toa_rmse_ns) else round(m_fx.toa_rmse_ns, 2),
                None if math.isnan(cmp_ref.toa_diff_p99_ns) else round(cmp_ref.toa_diff_p99_ns, 2),
                None if math.isnan(cmp_ref.freq_diff_p99_hz) else round(cmp_ref.freq_diff_p99_hz, 1),
                None if math.isnan(m_fx.cn0_bias_db) else round(m_fx.cn0_bias_db, 3),
                None if math.isnan(m_fx.cn0_p95_abs_db) else round(m_fx.cn0_p95_abs_db, 3),
            )
        )

    lin_rows = [
        (cn0, round(m.toa_rmse_ns, 2), round(m.freq_p99_hz, 1), round(m.cn0_bias_db, 3), round(m.cn0_p95_abs_db, 3))
        for cn0, m in lin_res
    ]
    return {
        "sensitivity": sens_rows,
        "linearity": lin_rows,
        "knees": {
            "fl_50": interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.50),
            "fx_50": interpolate_cn0_at_rate(cn0_grid, fx_rates, 0.50),
            "ch_50": interpolate_cn0_at_rate(cn0_grid, ch_rates, 0.50),
            "fl_90": interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.90),
            "fx_90": interpolate_cn0_at_rate(cn0_grid, fx_rates, 0.90),
            "ch_90": interpolate_cn0_at_rate(cn0_grid, ch_rates, 0.90),
        },
    }


def _configure_style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "white",
            "axes.facecolor": "#fafafa",
            "axes.edgecolor": "#cccccc",
            "axes.grid": True,
            "grid.color": "#dddddd",
            "grid.linestyle": "--",
            "grid.linewidth": 0.7,
            "font.size": 10.5,
            "axes.titlesize": 12,
            "axes.titleweight": "bold",
            "axes.labelsize": 10.5,
            "legend.fontsize": 9.0,
            "legend.framealpha": 0.94,
        }
    )


def plot_sensitivity_and_per(data: dict[str, Any], out_path: Path) -> None:
    """Create 2-panel Eb/N0 Decode Probability & PER waterfall figure with dual C_avg/N0 top axis."""
    _configure_style()
    rows = data["sensitivity"]
    cn0 = np.array([r[0] for r in rows], dtype=np.float64)
    ebn0 = cn0 - CN0_TO_EBN0_DB
    fl_pct = np.array([r[1] for r in rows], dtype=np.float64) * 100.0
    fx_pct = np.array([r[2] for r in rows], dtype=np.float64) * 100.0
    ch_pct = np.array([r[3] for r in rows], dtype=np.float64) * 100.0

    # Smooth theoretical coherent curves
    eb_th = np.linspace(0.0, 11.2, 400)
    th_0 = theoretical_coherent_decode_prob(eb_th, 0) * 100.0
    th_2 = theoretical_coherent_decode_prob(eb_th, 2) * 100.0
    th_3 = theoretical_coherent_decode_prob(eb_th, 3) * 100.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 6.2), dpi=180)
    fig.subplots_adjust(wspace=0.24, top=0.76, bottom=0.12, left=0.06, right=0.98)

    # ---- Left Panel: Frame Decode Probability (%) ----
    ax1.plot(eb_th, th_0, color="#999999", ls=":", lw=1.4, label="Theory Coherent BPSK (0-bit CRC)")
    ax1.plot(eb_th, th_2, color="#444444", ls="--", lw=1.5, label="Theory Coherent BPSK (≤2-bit CRC)")
    ax1.plot(eb_th, th_3, color="#2b8cbe", ls="-.", lw=1.3, alpha=0.8, label="Theory Coherent BPSK (≤3-bit CRC)")

    ax1.plot(ebn0, fl_pct, "s-", color="#1b9e77", lw=2.0, ms=5.5, label="Float Reference (more1090-equiv)")
    ax1.plot(ebn0, fx_pct, "o-", color="#d95f02", lw=2.3, ms=6.0, label="Fixed-Point v1 (2-Slot Soft Cuckoo)")
    ax1.plot(ebn0, ch_pct, "^-", color="#7570b3", lw=2.1, ms=6.2, label="Fixed-Point Opt (Soft Chase-2/3)")

    # Highlight 50% and 90% decode lines & annotate deltas
    ax1.axhline(50.0, color="#aaaaaa", ls=":", lw=0.9)
    ax1.axhline(90.0, color="#aaaaaa", ls=":", lw=0.9)

    knees = data["knees"]
    fx50_eb = knees["fx_50"] - CN0_TO_EBN0_DB
    ch50_eb = knees["ch_50"] - CN0_TO_EBN0_DB
    delta_50 = knees["fx_50"] - knees["fl_50"]
    delta_90 = knees["fx_90"] - knees["fl_90"]
    chase_gain = knees["fx_50"] - knees["ch_50"]

    ax1.annotate(
        f"50% knee: {fx50_eb:.2f} dB\n(Δ vs Float = {delta_50:+.3f} dB)\n90% Δ = {delta_90:+.3f} dB",
        xy=(fx50_eb, 50.0),
        xytext=(fx50_eb + 1.45, 42.0),
        fontsize=8.6,
        bbox={"boxstyle": "round,pad=0.35", "fc": "#fff7ec", "ec": "#d95f02", "lw": 1.0},
        arrowprops={"arrowstyle": "->", "color": "#d95f02", "lw": 1.2},
    )
    ax1.annotate(
        f"Chase-2/3: {ch50_eb:.2f} dB\n({chase_gain:+.2f} dB gain)",
        xy=(ch50_eb, 50.0),
        xytext=(0.15, 62.0),
        fontsize=8.6,
        bbox={"boxstyle": "round,pad=0.35", "fc": "#f2f0f7", "ec": "#7570b3", "lw": 1.0},
        arrowprops={"arrowstyle": "->", "color": "#7570b3", "lw": 1.2},
    )

    ax1.set_xlim(0.0, 11.0)
    ax1.set_ylim(-2.0, 104.0)
    ax1.set_xlabel(r"$E_{b,\mathrm{data}} / N_0$ (dB)   [= $C_{\mathrm{avg}}/N_0 - 63.01$ dB]")
    ax1.set_ylabel("Frame Decode Probability (%)")
    ax1.set_title("Decode Sensitivity vs. Coherent Theoretical Bounds", pad=12)
    ax1.legend(loc="lower right", frameon=True)

    # Secondary top axis for C_avg/N0 [dB-Hz]
    sec1 = ax1.secondary_xaxis("top", functions=(lambda x: x + CN0_TO_EBN0_DB, lambda x: x - CN0_TO_EBN0_DB))
    sec1.set_xlabel(r"Total Average Burst $C_{\mathrm{avg}} / N_0$ (dB·Hz)", labelpad=6)

    # ---- Right Panel: Packet Error Rate (PER, log scale) ----
    # Note: 0 errors out of 200 frames -> plotted as floor marker at 1 / (2*200) = 2.5e-3 for log scale
    per_floor = 0.0025
    fl_per = np.maximum(1.0 - fl_pct / 100.0, per_floor)
    fx_per = np.maximum(1.0 - fx_pct / 100.0, per_floor)
    ch_per = np.maximum(1.0 - ch_pct / 100.0, per_floor)

    ax2.semilogy(eb_th, np.maximum(1.0 - th_0 / 100.0, 1e-4), color="#999999", ls=":", lw=1.4, label="Theory (0-bit CRC)")
    ax2.semilogy(eb_th, np.maximum(1.0 - th_2 / 100.0, 1e-4), color="#444444", ls="--", lw=1.5, label="Theory (≤2-bit CRC)")
    ax2.semilogy(eb_th, np.maximum(1.0 - th_3 / 100.0, 1e-4), color="#2b8cbe", ls="-.", lw=1.3, alpha=0.8, label="Theory (≤3-bit CRC)")

    # Plot only points up to first zero-error point + one floor marker so waterfall is crisp
    def _waterfall_slice(per_arr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        zero_idxs = np.where(per_arr <= per_floor)[0]
        end = int(zero_idxs[0]) + 1 if len(zero_idxs) > 0 else len(per_arr)
        return ebn0[:end], per_arr[:end]

    x_fl, y_fl = _waterfall_slice(fl_per)
    x_fx, y_fx = _waterfall_slice(fx_per)
    x_ch, y_ch = _waterfall_slice(ch_per)

    ax2.semilogy(x_fl, y_fl, "s-", color="#1b9e77", lw=2.0, ms=5.5, label="Float Reference")
    ax2.semilogy(x_fx, y_fx, "o-", color="#d95f02", lw=2.3, ms=6.0, label="Fixed-Point v1 (Soft Cuckoo)")
    ax2.semilogy(x_ch, y_ch, "^-", color="#7570b3", lw=2.1, ms=6.2, label="Fixed-Point Opt (Soft Chase-2/3)")

    ax2.axhline(per_floor, color="#cc4c02", ls=":", lw=0.9, alpha=0.7)
    ax2.text(9.35, per_floor * 1.18, "0/200 errors floor (<0.5% PER)", ha="right", fontsize=8.3, color="#8c2d04")

    ax2.set_xlim(0.0, 9.5)
    ax2.set_ylim(1.5e-3, 1.3)
    ax2.set_xlabel(r"$E_{b,\mathrm{data}} / N_0$ (dB)")
    ax2.set_ylabel("Packet Error Rate (PER, log scale)")
    ax2.set_title("Packet Error Rate Waterfall (12-bit ADC, ±1 MHz)", pad=12)
    ax2.legend(loc="lower left", frameon=True)

    sec2 = ax2.secondary_xaxis("top", functions=(lambda x: x + CN0_TO_EBN0_DB, lambda x: x - CN0_TO_EBN0_DB))
    sec2.set_xlabel(r"Total Average Burst $C_{\mathrm{avg}} / N_0$ (dB·Hz)", labelpad=6)

    fig.suptitle(
        "FPGA Fixed-Point ADS-B Golden Model: Sensitivity & PER vs. Eb/N0 (200 frames/pt, 12-bit ADC, ±1 MHz)",
        fontsize=13,
        fontweight="bold",
        y=0.97,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def plot_estimation_accuracy(data: dict[str, Any], out_path: Path) -> None:
    """Create 3-panel TOA, Carrier Frequency, and C/N0 accuracy vs. Eb/N0 figure."""
    _configure_style()
    s_rows = [r for r in data["sensitivity"] if r[4] is not None]
    l_rows = data["linearity"]

    s_cn0 = np.array([r[0] for r in s_rows], dtype=np.float64)
    s_eb = s_cn0 - CN0_TO_EBN0_DB
    s_toa_rms = np.array([r[4] for r in s_rows], dtype=np.float64)
    s_dtoa_99 = np.array([r[5] for r in s_rows], dtype=np.float64)
    s_dfreq_99 = np.array([r[6] for r in s_rows], dtype=np.float64)
    s_cn0_bias = np.array([r[7] for r in s_rows], dtype=np.float64)
    s_cn0_p95 = np.array([r[8] for r in s_rows], dtype=np.float64)

    l_cn0 = np.array([r[0] for r in l_rows], dtype=np.float64)
    l_eb = l_cn0 - CN0_TO_EBN0_DB
    l_toa_rms = np.array([r[1] for r in l_rows], dtype=np.float64)
    l_cn0_bias = np.array([r[3] for r in l_rows], dtype=np.float64)
    l_cn0_p95 = np.array([r[4] for r in l_rows], dtype=np.float64)

    # Combine unique sorted points for full 64..85 dB-Hz TOA & C/N0 span
    full_eb = np.concatenate([s_eb, l_eb[1:]])
    full_toa = np.concatenate([s_toa_rms, l_toa_rms[1:]])
    full_bias = np.concatenate([s_cn0_bias, l_cn0_bias[1:]])
    full_p95 = np.concatenate([s_cn0_p95, l_cn0_p95[1:]])

    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15.0, 5.5), dpi=180)
    fig.subplots_adjust(wspace=0.27, top=0.74, bottom=0.13, left=0.055, right=0.985)

    # ---- Panel A: TOA Accuracy ----
    ax1.plot(full_eb, full_toa, "o-", color="#d95f02", lw=2.1, ms=5.5, label="TOA RMSE vs Truth")
    ax1.plot(s_eb, s_dtoa_99, "s--", color="#1b9e77", lw=1.8, ms=5.0, label=r"$|\Delta\mathrm{TOA}_{\mathrm{Fix-Ref}}|$ 99th pct")
    ax1.axhline(15.0, color="#d95f02", ls=":", lw=1.2, label="Spec: RMSE ≤ 15 ns (≥70 dB·Hz)")
    ax1.axhline(25.0, color="#1b9e77", ls=":", lw=1.2, label="Spec: p99 ≤ 25 ns (≥70 dB·Hz)")
    ax1.set_ylim(0, 30)
    ax1.set_xlabel(r"$E_{b,\mathrm{data}} / N_0$ (dB)")
    ax1.set_ylabel("TOA Error (ns)")
    ax1.set_title("Subsample TOA Accuracy", pad=12)
    ax1.legend(loc="upper right", fontsize=8.0)
    s1 = ax1.secondary_xaxis("top", functions=(lambda x: x + CN0_TO_EBN0_DB, lambda x: x - CN0_TO_EBN0_DB))
    s1.set_xlabel(r"$C_{\mathrm{avg}}/N_0$ (dB·Hz)", labelpad=6)

    # ---- Panel B: Carrier Frequency Agreement ----
    ax2.plot(s_eb, s_dfreq_99, "o-", color="#7570b3", lw=2.1, ms=5.5, label=r"$|\Delta f_{\mathrm{Fix-Ref}}|$ 99th pct")
    ax2.axhline(250.0, color="#e7298a", ls="--", lw=1.3, label="Spec: ≤ 250 Hz (≥70 dB·Hz)")
    ax2.set_ylim(0, 300)
    ax2.set_xlabel(r"$E_{b,\mathrm{data}} / N_0$ (dB)")
    ax2.set_ylabel("Frequency Difference (Hz)")
    ax2.set_title("Fixed vs. Float Frequency Delta", pad=12)
    ax2.legend(loc="upper right", fontsize=8.5)
    s2 = ax2.secondary_xaxis("top", functions=(lambda x: x + CN0_TO_EBN0_DB, lambda x: x - CN0_TO_EBN0_DB))
    s2.set_xlabel(r"$C_{\mathrm{avg}}/N_0$ (dB·Hz)", labelpad=6)

    # ---- Panel C: C/N0 Bias & 95th Percentile Error ----
    ax3.axhspan(-0.20, 0.20, color="#1b9e77", alpha=0.12, label="Spec: |bias| ≤ 0.20 dB")
    ax3.plot(full_eb, full_bias, "o-", color="#1b9e77", lw=2.1, ms=5.5, label="Mean Bias (dB)")
    ax3.plot(full_eb, full_p95, "^-", color="#d95f02", lw=2.0, ms=5.5, label=r"$|\Delta \widehat{C/N_0}|$ 95th pct (dB)")
    ax3.axhline(0.50, color="#d95f02", ls="--", lw=1.2, label="Spec: p95 ≤ 0.50 dB (≥72 dB·Hz)")
    ax3.axhline(0.0, color="#666666", ls="-", lw=0.7)
    ax3.set_ylim(-0.40, 1.05)
    ax3.set_xlabel(r"$E_{b,\mathrm{data}} / N_0$ (dB)")
    ax3.set_ylabel(r"$C/N_0$ Estimation Error (dB)")
    ax3.set_title(r"$C_{\mathrm{avg}}/N_0$ Linearity (64–85 dB·Hz)", pad=12)
    ax3.legend(loc="upper right", fontsize=8.0)
    s3 = ax3.secondary_xaxis("top", functions=(lambda x: x + CN0_TO_EBN0_DB, lambda x: x - CN0_TO_EBN0_DB))
    s3.set_xlabel(r"$C_{\mathrm{avg}}/N_0$ (dB·Hz)", labelpad=6)

    fig.suptitle(
        "FPGA Fixed-Point ADS-B Golden Model: TOA, Frequency, and C/N0 Estimation Accuracy vs. Eb/N0",
        fontsize=13,
        fontweight="bold",
        y=0.97,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Plot Eb/N0 sensitivity and accuracy curves")
    parser.add_argument("--out-dir", type=Path, default=Path("doc/figures"))
    parser.add_argument("--run-live", action="store_true", help="Re-run multi-core sweep instead of cached verified data")
    args = parser.parse_args(argv)

    data = _run_live_sweep() if args.run_live else VERIFIED_TEST_DATA
    p1 = args.out_dir / "ebn0_sensitivity_curves.png"
    p2 = args.out_dir / "ebn0_estimation_accuracy.png"
    plot_sensitivity_and_per(data, p1)
    plot_estimation_accuracy(data, p2)

    (args.out_dir / "ebn0_metrics.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {p1}")
    print(f"Wrote {p2}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
