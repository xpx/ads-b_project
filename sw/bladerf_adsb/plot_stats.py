#!/usr/bin/env python3
"""Plot 4-panel live ADS-B RF capture statistics with UTC time axes from CSV logs."""

from __future__ import annotations

import argparse
import csv
import math
from collections import Counter, defaultdict
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import matplotlib.ticker as mticker
import numpy as np

SIM_KNEE_CN0_DBHZ = 66.4
EB_N0_OFFSET_DB = 60.0  # 10 * log10(1e6 bit/s) for 1 Mbps Mode-S ES from C_avg/N0
CALLSIGN_CHARSET = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######"
DEFAULT_MIN_FRAMES = 3
DEFAULT_TOP_N = 6
PASS_BIN_S = 15.0
PASS_GAP_BREAK_S = 90.0


def decode_callsign(payload_hex: str) -> str | None:
    """Decode 8-character Mode-S DF17/DF18 aircraft identification callsign (TC 1..4)."""
    if len(payload_hex) != 28:
        return None
    try:
        b = bytes.fromhex(payload_hex)
    except ValueError:
        return None
    df = (b[0] >> 3) & 0x1F
    if df not in (17, 18):
        return None
    me = b[4:11]
    tc = (me[0] >> 3) & 0x1F
    if not (1 <= tc <= 4):
        return None
    bits = int.from_bytes(me[1:7], "big")
    chars = [CALLSIGN_CHARSET[(bits >> (42 - 6 * i)) & 0x3F] for i in range(8)]
    callsign = "".join(chars).strip().replace("#", "")
    return callsign if callsign else None


def load_frames(csv_paths: list[Path]) -> tuple[list[dict[str, Any]], int]:
    """Load and chronologically sort decoded ADS-B frames from one or more CSV logs."""
    frames: list[dict[str, Any]] = []
    files_loaded = 0

    for path in sorted(csv_paths):
        file_rows = 0
        with path.open("r", encoding="utf-8", errors="ignore") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    unix_s = float(row["unix_s"])
                    icao = row["icao"].strip().lower()
                    err_bits = int(row["err_bits"])
                    cn0 = float(row["cn0_dbhz"])
                    freq_khz = float(row["freq_hz"]) / 1000.0
                    iq_ovf = int(row.get("iq_ovf", "0") or 0)
                    trig_ovf = int(row.get("trig_ovf", "0") or 0)
                    payload = row["payload"].strip().lower()
                except (KeyError, ValueError, TypeError, AttributeError):
                    continue
                if len(icao) != 6 or len(payload) != 28:
                    continue
                if not (math.isfinite(unix_s) and math.isfinite(cn0) and math.isfinite(freq_khz)):
                    continue
                frames.append(
                    {
                        "unix_s": unix_s,
                        "icao": icao,
                        "err_bits": err_bits,
                        "cn0": cn0,
                        "freq_khz": freq_khz,
                        "iq_ovf": iq_ovf,
                        "trig_ovf": trig_ovf,
                        "payload": payload,
                    }
                )
                file_rows += 1
        if file_rows > 0:
            files_loaded += 1

    frames.sort(key=lambda r: r["unix_s"])
    return frames, files_loaded


def choose_bin_minutes(span_seconds: float, requested_bin_min: int) -> int:
    """Pick a clean time-histogram bin size in minutes when auto (0) is requested."""
    if requested_bin_min > 0:
        return requested_bin_min
    span_hours = span_seconds / 3600.0
    if span_hours <= 3.0:
        return 1
    if span_hours <= 18.0:
        return 5
    if span_hours <= 36.0:
        return 10
    return 15


def format_utc_axis(ax: plt.Axes) -> None:
    """Configure an unambiguous UTC date/time x-axis formatter with date on day boundaries."""
    locator = mdates.AutoDateLocator(tz=UTC, minticks=6, maxticks=9)
    ax.xaxis.set_major_locator(locator)

    def _fmt(x: float, pos: int) -> str:
        dt = mdates.num2date(x, tz=UTC)
        ticks = ax.get_xticks()
        # Show date underneath the first visible tick and whenever the UTC date changes
        xlo, xhi = ax.get_xlim()
        visible = [t for t in ticks if xlo <= t <= xhi]
        show_date = False
        if not visible or abs(x - visible[0]) < 1e-9:
            show_date = True
        else:
            prev_ticks = [t for t in visible if t < x - 1e-9]
            if prev_ticks:
                prev_dt = mdates.num2date(prev_ticks[-1], tz=UTC)
                if prev_dt.date() != dt.date():
                    show_date = True
        if show_date:
            return f"{dt:%H:%M}\n{dt:%b %d}"
        return f"{dt:%H:%M}"

    ax.xaxis.set_major_formatter(mticker.FuncFormatter(_fmt))


def format_span(t0: float, t1: float) -> str:
    """Format total capture duration and UTC window for the figure title."""
    dt_s = max(0.0, t1 - t0)
    dur_str = f"{dt_s / 60.0:.1f} min" if dt_s < 7200.0 else f"{dt_s / 3600.0:.1f} hr"
    d0 = datetime.fromtimestamp(t0, tz=UTC)
    d1 = datetime.fromtimestamp(t1, tz=UTC)
    win_str = (
        f"{d0:%Y-%m-%d %H:%M}–{d1:%H:%M} UTC"
        if d0.date() == d1.date()
        else f"{d0:%Y-%m-%d %H:%M}–{d1:%m-%d %H:%M} UTC"
    )
    return f"{dur_str}, {win_str}"


def make_plot(
    frames: list[dict[str, Any]],
    num_files: int,
    out_path: Path,
    min_frames: int = DEFAULT_MIN_FRAMES,
    bin_min: int = 0,
    top_n: int = DEFAULT_TOP_N,
    metric: str = "ebn0",
) -> Path:
    """Render and save the 4-panel RF capture statistics figure with UTC time axes."""
    if not frames:
        raise ValueError("No frames to plot.")
    if metric not in ("ebn0", "cn0"):
        raise ValueError(f"Unsupported metric {metric!r}; expected 'ebn0' or 'cn0'")

    sig_offset = EB_N0_OFFSET_DB if metric == "ebn0" else 0.0
    metric_name = "Eb/N0" if metric == "ebn0" else "C/N0"
    metric_unit = "dB" if metric == "ebn0" else "dB-Hz"
    metric_axis = f"{metric_name} ({metric_unit})"
    sim_knee = SIM_KNEE_CN0_DBHZ - sig_offset

    unix_arr = np.array([f["unix_s"] for f in frames], dtype=float)
    err_arr = np.array([f["err_bits"] for f in frames], dtype=int)
    sig_arr = np.array([f["cn0"] - sig_offset for f in frames], dtype=float)
    freq_arr = np.array([f["freq_khz"] for f in frames], dtype=float)
    total_ovf = sum(f["iq_ovf"] + f["trig_ovf"] for f in frames)

    icao_counts: Counter[str] = Counter(f["icao"] for f in frames)
    confirmed_icaos = {ic for ic, c in icao_counts.items() if c >= min_frames}
    is_conf = np.array([f["icao"] in confirmed_icaos for f in frames], dtype=bool)

    # Decode callsigns (prefer err=0 frames, fall back to any frame)
    cs_e0: dict[str, Counter[str]] = defaultdict(Counter)
    cs_any: dict[str, Counter[str]] = defaultdict(Counter)
    for f in frames:
        ic = f["icao"]
        if ic not in confirmed_icaos:
            continue
        cs = decode_callsign(f["payload"])
        if cs:
            cs_any[ic][cs] += 1
            if f["err_bits"] == 0:
                cs_e0[ic][cs] += 1

    callsigns: dict[str, str] = {}
    for ic in confirmed_icaos:
        if cs_e0[ic]:
            callsigns[ic] = cs_e0[ic].most_common(1)[0][0]
        elif cs_any[ic]:
            callsigns[ic] = cs_any[ic].most_common(1)[0][0]

    t_min = float(unix_arr[0])
    t_max = float(unix_arr[-1])
    span_s = max(60.0, t_max - t_min)
    eff_bin_min = choose_bin_minutes(span_s, bin_min)
    bin_s = float(eff_bin_min * 60)

    # Align time bins to clean multiples of bin_s in UTC
    t_start_bin = math.floor(t_min / bin_s) * bin_s
    t_end_bin = math.ceil(t_max / bin_s) * bin_s
    n_bins = max(1, int(round((t_end_bin - t_start_bin) / bin_s)))

    c_e0 = np.zeros(n_bins, dtype=float)
    c_e1 = np.zeros(n_bins, dtype=float)
    c_e2 = np.zeros(n_bins, dtype=float)
    c_noise = np.zeros(n_bins, dtype=float)
    ac_per_bin: list[set[str]] = [set() for _ in range(n_bins)]

    bin_idx_arr = np.clip(((unix_arr - t_start_bin) // bin_s).astype(int), 0, n_bins - 1)
    for idx, f, conf in zip(bin_idx_arr, frames, is_conf, strict=True):
        if conf:
            eb = f["err_bits"]
            if eb == 0:
                c_e0[idx] += 1.0
            elif eb == 1:
                c_e1[idx] += 1.0
            else:
                c_e2[idx] += 1.0
            ac_per_bin[idx].add(f["icao"])
        else:
            c_noise[idx] += 1.0

    # Normalize frame counts to Frames / min
    r_e0 = c_e0 / eff_bin_min
    r_e1 = c_e1 / eff_bin_min
    r_e2 = c_e2 / eff_bin_min
    r_noise = c_noise / eff_bin_min
    active_ac = np.array([len(s) for s in ac_per_bin], dtype=float)

    bin_centers_s = t_start_bin + (np.arange(n_bins) + 0.5) * bin_s
    bin_centers_dt = [datetime.fromtimestamp(ts, tz=UTC) for ts in bin_centers_s]
    bar_width_days = (bin_s / 86400.0) * 0.88

    dt_xlim_lo = datetime.fromtimestamp(t_start_bin - 0.015 * span_s, tz=UTC)
    dt_xlim_hi = datetime.fromtimestamp(t_end_bin + 0.015 * span_s, tz=UTC)

    fig = plt.figure(figsize=(14.5, 9.6), dpi=150)
    log_word = "log" if num_files == 1 else "logs"
    fig.suptitle(
        f"bladeRF x115 Live 1090 MHz RF Capture — {len(frames):,} frames across {num_files} {log_word} "
        f"({format_span(t_min, t_max)} | {len(confirmed_icaos)} aircraft, {total_ovf} ovf/clips)",
        fontsize=11.0,
        fontweight="bold",
        y=0.975,
    )

    gs = fig.add_gridspec(
        2, 2, left=0.06, right=0.97, top=0.92, bottom=0.085, wspace=0.22, hspace=0.33
    )

    # ------------------------------------------------------------------
    # 1. Top-Left: Frame Rate & Active Aircraft Over Time (UTC)
    # ------------------------------------------------------------------
    ax1 = fig.add_subplot(gs[0, 0])
    b0 = ax1.bar(
        bin_centers_dt,
        r_e0,
        width=bar_width_days,
        color="tab:green",
        alpha=0.85,
        label="Real err=0",
        linewidth=0,
    )
    b1 = ax1.bar(
        bin_centers_dt,
        r_e1,
        width=bar_width_days,
        bottom=r_e0,
        color="tab:orange",
        alpha=0.85,
        label="Real err=1",
        linewidth=0,
    )
    b2 = ax1.bar(
        bin_centers_dt,
        r_e2,
        width=bar_width_days,
        bottom=r_e0 + r_e1,
        color="tab:red",
        alpha=0.85,
        label="Real err=2",
        linewidth=0,
    )
    bn = ax1.bar(
        bin_centers_dt,
        r_noise,
        width=bar_width_days,
        bottom=r_e0 + r_e1 + r_e2,
        color="#a6a6a6",
        alpha=0.85,
        label="Noise/unconfirmed",
        linewidth=0,
    )

    ax1_r = ax1.twinx()
    ac_label = (
        "Active aircraft/min" if eff_bin_min == 1 else f"Active aircraft/{eff_bin_min}m"
    )
    (l_ac,) = ax1_r.plot(
        bin_centers_dt,
        active_ac,
        color="tab:blue",
        lw=1.4,
        label=ac_label,
    )

    ax1.set_xlim(dt_xlim_lo, dt_xlim_hi)
    ax1.set_ylim(0, max(10.0, float(np.max(r_e0 + r_e1 + r_e2 + r_noise)) * 1.15))
    ax1_r.set_ylim(0, max(2.0, float(np.max(active_ac)) * 1.32))
    ax1_r.yaxis.set_major_locator(mticker.MaxNLocator(integer=True))
    ax1.set_xlabel("Time (UTC)")
    ax1.set_ylabel("Frames / min")
    ax1_r.set_ylabel(
        "Active Aircraft / min"
        if eff_bin_min == 1
        else f"Active Aircraft / {eff_bin_min}-min bin",
        color="tab:blue",
    )
    ax1_r.tick_params(axis="y", labelcolor="tab:blue")
    ax1.set_title(f"Frame Rate & Active Aircraft Over Time ({eff_bin_min}-min bins, UTC)")
    ax1.grid(True, alpha=0.25)
    format_utc_axis(ax1)

    handles = [b0, b1, b2, bn, l_ac]
    labels = [h.get_label() for h in handles]
    ax1.legend(handles, labels, loc="upper right", ncol=2, fontsize=8.0, framealpha=0.92)

    # ------------------------------------------------------------------
    # 2. Top-Right: Signal-Quality Distribution by Error Correction & Sensitivity Floor
    # ------------------------------------------------------------------
    ax2 = fig.add_subplot(gs[0, 1])
    sig_e0 = sig_arr[is_conf & (err_arr == 0)]
    sig_e1 = sig_arr[is_conf & (err_arr == 1)]
    sig_e2 = sig_arr[is_conf & (err_arr == 2)]
    sig_noise = sig_arr[~is_conf]

    hist_lo = 45.0 - sig_offset
    hist_hi = max(96.0 - sig_offset, math.ceil(float(np.max(sig_arr)) + 1.0))
    bins = np.arange(hist_lo, hist_hi + 1.0, 1.0)

    if len(sig_e0):
        ax2.hist(
            sig_e0,
            bins=bins,
            color="tab:green",
            alpha=0.68,
            label=f"Real err=0 (med {np.median(sig_e0):.1f})",
        )
    if len(sig_e1):
        ax2.hist(
            sig_e1,
            bins=bins,
            color="tab:orange",
            alpha=0.68,
            label=f"Real err=1 (med {np.median(sig_e1):.1f})",
        )
    if len(sig_e2):
        ax2.hist(
            sig_e2,
            bins=bins,
            color="tab:red",
            alpha=0.68,
            label=f"Real err=2 (med {np.median(sig_e2):.1f})",
        )
    if len(sig_noise):
        ax2.hist(
            sig_noise,
            bins=bins,
            histtype="step",
            color="#222222",
            ls="--",
            lw=1.5,
            label=f"Noise hits (med {np.median(sig_noise):.1f})",
        )

    ax2.axvline(
        sim_knee,
        color="tab:blue",
        ls=":",
        lw=1.5,
        label=f"Sim 50% knee ({sim_knee:.1f} {metric_unit})",
    )
    ax2.set_yscale("log")
    ax2.set_xlim(hist_lo - 2.0, hist_hi + 2.0)
    ax2.set_ylim(bottom=0.7)
    ax2.set_xlabel(metric_axis)
    ax2.set_ylabel("Frame Count (log)")
    ax2.set_title(f"{metric_name} Distribution by Error Correction & Sensitivity Floor")
    ax2.grid(True, alpha=0.25)
    ax2.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    # ------------------------------------------------------------------
    # 3. Bottom-Left: Pass Profiles — Time-Series of Top N Aircraft (UTC)
    # ------------------------------------------------------------------
    ax3 = fig.add_subplot(gs[1, 0])
    top_aircraft = [ic for ic, _ in icao_counts.most_common() if ic in confirmed_icaos][:top_n]
    ac_frames: dict[str, list[tuple[float, float]]] = defaultdict(list)
    top_set = set(top_aircraft)
    for f in frames:
        if f["icao"] in top_set:
            ac_frames[f["icao"]].append((f["unix_s"], f["cn0"] - sig_offset))

    for ic in top_aircraft:
        pts = ac_frames[ic]
        by_slot: dict[int, list[float]] = defaultdict(list)
        for ts, sig_val in pts:
            slot = int(math.floor(ts / PASS_BIN_S))
            by_slot[slot].append(sig_val)
        slots = sorted(by_slot.keys())
        xs: list[Any] = []
        ys: list[float] = []
        prev_t: float | None = None
        for slot in slots:
            t_mid = (slot + 0.5) * PASS_BIN_S
            if prev_t is not None and (t_mid - prev_t) > PASS_GAP_BREAK_S:
                xs.append(datetime.fromtimestamp(0.5 * (prev_t + t_mid), tz=UTC))
                ys.append(float("nan"))
            xs.append(datetime.fromtimestamp(t_mid, tz=UTC))
            ys.append(float(np.median(by_slot[slot])))
            prev_t = t_mid

        cs = callsigns.get(ic)
        lbl = f"{cs} ({ic}, {icao_counts[ic]:,})" if cs else f"{ic} ({icao_counts[ic]:,})"
        ax3.plot(xs, ys, lw=1.5, label=lbl)

    ax3.axhline(sim_knee, color="gray", ls=":", lw=1.1, alpha=0.8)
    ax3.set_xlim(dt_xlim_lo, dt_xlim_hi)
    conf_sig = sig_arr[is_conf]
    y_lo = (
        min(58.0 - sig_offset, math.floor(float(np.percentile(conf_sig, 0.1)) - 1.0))
        if len(conf_sig)
        else 58.0 - sig_offset
    )
    y_hi = (
        max(97.5 - sig_offset, math.ceil(float(np.max(conf_sig)) + 2.0))
        if len(conf_sig)
        else 97.5 - sig_offset
    )
    ax3.set_ylim(y_lo, y_hi)
    ax3.set_xlabel("Time (UTC)")
    ax3.set_ylabel(metric_axis)
    ax3.set_title(
        f"Pass Profiles — {metric_name} Time-Series of Top {len(top_aircraft)} Aircraft (15s median)"
    )
    ax3.grid(True, alpha=0.25)
    format_utc_axis(ax3)
    ax3.legend(loc="upper center", ncol=2, fontsize=8.0, framealpha=0.92)

    # ------------------------------------------------------------------
    # 4. Bottom-Right: Carrier Frequency Offset vs. Signal Metric (Confirmed Aircraft)
    # ------------------------------------------------------------------
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.axvline(0.0, color="gray", lw=0.9, alpha=0.75, zorder=1)
    for err_val, color, lbl, alpha, zord in (
        (2, "tab:red", "err=2", 0.32, 2),
        (1, "tab:orange", "err=1", 0.35, 3),
        (0, "tab:green", "err=0", 0.40, 4),
    ):
        mask = is_conf & (err_arr == err_val)
        if np.any(mask):
            ax4.scatter(
                freq_arr[mask],
                sig_arr[mask],
                s=7,
                alpha=alpha,
                color=color,
                label=lbl,
                linewidths=0,
                zorder=zord,
            )

    conf_freq = freq_arr[is_conf]
    if len(conf_freq):
        f_lo = float(np.percentile(conf_freq, 0.05))
        f_hi = float(np.percentile(conf_freq, 99.95))
        pad = max(12.0, 0.05 * (f_hi - f_lo))
        ax4.set_xlim(f_lo - pad, f_hi + pad)
    ax4.set_ylim(y_lo, y_hi)
    ax4.set_xlabel("Carrier Frequency Offset from 1090.0 MHz (kHz)")
    ax4.set_ylabel(metric_axis)
    ax4.set_title(
        f"Carrier Frequency Offset vs. {metric_name} ({len(confirmed_icaos)} Confirmed Aircraft)"
    )
    ax4.grid(True, alpha=0.25)
    leg4 = ax4.legend(loc="upper right", fontsize=8.5, framealpha=0.92)
    for lh in leg4.legend_handles:
        if lh is not None:
            lh.set_alpha(0.95)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    return out_path


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Plot 4-panel ADS-B RF capture statistics with UTC time axes from CSV logs."
    )
    p.add_argument(
        "csvs",
        nargs="+",
        type=Path,
        help="One or more CSV log files written by `adsb-bladerf run/rf --csv`",
    )
    p.add_argument(
        "--out",
        type=Path,
        default=Path("logs/rf_adsb_all_stats.png"),
        help="Output PNG path (default: logs/rf_adsb_all_stats.png)",
    )
    p.add_argument(
        "--min-frames",
        type=int,
        default=DEFAULT_MIN_FRAMES,
        help=f"Minimum frames per ICAO to count as a confirmed aircraft (default: {DEFAULT_MIN_FRAMES})",
    )
    p.add_argument(
        "--bin-min",
        type=int,
        default=0,
        help="Time-series bin width in minutes (default: 0 = auto based on capture span)",
    )
    p.add_argument(
        "--top-n",
        type=int,
        default=DEFAULT_TOP_N,
        help=f"Number of top aircraft to plot in pass profiles (default: {DEFAULT_TOP_N})",
    )
    p.add_argument(
        "--metric",
        choices=("ebn0", "cn0"),
        default="ebn0",
        help="Signal quality metric to plot: ebn0 (dB, default) or cn0 (dB-Hz)",
    )
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    frames, num_files = load_frames(args.csvs)
    if not frames:
        raise SystemExit("No valid ADS-B frames loaded from input CSVs.")
    icao_counts = Counter(f["icao"] for f in frames)
    n_conf = sum(1 for c in icao_counts.values() if c >= args.min_frames)
    print(
        f"Loaded {len(frames):,} frames from {num_files} CSV file(s) "
        f"({n_conf} confirmed aircraft, {format_span(frames[0]['unix_s'], frames[-1]['unix_s'])})"
    )
    make_plot(
        frames,
        num_files,
        args.out,
        min_frames=args.min_frames,
        bin_min=args.bin_min,
        top_n=args.top_n,
        metric=args.metric,
    )
    print(f"Saved: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
