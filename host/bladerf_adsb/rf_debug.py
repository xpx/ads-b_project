"""Real-RF diagnostics, streaming SigMF writer, 4-panel PNG plots, and FPGA-vs-reference comparator."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np

from sim.golden_model.config import ModelConfig, RuntimeCsr
from sim.golden_model.float_ref import decode_float_reference
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.reference import (
    DecodedLike,
    compare_against_reference,
    find_more1090_binary,
    run_external_more1090_avr,
)
from sim.golden_model.stage6a_framing import DecodedFrame

from .protocol import FpgaIqBlockRecord


def normalize_sigmf_prefix(path: Path) -> Path:
    """Accept 'foo', 'foo.sigmf-meta', or 'foo.sigmf-data' and return base prefix Path('foo')."""
    s = str(path)
    for suf in (".sigmf-meta", ".sigmf-data"):
        if s.endswith(suf):
            return Path(s[: -len(suf)])
    return Path(path)


@dataclass
class SigMfGap:
    """Detected discontinuity in FPGA shell_sample_cnt across IQ blocks."""

    block_index: int
    expected_sample_cnt: int
    got_sample_cnt: int
    dropped_samples: int

    def to_dict(self) -> dict[str, int]:
        return {
            "block_index": self.block_index,
            "expected_sample_cnt": self.expected_sample_cnt,
            "got_sample_cnt": self.got_sample_cnt,
            "dropped_samples": self.dropped_samples,
        }


class SigMfIqWriter:
    """Streams FpgaIqBlockRecord payloads to a compliant 8.000 Msps ci16_le SigMF recording."""

    def __init__(
        self,
        prefix: Path,
        *,
        sample_rate_hz: float = 8_000_000.0,
        center_freq_hz: float = 1_090_000_000.0,
        hw_desc: str = "Nuand bladeRF 1.0 x115 (adsb_more1090 post-DDC IQ tap)",
        extra_metadata: dict[str, Any] | None = None,
        max_bytes: int | None = None,
    ) -> None:
        base = normalize_sigmf_prefix(prefix)
        base.parent.mkdir(parents=True, exist_ok=True)
        self.meta_path = Path(f"{base}.sigmf-meta")
        self.data_path = Path(f"{base}.sigmf-data")
        self.sample_rate_hz = float(sample_rate_hz)
        self.center_freq_hz = float(center_freq_hz)
        self.hw_desc = hw_desc
        self.extra_metadata = dict(extra_metadata or {})
        self.max_bytes: int | None = int(max_bytes) if (max_bytes and max_bytes > 0) else None
        self.bytes_written: int = 0
        self.capped: bool = False
        self._start_utc = datetime.now(tz=UTC).isoformat(timespec="milliseconds")
        self._fh = self.data_path.open("wb")
        self.first_sample_cnt: int | None = None
        self._expected_next_scnt: int | None = None
        self.total_samples: int = 0
        self.blocks_written: int = 0
        self.gaps: list[SigMfGap] = []
        self._closed = False

    def write_block(self, rec: FpgaIqBlockRecord) -> bool:
        """Write an IQ block up to max_bytes cap; returns False once cap is reached."""
        if self._closed or self.capped:
            return False
        payload = rec.samples_bytes
        n_samples = rec.num_samples
        if self.max_bytes is not None:
            rem_bytes = self.max_bytes - self.bytes_written
            rem_samples = max(0, rem_bytes // 4)
            if rem_samples == 0:
                self.capped = True
                self.close()
                return False
            if n_samples > rem_samples:
                n_samples = rem_samples
                payload = payload[: n_samples * 4]
                self.capped = True
        if self.first_sample_cnt is None:
            self.first_sample_cnt = rec.first_sample_cnt
        elif self._expected_next_scnt is not None and rec.first_sample_cnt != self._expected_next_scnt:
            dropped = (rec.first_sample_cnt - self._expected_next_scnt) & ((1 << 48) - 1)
            self.gaps.append(
                SigMfGap(
                    block_index=self.blocks_written,
                    expected_sample_cnt=self._expected_next_scnt,
                    got_sample_cnt=rec.first_sample_cnt,
                    dropped_samples=int(dropped),
                )
            )
        self._fh.write(payload)
        self.bytes_written += len(payload)
        self.total_samples += n_samples
        self.blocks_written += 1
        self._expected_next_scnt = (rec.first_sample_cnt + n_samples) & ((1 << 48) - 1)
        if self.capped or (self.max_bytes is not None and self.bytes_written >= self.max_bytes):
            self.capped = True
            self.close()
            return False
        return True

    def flush(self) -> None:
        if not self._closed:
            self._fh.flush()

    def close(self) -> dict[str, Any]:
        if not self._closed:
            self._fh.flush()
            self._fh.close()
            self._closed = True
            annotations: list[dict[str, Any]] = []
            for g in self.gaps:
                annotations.append(
                    {
                        "core:sample_start": max(
                            0, g.expected_sample_cnt - (self.first_sample_cnt or 0)
                        ),
                        "core:sample_count": g.dropped_samples,
                        "core:label": f"usb_iq_gap_{g.dropped_samples}_samples",
                    }
                )
            meta: dict[str, Any] = {
                "global": {
                    "core:datatype": "ci16_le",
                    "core:sample_rate": self.sample_rate_hz,
                    "core:hw": self.hw_desc,
                    "core:version": "1.0.0",
                    "adsb:first_sample_cnt": self.first_sample_cnt,
                    "adsb:total_samples": self.total_samples,
                    "adsb:blocks_written": self.blocks_written,
                    "adsb:gap_count": len(self.gaps),
                    "adsb:capped": self.capped,
                    **self.extra_metadata,
                },
                "captures": [
                    {
                        "core:sample_start": 0,
                        "core:frequency": self.center_freq_hz,
                        "core:datetime": self._start_utc,
                    }
                ],
                "annotations": annotations,
            }
            self.meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        return {
            "meta_path": str(self.meta_path),
            "data_path": str(self.data_path),
            "first_sample_cnt": self.first_sample_cnt,
            "total_samples": self.total_samples,
            "bytes_written": self.bytes_written,
            "size_mb": round(self.bytes_written / (1024.0 * 1024.0), 3),
            "capped": self.capped,
            "duration_s": round(self.total_samples / self.sample_rate_hz, 6),
            "blocks_written": self.blocks_written,
            "gap_count": len(self.gaps),
            "total_dropped_samples": sum(g.dropped_samples for g in self.gaps),
            "gaps": [g.to_dict() for g in self.gaps[:10]],
        }


def load_ci16_iq(data_path: Path, max_samples: int | None = None) -> np.ndarray:
    """Load ci16_le SigMF data into shape (N, 2) int16 array."""
    raw = np.fromfile(data_path, dtype="<i2", count=(max_samples * 2) if max_samples else -1)
    n = len(raw) // 2
    return raw[: n * 2].reshape(n, 2)


def _finite_or_none(val: float, digits: int = 3) -> float | None:
    if math.isnan(val) or math.isinf(val):
        return None
    return round(float(val), digits)


def analyze_iq_samples(
    iq_ci16: np.ndarray,
    fs_hz: float = 8_000_000.0,
    *,
    full_scale: float = 32767.0,
) -> dict[str, Any]:
    """Compute RF front-end health stats: DC offset, RMS/dBFS, clipping, Welch PSD, and burst peaks."""
    arr = np.asarray(iq_ci16, dtype=np.int16)
    if arr.ndim == 1:
        n = len(arr) // 2
        arr = arr[: n * 2].reshape(n, 2)
    n = int(arr.shape[0])
    if n == 0:
        return {"num_samples": 0, "duration_ms": 0.0}

    i_f = arr[:, 0].astype(np.float64)
    q_f = arr[:, 1].astype(np.float64)
    dc_i = float(np.mean(i_f))
    dc_q = float(np.mean(q_f))

    i_ac = i_f - dc_i
    q_ac = q_f - dc_q
    rms_i = float(np.sqrt(np.mean(i_ac * i_ac)))
    rms_q = float(np.sqrt(np.mean(q_ac * q_ac)))
    # Complex RMS magnitude sqrt(E[|x|^2]) = sqrt(rms_i^2 + rms_q^2)
    rms_total = float(math.sqrt(rms_i * rms_i + rms_q * rms_q))
    rms_dbfs = 20.0 * math.log10(max(rms_total, 1e-12) / full_scale)

    abs_i = np.abs(arr[:, 0].astype(np.int32))
    abs_q = np.abs(arr[:, 1].astype(np.int32))
    peak_abs = int(max(int(np.max(abs_i)), int(np.max(abs_q))))
    peak_dbfs = 20.0 * math.log10(max(float(peak_abs), 1e-12) / full_scale)
    clip_thresh = int(full_scale) - 1
    clip_mask = (abs_i >= clip_thresh) | (abs_q >= clip_thresh)
    clip_samples = int(np.sum(clip_mask))
    clip_fraction = clip_samples / float(n)

    # Welch PSD (up to 4096-pt Hann FFT, capped to power of 2 <= N, average <= 128 segments)
    nfft = 4096
    while nfft > n and nfft > 64:
        nfft //= 2
    psd_summary: dict[str, Any] = {}
    if n >= 64:
        z = (i_ac + 1j * q_ac) / full_scale
        step = max(nfft // 2, 1)
        n_segs = max(1, (n - nfft) // step + 1)
        # Subsample evenly across long captures so Welch PSD stays fast (<0.1 s)
        seg_indices = np.linspace(0, n_segs - 1, min(n_segs, 128), dtype=np.int64)
        win = np.hanning(nfft)
        win_norm = float(np.sum(win * win))
        acc_psd = np.zeros(nfft, dtype=np.float64)
        for s_idx in seg_indices:
            s0 = int(s_idx) * step
            seg = z[s0 : s0 + nfft] * win
            spec = np.fft.fft(seg)
            acc_psd += (spec.real * spec.real + spec.imag * spec.imag) / (win_norm * nfft)
        acc_psd /= float(len(seg_indices))
        psd_shift = np.fft.fftshift(acc_psd)
        freqs = np.fft.fftshift(np.fft.fftfreq(nfft, d=1.0 / fs_hz))
        psd_db = 10.0 * np.log10(np.maximum(psd_shift, 1e-20))
        med_db = float(np.median(psd_db))

        inband = np.abs(freqs) <= 1_100_000.0
        inband_pwr = float(np.sum(psd_shift[inband])) * nfft
        outband_pwr = float(np.sum(psd_shift[~inband])) * nfft
        inband_dbfs = 10.0 * math.log10(max(inband_pwr, 1e-20))
        outband_dbfs = 10.0 * math.log10(max(outband_pwr, 1e-20))

        # Local-max CW spurs > 6 dB above median PSD floor
        spurs: list[dict[str, float]] = []
        if nfft >= 8:
            is_peak = np.zeros(nfft, dtype=bool)
            is_peak[1:-1] = (psd_db[1:-1] > psd_db[:-2]) & (psd_db[1:-1] >= psd_db[2:])
            cand = np.flatnonzero(is_peak & ((psd_db - med_db) >= 6.0))
            cand_sorted = cand[np.argsort(psd_db[cand])[::-1]][:8]
            for k in cand_sorted:
                spurs.append(
                    {
                        "freq_hz": round(float(freqs[k]), 1),
                        "power_dbfs": round(float(psd_db[k]), 2),
                        "above_floor_db": round(float(psd_db[k] - med_db), 2),
                    }
                )
        psd_summary = {
            "nfft": nfft,
            "segments_averaged": int(len(seg_indices)),
            "median_bin_dbfs": round(med_db, 2),
            "inband_power_dbfs": round(inband_dbfs, 2),
            "outband_power_dbfs": round(outband_dbfs, 2),
            "top_spurs": spurs,
        }

    # 8 us (64-sample @ 8 Msps) moving-average power envelope burst detector
    win_len = max(1, int(round(8e-6 * fs_hz)))
    pwr = (i_ac * i_ac + q_ac * q_ac) / (full_scale * full_scale)
    if n >= win_len * 2:
        csum = np.empty(n + 1, dtype=np.float64)
        csum[0] = 0.0
        np.cumsum(pwr, out=csum[1:])
        env = (csum[win_len:] - csum[:-win_len]) / float(win_len)
        # Stride by 32 samples (~4 us) for fast peak finding
        stride = max(1, win_len // 2)
        env_ds = env[::stride]
        med_env = float(np.median(env_ds))
        snr_db = 10.0 * np.log10(np.maximum(env_ds, 1e-20) / max(med_env, 1e-20))
        above = np.flatnonzero(snr_db >= 10.0)
        top_bursts: list[dict[str, Any]] = []
        # Non-maximum suppression within +-150 us (~1200 samples)
        nms_bins = max(1, int(round(150e-6 * fs_hz / stride)))
        used = np.zeros(len(env_ds), dtype=bool)
        if len(above) > 0:
            order = above[np.argsort(snr_db[above])[::-1]]
            burst_count = 0
            for idx in order:
                if used[idx]:
                    continue
                burst_count += 1
                lo = max(0, int(idx) - nms_bins)
                hi = min(len(env_ds), int(idx) + nms_bins + 1)
                used[lo:hi] = True
                if len(top_bursts) < 5:
                    s_idx = int(idx) * stride
                    top_bursts.append(
                        {
                            "sample_idx": s_idx,
                            "time_s": round(s_idx / fs_hz, 6),
                            "snr_db": round(float(snr_db[idx]), 2),
                        }
                    )
        else:
            burst_count = 0
        max_burst_snr_db = round(float(np.max(snr_db)), 2)
    else:
        burst_count = 0
        max_burst_snr_db = 0.0
        top_bursts = []

    return {
        "num_samples": n,
        "duration_ms": round(1e3 * n / fs_hz, 3),
        "dc_i_lsb": round(dc_i, 3),
        "dc_q_lsb": round(dc_q, 3),
        "dc_l1_lsb": round(abs(dc_i) + abs(dc_q), 3),
        "rms_i_lsb": round(rms_i, 3),
        "rms_q_lsb": round(rms_q, 3),
        "rms_total_lsb": round(rms_total, 3),
        "rms_dbfs": round(rms_dbfs, 2),
        "peak_abs_lsb": peak_abs,
        "peak_dbfs": round(peak_dbfs, 2),
        "clip_samples": clip_samples,
        "clip_fraction": round(clip_fraction, 6),
        "psd": psd_summary,
        "burst_candidates_10db": burst_count,
        "max_burst_snr_db": max_burst_snr_db,
        "top_bursts": top_bursts,
    }


def save_rf_diagnostic_plot(
    iq_ci16: np.ndarray,
    fs_hz: float,
    out_png: Path,
    stats: dict[str, Any],
    *,
    fpga_frames: list[DecodedFrame] | None = None,
    first_sample_cnt: int = 0,
    full_scale: float = 32767.0,
) -> Path:
    """Save a 4-panel RF diagnostic PNG (envelope, Welch PSD, I/Q histogram, burst zoom)."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_png = Path(out_png)
    out_png.parent.mkdir(parents=True, exist_ok=True)

    arr = np.asarray(iq_ci16, dtype=np.int16)
    if arr.ndim == 1:
        n = len(arr) // 2
        arr = arr[: n * 2].reshape(n, 2)
    n = int(arr.shape[0])
    i_f = arr[:, 0].astype(np.float64)
    q_f = arr[:, 1].astype(np.float64)
    i_ac = i_f - np.mean(i_f)
    q_ac = q_f - np.mean(q_f)

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), dpi=130)
    fig.suptitle(
        f"bladeRF x115 Post-DDC RF Diagnostics — {n:,} samples ({1e3 * n / fs_hz:.2f} ms @ {fs_hz / 1e6:.1f} Msps) | "
        f"RMS={stats.get('rms_dbfs', 0):.1f} dBFS | DC=({stats.get('dc_i_lsb', 0):+.1f}, {stats.get('dc_q_lsb', 0):+.1f}) LSB | "
        f"Clip={stats.get('clip_samples', 0)}",
        fontsize=11,
    )

    # Panel 1: Power envelope over time + FPGA frame markers
    ax = axes[0, 0]
    pwr = (i_ac * i_ac + q_ac * q_ac) / (full_scale * full_scale)
    bin_sz = max(1, n // 2000)
    n_bins = n // bin_sz
    if n_bins > 0:
        env_peak = np.max(pwr[: n_bins * bin_sz].reshape(n_bins, bin_sz), axis=1)
        env_avg = np.mean(pwr[: n_bins * bin_sz].reshape(n_bins, bin_sz), axis=1)
        t_ms = (np.arange(n_bins) * bin_sz + bin_sz * 0.5) * (1e3 / fs_hz)
        ax.plot(t_ms, 10.0 * np.log10(np.maximum(env_peak, 1e-12)), lw=0.7, alpha=0.8, label="Peak env")
        ax.plot(t_ms, 10.0 * np.log10(np.maximum(env_avg, 1e-12)), lw=0.9, label="Mean env")
    if fpga_frames:
        colors = {0: "tab:green", 1: "tab:orange", 2: "tab:red"}
        for fr in fpga_frames:
            rel_s = fr.toa_samples - first_sample_cnt
            if 0.0 <= rel_s <= n:
                ax.axvline(
                    rel_s * (1e3 / fs_hz),
                    color=colors.get(fr.err_bits, "tab:purple"),
                    alpha=0.55,
                    lw=0.8,
                )
    ax.set_title("Time-Domain Envelope & Decoded Frame Markers")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Power (dBFS)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # Panel 2: Welch PSD (-fs/2 .. +fs/2) with +-1.1 MHz ADS-B search band
    ax = axes[0, 1]
    nfft = int(stats.get("psd", {}).get("nfft", 4096))
    if n >= nfft >= 64:
        z = (i_ac + 1j * q_ac) / full_scale
        step = max(nfft // 2, 1)
        n_segs = max(1, (n - nfft) // step + 1)
        seg_idx = np.linspace(0, n_segs - 1, min(n_segs, 128), dtype=np.int64)
        win = np.hanning(nfft)
        win_norm = float(np.sum(win * win))
        acc = np.zeros(nfft, dtype=np.float64)
        for si in seg_idx:
            s0 = int(si) * step
            sp = np.fft.fft(z[s0 : s0 + nfft] * win)
            acc += (sp.real * sp.real + sp.imag * sp.imag) / (win_norm * nfft)
        acc /= float(len(seg_idx))
        freqs_mhz = np.fft.fftshift(np.fft.fftfreq(nfft, d=1.0 / fs_hz)) / 1e6
        psd_db = 10.0 * np.log10(np.maximum(np.fft.fftshift(acc), 1e-20))
        ax.plot(freqs_mhz, psd_db, lw=0.8, color="tab:blue")
        ax.axvspan(-1.1, 1.1, color="tab:green", alpha=0.12, label="ADS-B ±1.1 MHz mask")
        for spur in stats.get("psd", {}).get("top_spurs", [])[:4]:
            ax.plot(spur["freq_hz"] / 1e6, spur["power_dbfs"], "rx", ms=5)
    ax.set_title("Welch PSD (Post-DDC Baseband)")
    ax.set_xlabel("Frequency Offset from 1090.0 MHz (MHz)")
    ax.set_ylabel("PSD (dBFS/bin)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # Panel 3: I/Q sample histogram (log scale)
    ax = axes[1, 0]
    sub = arr[:: max(1, n // 200_000)]
    lim = max(64.0, float(np.max(np.abs(sub))) * 1.05)
    ax.hist(sub[:, 0], bins=100, range=(-lim, lim), histtype="step", label="I", lw=1.0)
    ax.hist(sub[:, 1], bins=100, range=(-lim, lim), histtype="step", label="Q", lw=1.0)
    ax.set_yscale("log")
    ax.set_title("I / Q Sample Distribution (Post-DDC Q1.15)")
    ax.set_xlabel("Sample Value (LSB)")
    ax.set_ylabel("Count (log)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)

    # Panel 4: Zoomed 200 us magnitude around strongest decoded frame or burst
    ax = axes[1, 1]
    zoom_center = n // 2
    zoom_title = "200 µs Envelope Zoom (Midpoint)"
    if fpga_frames:
        in_win = [fr for fr in fpga_frames if 0.0 <= (fr.toa_samples - first_sample_cnt) < n]
        if in_win:
            best_fr = max(in_win, key=lambda f: f.cn0_dbhz)
            zoom_center = int(round(best_fr.toa_samples - first_sample_cnt)) + int(round(50e-6 * fs_hz))
            zoom_title = (
                f"200 µs Zoom — DF{best_fr.df} {best_fr.icao_hex} "
                f"(err={best_fr.err_bits}, C/N0={best_fr.cn0_dbhz:.1f} dB-Hz)"
            )
    elif stats.get("top_bursts"):
        b0 = stats["top_bursts"][0]
        zoom_center = int(b0["sample_idx"]) + int(round(40e-6 * fs_hz))
        zoom_title = f"200 µs Zoom — Top Envelope Burst (+{b0['snr_db']:.1f} dB)"

    half_win = int(round(100e-6 * fs_hz))
    z0 = max(0, zoom_center - half_win)
    z1 = min(n, z0 + 2 * half_win)
    mag = np.sqrt(i_ac[z0:z1] ** 2 + q_ac[z0:z1] ** 2)
    t_us = (np.arange(z1 - z0) + z0) * (1e6 / fs_hz)
    ax.plot(t_us, mag, lw=0.75, color="tab:purple")
    ax.set_title(zoom_title)
    ax.set_xlabel("Capture Time (µs)")
    ax.set_ylabel("Magnitude (LSB)")
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return out_png


def _rebase_frame_toa(frame: DecodedFrame, first_sample_cnt: int) -> DecodedFrame:
    """Shift DecodedFrame TOA by -first_sample_cnt so it aligns with sample 0 of captured SigMF."""
    shifted_uq = frame.toa_samples_uq48_16 - (int(first_sample_cnt) << 16)
    return DecodedFrame(
        payload_112=frame.payload_112,
        err_bits=frame.err_bits,
        df=frame.df,
        icao_hit=frame.icao_hit,
        shift_ambig=frame.shift_ambig,
        iq_ovf=frame.iq_ovf,
        trig_ovf=frame.trig_ovf,
        toa_samples_uq48_16=max(0, shifted_uq),
        freq_norm_q1_31=frame.freq_norm_q1_31,
        cn0_dbhz_q8_8=frame.cn0_dbhz_q8_8,
        seq_num=frame.seq_num,
        fs_hz=frame.fs_hz,
    )


def _score_pair(
    hw_frames: list[DecodedFrame],
    ref_frames: list[DecodedLike],
    *,
    fs_hz: float = 8_000_000.0,
    toa_match_window_samples: float = 160.0,
) -> dict[str, Any]:
    ref_cmp = compare_against_reference(
        hw_frames,
        ref_frames,
        fs_hz=fs_hz,
        toa_match_window_samples=toa_match_window_samples,
    )
    used_ref: set[int] = set()
    used_hw: set[int] = set()
    toa_diffs_ns: list[float] = []
    freq_diffs_hz: list[float] = []
    ns_per_sample = 1e9 / fs_hz

    for hi, d in enumerate(hw_frames):
        best_idx: int | None = None
        best_dt = toa_match_window_samples
        for ri, r in enumerate(ref_frames):
            if ri in used_ref:
                continue
            dt = abs(d.toa_samples - r.toa_samples)
            if dt <= best_dt and d.payload_112 == r.payload_112:
                best_dt = dt
                best_idx = ri
        if best_idx is None:
            continue
        used_hw.add(hi)
        used_ref.add(best_idx)
        r = ref_frames[best_idx]
        toa_diffs_ns.append((d.toa_samples - r.toa_samples) * ns_per_sample)
        freq_diffs_hz.append(d.freq_hz - r.freq_hz)

    toa_rms = float(np.sqrt(np.mean(np.square(toa_diffs_ns)))) if toa_diffs_ns else float("nan")
    freq_rms = float(np.sqrt(np.mean(np.square(freq_diffs_hz)))) if freq_diffs_hz else float("nan")

    hw_only = [
        {
            "payload": f"{hw_frames[i].payload_112:028x}",
            "err_bits": hw_frames[i].err_bits,
            "cn0_dbhz": round(hw_frames[i].cn0_dbhz, 2),
            "freq_hz": round(hw_frames[i].freq_hz, 1),
            "toa_s": round(hw_frames[i].toa_seconds, 6),
        }
        for i in range(len(hw_frames))
        if i not in used_hw
    ][:10]
    ref_only = [
        {
            "payload": f"{ref_frames[i].payload_112:028x}",
            "cn0_dbhz": round(ref_frames[i].cn0_dbhz, 2),
            "freq_hz": round(ref_frames[i].freq_hz, 1),
            "toa_s": round(ref_frames[i].toa_samples / fs_hz, 6),
        }
        for i in range(len(ref_frames))
        if i not in used_ref
    ][:10]

    hw_pay = {f"{f.payload_112:028x}" for f in hw_frames}
    ref_pay = {f"{f.payload_112:028x}" for f in ref_frames}
    inter = hw_pay & ref_pay
    matched = ref_cmp.common_frames
    return {
        "fpga_frames": len(hw_frames),
        "ref_frames": len(ref_frames),
        "matched": matched,
        "fpga_only": len(hw_frames) - matched,
        "ref_only": len(ref_frames) - matched,
        "unique_recall": round((len(inter) / len(ref_pay)) if ref_pay else 1.0, 6),
        "unique_precision": round((len(inter) / len(hw_pay)) if hw_pay else 1.0, 6),
        "frame_recall": round((matched / len(ref_frames)) if ref_frames else 1.0, 6),
        "frame_precision": round((matched / len(hw_frames)) if hw_frames else 1.0, 6),
        "toa_rms_ns": _finite_or_none(toa_rms, 3),
        "toa_diff_p95_ns": _finite_or_none(ref_cmp.toa_diff_p95_ns, 3),
        "toa_diff_p99_ns": _finite_or_none(ref_cmp.toa_diff_p99_ns, 3),
        "freq_rms_hz": _finite_or_none(freq_rms, 3),
        "freq_diff_p95_hz": _finite_or_none(ref_cmp.freq_diff_p95_hz, 3),
        "freq_diff_p99_hz": _finite_or_none(ref_cmp.freq_diff_p99_hz, 3),
        "cn0_bias_db": _finite_or_none(ref_cmp.cn0_diff_bias_db, 4),
        "cn0_diff_p95_db": _finite_or_none(ref_cmp.cn0_diff_p95_db, 4),
        "fpga_only_samples": hw_only,
        "ref_only_samples": ref_only,
    }


def run_reference_comparison(
    sigmf_meta: Path,
    fpga_frames: list[DecodedFrame],
    *,
    first_sample_cnt: int = 0,
    fs_hz: float = 8_000_000.0,
    lo_offset_hz: float = 0.0,
    enable_dc_blocker: bool = True,
    enable_dc_notch: bool = False,
    include_float_ref: bool = True,
    include_more1090: bool = True,
) -> dict[str, Any]:
    """Run Python fixed-point golden, float64 reference, and optional Rust more1090 on captured IQ."""
    data_path = Path(sigmf_meta).with_suffix(".sigmf-data")
    iq_ci16 = load_ci16_iq(data_path)
    n = int(iq_ci16.shape[0])
    if n < 1200:
        return {
            "skipped": True,
            "reason": f"Captured IQ too short for ADS-B decoding ({n} samples < 1200)",
        }

    # Filter FPGA frames to those whose TOA falls within [first_sample_cnt, first_sample_cnt + n)
    rebased_fpga: list[DecodedFrame] = []
    for fr in fpga_frames:
        rel = fr.toa_samples - first_sample_cnt
        if -160.0 <= rel <= (n + 160.0):
            rebased_fpga.append(_rebase_frame_toa(fr, first_sample_cnt))

    # 1. Bit-exact fixed-point Python Golden Model
    cfg = ModelConfig(
        csr=RuntimeCsr(
            enable_dc_blocker=enable_dc_blocker,
            enable_dc_notch=enable_dc_notch,
            lo_offset_hz=lo_offset_hz,
        )
    )
    golden = AdsbRxGoldenModel(cfg)
    py_frames = golden.process_iq_q15(
        iq_ci16[:, 0].astype(np.int64), iq_ci16[:, 1].astype(np.int64)
    ).frames

    out: dict[str, Any] = {
        "captured_samples": n,
        "first_sample_cnt": first_sample_cnt,
        "fpga_frames_in_window": len(rebased_fpga),
        "python_golden": _score_pair(rebased_fpga, py_frames, fs_hz=fs_hz),
    }

    # 2. Unquantized float64 reference decoder
    if include_float_ref:
        iq_cf64 = (iq_ci16[:, 0].astype(np.float64) + 1j * iq_ci16[:, 1].astype(np.float64)) / 32767.0
        fl_frames = decode_float_reference(iq_cf64, fs_hz=fs_hz, lo_offset_hz=lo_offset_hz)
        out["float_reference"] = _score_pair(rebased_fpga, fl_frames, fs_hz=fs_hz)

    # 3. Optional external Rust `more1090` CLI if installed
    if include_more1090 and find_more1090_binary() is not None:
        try:
            more_payloads = run_external_more1090_avr(sigmf_meta)
            fpga_set = {f.payload_112 for f in rebased_fpga}
            more_set = set(more_payloads)
            inter = fpga_set & more_set
            out["more1090_cli"] = {
                "more1090_frames": len(more_payloads),
                "more1090_unique": len(more_set),
                "fpga_unique": len(fpga_set),
                "matched_unique": len(inter),
                "recall": round((len(inter) / len(more_set)) if more_set else 1.0, 6),
                "precision": round((len(inter) / len(fpga_set)) if fpga_set else 1.0, 6),
            }
        except Exception as exc:
            out["more1090_cli"] = {"error": str(exc)}

    return out
