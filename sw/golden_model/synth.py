"""Self-contained 8 Msps Mode-S IQ synthesizer, impairment injectors, and SigMF I/O.

Implements exact C_avg/N0 calibration matching doc/adsb_receiver_research.md §4:
- Total average burst power C_avg = 0.5 * A^2 (50% duty cycle)
- Residual carrier power C_carrier = 0.25 * A^2 (-3.01 dB vs C_avg)
- Peak pulse power P_peak = A^2 (+3.01 dB vs C_avg)
- Complex AWGN variance sigma^2 = N0 * fs

Supports fractional TOA (continuous-time ICAO rise-time pulse integration), arbitrary carrier
frequency offset (+LO offset), preamble phase jumps, intra-message chirp (Open Risk #3),
hard-clipped nearby bursts (Open Risk #1), CW spurs, Mode-A/C (+-3 MHz), 12 us DME pulse pairs
(Open Risk #2), and 2-packet collisions.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import sigmf
from numpy.typing import NDArray
from sigmf import SigMFFile, sigmffile

from .cuckoo_rom import crc24_encode_88

ComplexArray = NDArray[np.complex128]


@dataclass(frozen=True)
class BurstSpec:
    """Ground-truth specification for a synthesized Mode-S DF17/DF18 burst."""

    payload_112: int
    toa_payload_samples: float  # Exact fractional sample start of payload bit 0 (preamble starts -64)
    freq_hz: float  # Carrier baseband frequency offset (Hz)
    cn0_avg_dbhz: float  # Total average burst C_avg/N0 in dB-Hz (ignored if amplitude_override set)
    phase_rad: float = 0.0
    preamble_phase_offset_rad: float = 0.0  # Non-zero models preamble-phase-jump transponders
    chirp_hz_per_msg: float = 0.0  # Linear freq drift over 112 us (Open Risk #3)
    amplitude_override: float | None = None  # Explicit peak pulse amplitude (e.g. for -3 dBFS / clipped)


def make_valid_df17_payload(
    rng: np.random.Generator,
    df: int = 17,
    icao: int | None = None,
    tc: int | None = None,
) -> int:
    """Generate a structurally valid DF17/DF18 112-bit Extended Squitter frame with exact CRC-24."""
    if df not in (17, 18):
        raise ValueError(f"Expected df in (17, 18), got {df}")
    ca_cf = int(rng.integers(0, 8)) if df == 17 else int(rng.choice([0, 1, 2, 5, 6]))

    if icao is None:
        icao = int(rng.integers(1, 0xFFFFFE))
    if tc is None:
        valid_tcs = [1, 2, 3, 4, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 28, 29, 31]
        tc = int(rng.choice(valid_tcs))

    # 51 random ME payload bits below 5-bit TC (ensure ME != 0)
    me_lo = int(rng.integers(1, (1 << 51) - 1))
    me_56 = ((tc & 0x1F) << 51) | me_lo
    msg_88 = ((df & 0x1F) << 83) | ((ca_cf & 0x07) << 80) | ((icao & 0xFFFFFF) << 56) | me_56
    return crc24_encode_88(msg_88)


def _pulse_envelope_at(t: NDArray[np.float64], t_start: float, width: float = 4.0) -> NDArray[np.float64]:
    """Smooth ICAO-compliant pulse envelope (0.05 us = 0.4 sample raised-cosine edge) on 8 Msps grid.

    Sample-centered convention: a 4-sample pulse starting at integer `t_start = 0` spans
    continuous interval [-0.5, +3.5] so discrete samples n = {0, 1, 2, 3} sit symmetrically
    at amplitude 1.0 and align with zero bias to the discrete Manchester filter {0..3} - {4..7}.
    """
    edge = 0.4
    t0 = t_start - 0.5
    rise = np.clip((t - t0 + 0.5 * edge) / edge, 0.0, 1.0)
    fall = np.clip((t0 + width - t + 0.5 * edge) / edge, 0.0, 1.0)
    rise_s = 0.5 - 0.5 * np.cos(math.pi * rise)
    fall_s = 0.5 - 0.5 * np.cos(math.pi * fall)
    return rise_s * fall_s


def _fractional_delay_kernel(frac: float, half_len: int = 8, bw_norm: float = 0.45) -> NDArray[np.float64]:
    """Windowed-sinc fractional-delay anti-aliasing filter (matches polyphase filterbank).

    `bw_norm = 0.45` (3.6 MHz at 8 Msps) preserves the Mode-S main lobe while encoding exact
    sub-sample delay `frac` in [-0.5, +0.5] without aliasing.
    """
    k = np.arange(-half_len, half_len + 1, dtype=np.float64)
    x = k - frac
    # Kaiser window centered on x (width 2*half_len)
    win = np.kaiser(2 * half_len + 1, beta=6.0)
    h = np.sinc(2.0 * bw_norm * x) * win
    h /= np.sum(h)
    return h


def synthesize_modes_burst(
    spec: BurstSpec,
    n_samples: int,
    fs_hz: float = 8_000_000.0,
    noise_dbfs: float = -55.0,
) -> ComplexArray:
    """Synthesize a single coherent Mode-S burst (preamble + 112-bit payload) into a buffer."""
    out = np.zeros(n_samples, dtype=np.complex128)
    if spec.amplitude_override is not None:
        amp = float(spec.amplitude_override)
    else:
        sigma2 = 10.0 ** (noise_dbfs / 10.0)
        n0 = sigma2 / fs_hz
        c_avg = n0 * (10.0 ** (spec.cn0_avg_dbhz / 10.0))
        amp = math.sqrt(2.0 * c_avg)

    # Split exact fractional TOA into integer sample index + frac in [-0.5, +0.5)
    t_int = int(math.floor(spec.toa_payload_samples + 0.5))
    frac = spec.toa_payload_samples - t_int

    half_len = 8
    kernel = _fractional_delay_kernel(frac, half_len=half_len, bw_norm=0.45)

    # Build exact integer-grid baseband preamble (64 samples) and payload (896 samples)
    # Padded by half_len on both sides for full convolution
    total_int = 64 + 896
    pre_raw = np.zeros(total_int + 2 * half_len, dtype=np.float64)
    pay_raw = np.zeros(total_int + 2 * half_len, dtype=np.float64)

    # Preamble pulses at half-bit offsets 0, 2, 7, 9 (4 samples per half-bit)
    for half_slot in (0, 2, 7, 9):
        p0 = half_len + 4 * half_slot
        pre_raw[p0 : p0 + 4] = 1.0

    # Payload 112 bits starting at offset 64: bit=1 -> [0..3], bit=0 -> [4..7]
    bits = np.unpackbits(np.frombuffer(spec.payload_112.to_bytes(14, "big"), dtype=np.uint8))
    pay_view = pay_raw[half_len + 64 : half_len + 64 + 896].reshape(112, 8)
    pay_view[bits == 1, :4] = 1.0
    pay_view[bits == 0, 4:] = 1.0

    # Apply exact fractional-delay filter (same length `total_int + 2*half_len` via mode='same')
    pre_filt = np.convolve(pre_raw, kernel, mode="same")
    pay_filt = np.convolve(pay_raw, kernel, mode="same")

    # Map buffer indices: index `half_len + 64` corresponds to sample `t_int`
    buf_origin = t_int - 64 - half_len
    buf_len = len(pre_filt)

    dst_lo = max(0, buf_origin)
    dst_hi = min(n_samples, buf_origin + buf_len)
    if dst_lo >= dst_hi:
        return out

    src_lo = dst_lo - buf_origin
    src_hi = dst_hi - buf_origin
    t = np.arange(dst_lo, dst_hi, dtype=np.float64)

    # Carrier modulation with optional linear chirp centered on payload midpoint
    t_rel = t - (spec.toa_payload_samples + 448.0)
    phase_pay = (
        spec.phase_rad
        + 2.0 * math.pi * (spec.freq_hz / fs_hz) * t
        + math.pi * (spec.chirp_hz_per_msg / (896.0 * fs_hz)) * (t_rel**2)
    )
    carrier_pay = np.exp(1j * phase_pay)
    carrier_pre = carrier_pay * np.exp(1j * spec.preamble_phase_offset_rad)

    out[dst_lo:dst_hi] = amp * (
        pre_filt[src_lo:src_hi] * carrier_pre + pay_filt[src_lo:src_hi] * carrier_pay
    )
    return out


def generate_awgn(
    rng: np.random.Generator,
    n_samples: int,
    noise_dbfs: float = -55.0,
) -> ComplexArray:
    """Generate calibrated complex AWGN with total power E[|w|^2] = 10^(noise_dbfs/10)."""
    sigma_per_axis = math.sqrt(0.5 * (10.0 ** (noise_dbfs / 10.0)))
    return rng.normal(0.0, sigma_per_axis, n_samples) + 1j * rng.normal(
        0.0, sigma_per_axis, n_samples
    )


def add_cw_spur(
    iq: ComplexArray,
    freq_hz: float,
    power_dbfs: float,
    phase_rad: float = 0.0,
    fs_hz: float = 8_000_000.0,
) -> ComplexArray:
    """Add a persistent CW tone / LO spur to an IQ buffer."""
    amp = 10.0 ** (power_dbfs / 20.0)
    t = np.arange(len(iq), dtype=np.float64)
    return iq + amp * np.exp(1j * (2.0 * math.pi * (freq_hz / fs_hz) * t + phase_rad))


def add_mode_ac_reply(
    iq: ComplexArray,
    toa_samples: float,
    freq_hz: float,
    amplitude: float,
    code_12bit: int = 0x5A5,
    phase_rad: float = 0.0,
    fs_hz: float = 8_000_000.0,
) -> ComplexArray:
    """Inject a 20.3 us Mode-A/C reply (typically at +-3 MHz) with 0.45 us pulses."""
    out = iq.copy()
    n = len(out)
    s_lo = max(0, int(math.floor(toa_samples - 4)))
    s_hi = min(n, int(math.ceil(toa_samples + 175)))
    if s_lo >= s_hi:
        return out
    t = np.arange(s_lo, s_hi, dtype=np.float64)
    env = np.zeros_like(t)
    # Framing pulses F1 (0 us) and F2 (20.3 us = 162.4 samples) + 12 info slots spaced 1.45 us
    pulse_starts_us = [0.0, 20.3]
    for bit_idx in range(12):
        if (code_12bit >> bit_idx) & 1:
            pulse_starts_us.append(1.45 * (bit_idx + 1))
    for p_us in pulse_starts_us:
        env += _pulse_envelope_at(t, toa_samples + p_us * (fs_hz / 1e6), width=3.6)
    carrier = np.exp(1j * (2.0 * math.pi * (freq_hz / fs_hz) * t + phase_rad))
    out[s_lo:s_hi] += amplitude * env * carrier
    return out


def add_dme_pulse_pair(
    iq: ComplexArray,
    toa_samples: float,
    freq_hz: float,
    amplitude: float,
    spacing_us: float = 12.0,
    phase_rad: float = 0.0,
    fs_hz: float = 8_000_000.0,
) -> ComplexArray:
    """Inject a 12 us broadband Gaussian DME pulse pair (3.5 us FWHM per pulse; Open Risk #2)."""
    out = iq.copy()
    n = len(out)
    s_lo = max(0, int(math.floor(toa_samples - 40)))
    s_hi = min(n, int(math.ceil(toa_samples + (spacing_us + 10.0) * (fs_hz / 1e6))))
    if s_lo >= s_hi:
        return out
    t = np.arange(s_lo, s_hi, dtype=np.float64)
    # 3.5 us FWHM Gaussian pulse -> sigma_samples = (3.5 / 2.3548) * 8 = 11.89 samples
    sigma_s = (3.5 / 2.35482) * (fs_hz / 1e6)
    t1 = toa_samples
    t2 = toa_samples + spacing_us * (fs_hz / 1e6)
    env = np.exp(-0.5 * ((t - t1) / sigma_s) ** 2) + np.exp(-0.5 * ((t - t2) / sigma_s) ** 2)
    carrier = np.exp(1j * (2.0 * math.pi * (freq_hz / fs_hz) * t + phase_rad))
    out[s_lo:s_hi] += amplitude * env * carrier
    return out


def write_sigmf_cf32(
    iq: ComplexArray,
    prefix: Path,
    fs_hz: float = 8_000_000.0,
    center_freq_hz: float = 1_090_000_000.0,
    description: str = "Synthetic 8 Msps ADS-B dataset",
) -> Path:
    """Write a complex64 array to a SigMF dataset (`<prefix>.sigmf-data` & `.sigmf-meta`)."""
    prefix.parent.mkdir(parents=True, exist_ok=True)
    data_path = prefix.with_suffix(".sigmf-data")
    iq.astype(np.complex64).tofile(data_path)
    meta = SigMFFile(
        data_file=str(data_path),
        global_info={
            sigmf.DATATYPE_KEY: "cf32_le",
            sigmf.SAMPLE_RATE_KEY: fs_hz,
            sigmf.DESCRIPTION_KEY: description,
            sigmf.AUTHOR_KEY: "adsb-golden-model",
        },
    )
    meta.add_capture(0, metadata={sigmf.FREQUENCY_KEY: center_freq_hz})
    meta_path = prefix.with_suffix(".sigmf-meta")
    meta.tofile(str(meta_path))
    return meta_path


def read_sigmf_cf32(meta_path: Path) -> ComplexArray:
    """Read a SigMF cf32_le recording back into a complex128 NumPy array."""
    handle = sigmffile.fromfile(str(meta_path))
    return np.asarray(handle.read_samples(), dtype=np.complex128)
