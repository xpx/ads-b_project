"""Unit tests for SigMF cf32_le & ci16_le round-trip ingestion and chunked multi-core decoding."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import sigmf
from sigmf import SigMFFile

from sim.golden_model.config import ModelConfig, RuntimeCsr
from sim.golden_model.fixed_point import quantize_adc
from sim.golden_model.reference import evaluate_against_truth
from sim.golden_model.run_sigmf import inspect_sigmf, inspect_signal_levels, run_sigmf_file
from sim.golden_model.synth import (
    BurstSpec,
    generate_awgn,
    make_valid_df17_payload,
    read_sigmf_cf32,
    synthesize_modes_burst,
    write_sigmf_cf32,
)

pytestmark = pytest.mark.unit


def _write_sigmf_ci16(iq_cf64: np.ndarray, prefix: Path, fs_hz: float = 8_000_000.0) -> Path:
    qi, qq = quantize_adc(iq_cf64, adc_bits=12, align_msb=True)
    interleaved = np.empty(len(qi) * 2, dtype="<i2")
    interleaved[0::2] = qi.astype("<i2")
    interleaved[1::2] = qq.astype("<i2")
    data_path = prefix.with_suffix(".sigmf-data")
    interleaved.tofile(data_path)
    meta = SigMFFile(
        data_file=str(data_path),
        global_info={
            sigmf.DATATYPE_KEY: "ci16_le",
            sigmf.SAMPLE_RATE_KEY: fs_hz,
            sigmf.DESCRIPTION_KEY: "Synthetic ci16_le ADS-B test",
        },
    )
    meta.add_capture(0, metadata={sigmf.FREQUENCY_KEY: 1_090_000_000.0})
    meta_path = prefix.with_suffix(".sigmf-meta")
    meta.tofile(str(meta_path))
    return meta_path


@pytest.mark.parametrize("fmt", ["cf32_le", "ci16_le"])
def test_sigmf_roundtrip_and_chunked_boundary_decode(tmp_path: Path, fmt: str) -> None:
    """Verify SigMF write/read & chunked decoding (including a burst straddling a chunk boundary)."""
    rng = np.random.default_rng(4242)
    n_samples = 65_536  # ~8.2 ms -> split into 2 chunks at 32,768 samples!
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    # Place bursts before, straddling (toa=32,600 crosses 32,768!), and after the chunk boundary
    truth = [
        BurstSpec(make_valid_df17_payload(rng), 6_000.25, -240_000.0, 76.0, phase_rad=0.5),
        BurstSpec(make_valid_df17_payload(rng), 32_600.40, 185_000.0, 76.0, phase_rad=-1.2),
        BurstSpec(make_valid_df17_payload(rng), 48_000.10, -85_000.0, 76.0, phase_rad=2.1),
    ]
    for sp in truth:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    prefix = tmp_path / f"test_{fmt}"
    if fmt == "cf32_le":
        meta_path = write_sigmf_cf32(iq, prefix)
        reloaded = read_sigmf_cf32(meta_path)
        assert len(reloaded) == n_samples
    else:
        meta_path = _write_sigmf_ci16(iq, prefix)

    info = inspect_sigmf(meta_path)
    assert info.datatype == fmt
    assert info.total_samples == n_samples

    levels = inspect_signal_levels(info)
    assert -58.0 < levels["quiet_noise_dbfs"] < -52.0

    # Run with small chunk_seconds (~4.1 ms = 32,768 samples) across 2 workers to test boundary overlap
    cfg = ModelConfig(csr=RuntimeCsr(enable_dc_notch=False))
    frames, stats = run_sigmf_file(
        meta_path,
        cfg=cfg,
        chunk_seconds=32_768 / 8_000_000.0,
        overlap_samples=4_096,
        workers=2,
    )
    metrics = evaluate_against_truth(frames, truth)
    assert metrics.matched == len(truth)
    assert metrics.false_positives == 0
    assert metrics.shift_duplicates == 0
    assert stats["total_decoded"] == len(truth)
    assert math.isfinite(metrics.toa_rmse_ns) and metrics.toa_rmse_ns < 12.0
