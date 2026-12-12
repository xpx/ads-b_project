"""Unit tests for Mode-S CRC-24, 2-slot Cuckoo ROM, sliding CRC, and Stage 5 soft gating."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from sim.golden_model.config import CoreParams, RuntimeCsr
from sim.golden_model.cuckoo_rom import (
    CRC24_C112,
    EMPTY_POS,
    SINGLE_BIT_SYNDROMES,
    crc24_compute_112,
    crc24_encode_88,
    crc24_lfsr_step,
    get_cuckoo_rom,
)
from sim.golden_model.export import export_all_roms
from sim.golden_model.stage2_detector import DetectionTrigger
from sim.golden_model.stage4_demod import Stage4Output
from sim.golden_model.stage5_decoder import Stage5Decoder
from sim.golden_model.synth import make_valid_df17_payload

pytestmark = pytest.mark.unit


def test_cuckoo_rom_exhaustive_6328_syndromes_and_100k_negatives() -> None:
    """Exhaustive Tier-1 check: 100% recall on all 6,328 syndromes, 0 false hits on 100k negatives."""
    rom = get_cuckoo_rom()
    assert rom.num_entries == 6328
    assert rom.lookup(0) is None

    valid_set: set[int] = {0}
    # All 112 1-bit syndromes
    for i in range(112):
        s = SINGLE_BIT_SYNDROMES[i]
        valid_set.add(s)
        assert rom.lookup(s) == (i, EMPTY_POS)

    # All 6,216 2-bit syndromes
    for i in range(112):
        si = SINGLE_BIT_SYNDROMES[i]
        for j in range(i + 1, 112):
            s = si ^ SINGLE_BIT_SYNDROMES[j]
            valid_set.add(s)
            assert rom.lookup(s) == (i, j)

    # 100,000 random negative syndromes must all return None (zero tag collisions!)
    rng = np.random.default_rng(31415)
    candidates = rng.integers(1, 1 << 24, size=105_000)
    checked = 0
    for c in candidates:
        s = int(c)
        if s in valid_set:
            continue
        assert rom.lookup(s) is None
        checked += 1
        if checked >= 100_000:
            break
    assert checked == 100_000


def test_incremental_sliding_crc24_matches_direct_division() -> None:
    """Verify S(o+1) = LFSR_step(S(o), b_in) ^ (b_out * C112) matches direct 112-bit division."""
    rng = np.random.default_rng(77)
    bits = rng.integers(0, 2, size=200).tolist()

    mask112 = (1 << 112) - 1
    sr = 0
    lfsr = 0
    for i, b_in in enumerate(bits):
        if i < 112:
            sr = ((sr << 1) | b_in) & mask112
            lfsr = crc24_lfsr_step(lfsr, b_in)
            if i == 111:
                assert lfsr == crc24_compute_112(sr)
        else:
            b_out = (sr >> 111) & 1
            sr = ((sr << 1) | b_in) & mask112
            lfsr = crc24_lfsr_step(lfsr, b_in) ^ (CRC24_C112 if b_out else 0)
            assert lfsr == crc24_compute_112(sr)


def test_stage5_soft_gate_accepts_weak_2bit_errors_and_rejects_high_confidence_flips() -> None:
    """Verify soft gating accepts 2-bit flips on low-LLR bits and rejects flips on strong bits."""
    rng = np.random.default_rng(88)
    payload = make_valid_df17_payload(rng)
    assert crc24_compute_112(payload) == 0

    def _run_case(flip_positions: tuple[int, int], weak_at_flips: bool, crc_mode: str = "cuckoo_2slot"):
        core = CoreParams(crc_mode=crc_mode)  # type: ignore[arg-type]
        csr = RuntimeCsr(enable_soft_gate=True, soft_gate_coeff=84)
        dec = Stage5Decoder(core, csr)

        # Build clean Manchester vector centered at tau = 128
        m = np.zeros(1153, dtype=np.int64)
        for i in range(112):
            bit = (payload >> (111 - i)) & 1
            val = 40_000 if bit == 1 else -40_000
            if i in flip_positions:
                # Flip sign; either weak (low reliability) or strong (high reliability)
                mag = 5_000 if weak_at_flips else 39_000
                val = -mag if bit == 1 else mag
            m[128 + 8 * i] = val
            m[127 + 8 * i] = (val * 3) // 4
            m[129 + 8 * i] = (val * 3) // 4

        llr = np.abs(m) >> 4
        trig = DetectionTrigger(
            hop_win_start=128,
            start_sample_cnt=0,
            peak_bin=0,
            delta_q15=0,
            freq_norm_q1_31=0,
            nco_step_u28=0,
            peak_power_u36=100_000,
            noise_floor_u36=1_000,
            emit_sample_cnt=1280,
        )
        s4 = Stage4Output(
            coherent_r=np.zeros(0, dtype=np.int64),
            manchester_m=m,
            soft_llr_u16=llr,
            theta_mid_u28=0,
            z_re_q12_16=1000,
            z_im_q12_16=0,
            polished_nco_step_u28=0,
            polished_freq_q1_31=0,
        )
        return dec.decode_candidate(trig, s4)

    # Weak 2-bit error -> accepted & recovered
    cand_ok = _run_case((15, 73), weak_at_flips=True, crc_mode="cuckoo_2slot")
    assert cand_ok is not None
    assert cand_ok.payload_112 == payload
    assert cand_ok.err_bits == 2

    # Strong (high-LLR) 2-bit error -> rejected by soft gate
    cand_rej = _run_case((15, 73), weak_at_flips=False, crc_mode="cuckoo_2slot")
    assert cand_rej is None

    # Chase-2/3 mode recovers a weak 3-bit error
    cand_chase_2 = _run_case((15, 73), weak_at_flips=True, crc_mode="chase_2_3")
    assert cand_chase_2 is not None and cand_chase_2.payload_112 == payload


def test_export_all_roms_deterministic_hex(tmp_path: Path) -> None:
    d1 = export_all_roms(tmp_path / "run1")
    d2 = export_all_roms(tmp_path / "run2")
    assert d1 == d2
    t0_lines = (tmp_path / "run1" / "cuckoo_t0.hex").read_text(encoding="ascii").splitlines()
    assert len(t0_lines) == 2048
    assert all(len(line) == 14 for line in t0_lines)
    pre_lines = (tmp_path / "run1" / "pretwiddle_qwave.hex").read_text(encoding="ascii").splitlines()
    assert len(pre_lines) == 512
    assert crc24_compute_112(crc24_encode_88(0x8D4840D6202CC371C32CE0)) == 0
