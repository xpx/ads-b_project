"""Unit tests for Stage 6a 256-bit AXI4-Stream frame serializer & JSONL export."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from sim.golden_model.stage5_decoder import DecodedCandidate
from sim.golden_model.stage6a_framing import (
    DecodedFrame,
    Stage6aFrameSerializer,
    write_frames_jsonl,
)

pytestmark = pytest.mark.unit


def test_stage6a_256bit_pack_unpack_roundtrip(tmp_path: Path) -> None:
    ser = Stage6aFrameSerializer(fs_hz=8_000_000.0)
    cand = DecodedCandidate(
        payload_112=0x8D4840D6202CC371C32CE0576098,
        df=17,
        icao=0x4840D6,
        err_bits=2,
        icao_hit=True,
        shift_ambig=False,
        toa_samples_uq48_16=(123_456_789 << 16) + 0x4000,
        freq_norm_q1_31=-123_456_789,
        cn0_dbhz_q8_8=int(round(72.25 * 256)),
        corr_peak=500_000,
        tau_offset=128,
    )
    frame = ser.serialize(cand, iq_ovf=False, trig_ovf=True)
    beats = frame.pack_beats()
    assert len(beats) == 8
    recovered = DecodedFrame.unpack_beats(beats, fs_hz=8_000_000.0)

    assert recovered == frame
    assert recovered.avr_line == "*8d4840d6202cc371c32ce0576098;"
    assert recovered.icao_hex == "4840d6"
    assert abs(recovered.toa_samples - 123_456_789.25) < 1e-6
    assert abs(recovered.cn0_dbhz - 72.25) < 1e-4
    assert recovered.trig_ovf is True
    assert recovered.iq_ovf is False
    assert recovered.seq_num == 0

    out_path = tmp_path / "frames.jsonl"
    write_frames_jsonl([frame], out_path)
    loaded = json.loads(out_path.read_text(encoding="utf-8").splitlines()[0])
    assert loaded["payload"] == "8d4840d6202cc371c32ce0576098"
    assert len(loaded["beats_hex"]) == 8
