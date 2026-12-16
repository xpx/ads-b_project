"""Stage 6a: Portable 256-bit (8-beat x 32-bit) AXI4-Stream Frame Serializer.

Matches the exact bit-level wire format specified in doc/tool_flow.md §5.1:
- Beats 0-3: payload[111:0] (DF17/18 MSB-first) + flags[15:0]:
    Beat 0 = payload[111:80]
    Beat 1 = payload[79:48]
    Beat 2 = payload[47:16]
    Beat 3 = (payload[15:0] << 16) | flags[15:0]
  where flags[15:0]:
    [1:0]  err_bits (0..3)
    [6:2]  df (5b)
    [7]    icao_hit
    [8]    shift_ambig
    [9]    iq_ovf
    [10]   trig_ovf
    [15:11] rsvd (0)
- Beats 4-5: toa_samples_uq48_16[63:0] (Beat 4 = upper 32b [63:32], Beat 5 = lower 32b [31:0])
- Beat 6:    freq_norm_q1_31[31:0] (signed two's complement Q1.31 cycles/sample)
- Beat 7:    (cn0_dbhz_q8_8[15:0] << 16) | seq_num[15:0]  (tlast = 1)
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .stage5_decoder import DecodedCandidate

_MASK32 = 0xFFFFFFFF
_MASK16 = 0xFFFF


@dataclass(frozen=True)
class DecodedFrame:
    """Complete Stage 6a output frame with exact fixed-point fields and physical helpers."""

    payload_112: int
    err_bits: int
    df: int
    icao_hit: bool
    shift_ambig: bool
    iq_ovf: bool
    trig_ovf: bool
    toa_samples_uq48_16: int
    freq_norm_q1_31: int
    cn0_dbhz_q8_8: int
    seq_num: int
    fs_hz: float = 8_000_000.0

    @property
    def payload_hex(self) -> str:
        return f"{self.payload_112:028x}"

    @property
    def avr_line(self) -> str:
        return f"*{self.payload_hex};"

    @property
    def icao_hex(self) -> str:
        return f"{(self.payload_112 >> 80) & 0xFFFFFF:06x}"

    @property
    def toa_samples(self) -> float:
        return self.toa_samples_uq48_16 / 65536.0

    @property
    def toa_seconds(self) -> float:
        return self.toa_samples / self.fs_hz

    @property
    def freq_hz(self) -> float:
        return (self.freq_norm_q1_31 / float(1 << 31)) * self.fs_hz

    @property
    def cn0_dbhz(self) -> float:
        return self.cn0_dbhz_q8_8 / 256.0

    @property
    def flags_u16(self) -> int:
        return (
            (self.err_bits & 0x3)
            | ((self.df & 0x1F) << 2)
            | ((1 if self.icao_hit else 0) << 7)
            | ((1 if self.shift_ambig else 0) << 8)
            | ((1 if self.iq_ovf else 0) << 9)
            | ((1 if self.trig_ovf else 0) << 10)
        )

    def pack_beats(self) -> tuple[int, int, int, int, int, int, int, int]:
        """Serialize frame into exact 8-beat x 32-bit AXI4-Stream words."""
        b0 = (self.payload_112 >> 80) & _MASK32
        b1 = (self.payload_112 >> 48) & _MASK32
        b2 = (self.payload_112 >> 16) & _MASK32
        b3 = ((self.payload_112 & _MASK16) << 16) | (self.flags_u16 & _MASK16)
        b4 = (self.toa_samples_uq48_16 >> 32) & _MASK32
        b5 = self.toa_samples_uq48_16 & _MASK32
        b6 = self.freq_norm_q1_31 & _MASK32
        b7 = ((self.cn0_dbhz_q8_8 & _MASK16) << 16) | (self.seq_num & _MASK16)
        return (b0, b1, b2, b3, b4, b5, b6, b7)

    @classmethod
    def unpack_beats(
        cls,
        beats: tuple[int, ...] | list[int],
        fs_hz: float = 8_000_000.0,
    ) -> DecodedFrame:
        """Deserialize 8-beat x 32-bit AXI4-Stream packet back into a DecodedFrame."""
        if len(beats) != 8:
            raise ValueError(f"Expected 8 beats, got {len(beats)}")
        b0, b1, b2, b3, b4, b5, b6, b7 = [int(w) & _MASK32 for w in beats]
        payload = (b0 << 80) | (b1 << 48) | (b2 << 16) | ((b3 >> 16) & _MASK16)
        flags = b3 & _MASK16
        toa = (b4 << 32) | b5
        freq = b6 - (1 << 32) if (b6 & (1 << 31)) else b6
        cn0_raw = (b7 >> 16) & _MASK16
        cn0 = cn0_raw - (1 << 16) if (cn0_raw & (1 << 15)) else cn0_raw
        seq = b7 & _MASK16
        return cls(
            payload_112=payload,
            err_bits=flags & 0x3,
            df=(flags >> 2) & 0x1F,
            icao_hit=bool((flags >> 7) & 1),
            shift_ambig=bool((flags >> 8) & 1),
            iq_ovf=bool((flags >> 9) & 1),
            trig_ovf=bool((flags >> 10) & 1),
            toa_samples_uq48_16=toa,
            freq_norm_q1_31=freq,
            cn0_dbhz_q8_8=cn0,
            seq_num=seq,
            fs_hz=fs_hz,
        )

    def to_json_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq_num,
            "payload": self.payload_hex,
            "avr": self.avr_line,
            "df": self.df,
            "icao": self.icao_hex,
            "err_bits": self.err_bits,
            "icao_hit": self.icao_hit,
            "shift_ambig": self.shift_ambig,
            "toa_samples": self.toa_samples,
            "toa_uq48_16": self.toa_samples_uq48_16,
            "freq_hz": self.freq_hz,
            "freq_q1_31": self.freq_norm_q1_31,
            "cn0_dbhz": self.cn0_dbhz,
            "cn0_q8_8": self.cn0_dbhz_q8_8,
            "beats_hex": [f"{w:08x}" for w in self.pack_beats()],
        }


class Stage6aFrameSerializer:
    """Portable Stage 6a frame serializer with sequence counter and sticky overflow flags."""

    def __init__(self, fs_hz: float = 8_000_000.0) -> None:
        self.fs_hz = fs_hz
        self.seq_num: int = 0

    def reset(self) -> None:
        self.seq_num = 0

    def serialize(
        self,
        cand: DecodedCandidate,
        iq_ovf: bool = False,
        trig_ovf: bool = False,
    ) -> DecodedFrame:
        frame = DecodedFrame(
            payload_112=cand.payload_112,
            err_bits=cand.err_bits,
            df=cand.df,
            icao_hit=cand.icao_hit,
            shift_ambig=cand.shift_ambig,
            iq_ovf=iq_ovf,
            trig_ovf=trig_ovf,
            toa_samples_uq48_16=cand.toa_samples_uq48_16,
            freq_norm_q1_31=cand.freq_norm_q1_31,
            cn0_dbhz_q8_8=cand.cn0_dbhz_q8_8,
            seq_num=self.seq_num,
            fs_hz=self.fs_hz,
        )
        self.seq_num = (self.seq_num + 1) & _MASK16
        return frame


def write_frames_jsonl(frames: list[DecodedFrame], path: Path) -> None:
    """Write decoded frames to JSONL matching Tier 3 Verilator harness format."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        for fr in frames:
            f.write(json.dumps(fr.to_json_dict()) + "\n")
