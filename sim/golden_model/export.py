"""Deterministic .hex ROM table and golden test-vector exporter for Step 2 SpinalHDL RTL.

Exports:
- cuckoo_t0.hex, cuckoo_t1.hex (2 x 2048 x 54-bit static Cuckoo ROM banks)
- pretwiddle_qwave.hex (512 x 18-bit quarter-wave W_1792 pre-twiddle ROM)
- nco_qwave.hex (1025 x 18-bit quarter-wave Stage 4 NCO ROM)
- parabolic_bias_lut.hex (33 x 16-bit Q1.15 parabolic bias-correction LUT)
- rom_manifest.json (SHA256 digests and geometry metadata for CI verification)
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from .cuckoo_rom import get_cuckoo_rom
from .stage1_fft import PRETWIDDLE_QWAVE_ROM
from .stage2_detector import PARABOLIC_BIAS_LUT_Q15
from .stage4_demod import NCO_QWAVE_ROM


def _write_signed_hex(values: list[int], bits: int, path: Path) -> None:
    mask = (1 << bits) - 1
    hex_digits = (bits + 3) // 4
    lines = [f"{(int(v) & mask):0{hex_digits}x}" for v in values]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_all_roms(out_dir: Path) -> dict[str, str]:
    """Export all deterministic hardware ROM .hex files and return {filename: sha256}."""
    out_dir.mkdir(parents=True, exist_ok=True)
    rom = get_cuckoo_rom()
    p0, p1 = rom.export_hex(out_dir)

    p_pre = out_dir / "pretwiddle_qwave.hex"
    _write_signed_hex(PRETWIDDLE_QWAVE_ROM.tolist(), 18, p_pre)

    p_nco = out_dir / "nco_qwave.hex"
    _write_signed_hex(NCO_QWAVE_ROM.tolist(), 18, p_nco)

    p_par = out_dir / "parabolic_bias_lut.hex"
    _write_signed_hex(PARABOLIC_BIAS_LUT_Q15.tolist(), 16, p_par)

    files = [p0, p1, p_pre, p_nco, p_par]
    digests = {p.name: _sha256_file(p) for p in files}
    manifest = {
        "cuckoo_entries": rom.num_entries,
        "cuckoo_buckets_per_table": rom.NUM_BUCKETS,
        "cuckoo_slots_per_bucket": rom.SLOTS_PER_BUCKET,
        "files_sha256": digests,
    }
    (out_dir / "rom_manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    return digests


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export deterministic ADS-B FPGA ROM .hex files")
    parser.add_argument(
        "--out-dir",
        type=Path,
        required=True,
        help="Destination directory for .hex ROM files and rom_manifest.json",
    )
    args = parser.parse_args(argv)
    digests = export_all_roms(args.out_dir)
    for name, sha in digests.items():
        print(f"{sha}  {args.out_dir / name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
