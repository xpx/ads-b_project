#!/usr/bin/env python3
"""FuseSoC CAPI2 build generator invoking SpinalHDL (./millw) for AdsbRxCore."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

VERILOG_FILES = (
    "rom_sdp_hex.v",
    "rom_tdp_hex.v",
    "cuckoo_rom_bank.v",
    "AdsbRxCore.v",
)

HEX_ROM_FILES = (
    "cuckoo_t0.hex",
    "cuckoo_t1.hex",
    "pretwiddle_qwave.hex",
    "nco_qwave.hex",
    "parabolic_bias_lut.hex",
)


def find_repo_root(start_dir: Path | None = None) -> Path:
    """Locate the repository root containing fpga/core/millw."""
    candidates: list[Path] = []
    if start_dir is not None:
        candidates.append(start_dir.resolve())
    candidates.append(Path(__file__).resolve().parent)
    candidates.append(Path.cwd().resolve())

    for base in candidates:
        for parent in (base, *base.parents):
            if (parent / "fpga" / "core" / "millw").is_file():
                return parent
    raise FileNotFoundError("Could not locate repository root containing fpga/core/millw")


def resolve_build_id(raw_value: Any, repo_root: Path) -> str:
    """Resolve build_id parameter ('git' or 32-bit hex string) to 8 lowercase hex chars."""
    if raw_value is None:
        return "41445342"
    if isinstance(raw_value, int):
        if not (0 <= raw_value <= 0xFFFFFFFF):
            raise ValueError(f"build_id out of 32-bit range: {raw_value}")
        return f"{raw_value:08x}"

    val = str(raw_value).strip()
    if val.lower() == "git":
        try:
            proc = subprocess.run(
                ["git", "rev-parse", "--short=8", "HEAD"],
                cwd=repo_root,
                check=True,
                capture_output=True,
                text=True,
            )
            sha = proc.stdout.strip()
            int(sha, 16)
            return sha.lower().zfill(8)[-8:]
        except (subprocess.SubprocessError, ValueError, OSError):
            return "41445342"

    cleaned = val.lower().removeprefix("0x")
    parsed = int(cleaned, 16)
    if not (0 <= parsed <= 0xFFFFFFFF):
        raise ValueError(f"build_id out of 32-bit range: {raw_value}")
    return f"{parsed:08x}"


def _as_bool(value: Any, default: bool = True) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    s = str(value).strip().lower()
    if s in {"1", "true", "yes", "on"}:
        return True
    if s in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"Invalid boolean parameter value: {value!r}")


def build_mill_command(
    out_dir: Path,
    params: dict[str, Any],
    repo_root: Path,
) -> list[str]:
    """Construct the ./millw invocation for AdsbRxCoreGen."""
    ring_depth = int(params.get("ring_depth", 16384))
    trig_fifo_depth = int(params.get("trig_fifo_depth", 64))
    icao_cache_sets = int(params.get("icao_cache_sets", 512))
    frame_fifo_depth = int(params.get("frame_fifo_depth", 32))
    with_csr = _as_bool(params.get("with_csr", True), default=True)
    rom_dir = str(params.get("rom_dir", ".")).strip() or "."
    build_id = resolve_build_id(params.get("build_id", "41445342"), repo_root)

    cmd = [
        str(repo_root / "fpga" / "core" / "millw"),
        "--no-server",
        "adsb.runMain",
        "adsb.core.AdsbRxCoreGen",
        "--out-dir",
        str(out_dir.resolve()),
        "--ring-depth",
        str(ring_depth),
        "--trig-fifo-depth",
        str(trig_fifo_depth),
        "--icao-cache-sets",
        str(icao_cache_sets),
        "--frame-fifo-depth",
        str(frame_fifo_depth),
        "--build-id",
        build_id,
        "--rom-dir",
        rom_dir,
    ]
    if not with_csr:
        cmd.append("--no-csr")
    return cmd


def generate_core_manifest(vlnv: str) -> dict[str, Any]:
    """Build the CAPI2 core manifest dict for generated RTL + deterministic .hex ROMs."""
    return {
        "name": vlnv,
        "description": "Generated AdsbRxCore Verilog-2005 RTL and deterministic .hex ROM tables",
        "filesets": {
            "rtl": {
                "files": list(VERILOG_FILES),
                "file_type": "verilogSource",
            },
            "roms": {
                "files": [{f: {"copyto": f}} for f in HEX_ROM_FILES]
                + [{"manifest.json": {"copyto": "manifest.json"}}],
                "file_type": "user",
            },
        },
        "targets": {
            "default": {
                "filesets": ["rtl", "roms"],
            },
        },
    }


def run_generator(config_path: Path, work_dir: Path | None = None) -> Path:
    """Execute the FuseSoC generator from a CAPI2 generator config YAML file."""
    with config_path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}

    vlnv = str(data["vlnv"])
    files_root = Path(data["files_root"]) if data.get("files_root") else None
    params = dict(data.get("parameters") or {})
    out_dir = (work_dir or Path.cwd()).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    repo_root = find_repo_root(files_root)
    spinal_dir = repo_root / "fpga" / "core"
    cmd = build_mill_command(out_dir=out_dir, params=params, repo_root=repo_root)

    env = os.environ.copy()
    subprocess.run(cmd, cwd=spinal_dir, env=env, check=True)

    for expected in (*VERILOG_FILES, *HEX_ROM_FILES, "manifest.json"):
        expected_path = out_dir / expected
        if not expected_path.is_file():
            raise FileNotFoundError(f"Expected SpinalHDL artifact not produced: {expected_path}")

    core_name = vlnv.split(":")[2]
    core_file = out_dir / f"{core_name}.core"
    core_data = generate_core_manifest(vlnv)
    with core_file.open("w", encoding="utf-8") as fh:
        fh.write("CAPI=2:\n")
        yaml.safe_dump(core_data, fh, sort_keys=False)

    return core_file


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print(f"Usage: {sys.argv[0]} <fusesoc-generator-config.yml>", file=sys.stderr)
        return 2
    run_generator(Path(args[0]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
