#!/usr/bin/env python3
"""End-to-end FuseSoC lint + Lattice ECP5 128 MHz portability canary orchestrator."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import subprocess
import sys
import tarfile
from pathlib import Path

from targets.fusesoc.check_ecp5_canary import (
    CanaryThresholds,
    evaluate_canary,
    format_markdown_summary,
)
from targets.fusesoc.generators.spinal_gen import HEX_ROM_FILES, VERILOG_FILES

REPO_ROOT = Path(__file__).resolve().parents[2]


def _run(cmd: list[str], cwd: Path = REPO_ROOT) -> None:
    print(f"+ {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, cwd=cwd, check=True)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _find_generated_rtl_dir(synth_work_dir: Path) -> Path:
    candidates = list(synth_work_dir.glob("generator_cache/*/AdsbRxCore.v"))
    if not candidates:
        raise FileNotFoundError(f"Could not find generated AdsbRxCore.v under {synth_work_dir}")
    newest = max(candidates, key=lambda p: p.stat().st_mtime)
    return newest.parent


def package_rtl_bundle(rtl_dir: Path, out_tar_gz: Path) -> Path:
    """Create a standalone deterministic RTL release tarball with SHA256SUMS."""
    required = [*VERILOG_FILES, *HEX_ROM_FILES, "manifest.json"]
    checksum_lines: list[str] = []
    file_entries: list[tuple[str, bytes]] = []

    for name in sorted(required):
        fpath = rtl_dir / name
        if not fpath.is_file():
            raise FileNotFoundError(f"Missing release artifact {fpath}")
        raw = fpath.read_bytes()
        checksum_lines.append(f"{_sha256_bytes(raw)}  {name}\n")
        file_entries.append((name, raw))

    sha_bytes = "".join(checksum_lines).encode("utf-8")
    file_entries.append(("SHA256SUMS", sha_bytes))

    out_tar_gz.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(out_tar_gz, "w:gz") as tf:
        for name, raw in file_entries:
            info = tarfile.TarInfo(name=name)
            info.size = len(raw)
            info.mode = 0o644
            info.mtime = 0
            info.uid = 0
            info.gid = 0
            info.uname = "root"
            info.gname = "root"
            tf.addfile(info, io.BytesIO(raw))

    print(f"Packaged standalone RTL bundle: {out_tar_gz} ({len(file_entries)} files)", flush=True)
    return out_tar_gz


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-root", type=Path, default=Path("build/ecp5_canary"))
    parser.add_argument("--profile", choices=("full_16k", "opt_8k"), default="full_16k")
    parser.add_argument("--min-fmax", type=float, default=128.0)
    parser.add_argument("--skip-lint", action="store_true", help="Skip Verilator lint step")
    parser.add_argument("--package-rtl", type=Path, default=None, help="Emit standalone RTL .tar.gz bundle")
    parser.add_argument("--summary-json", type=Path, default=None)
    parser.add_argument("--summary-md", type=Path, default=None)
    args = parser.parse_args(argv)

    build_root = args.build_root
    fusesoc_cfg = str(REPO_ROOT / "fusesoc.conf")

    if not args.skip_lint:
        _run(
            [
                "fusesoc",
                "--config",
                fusesoc_cfg,
                "run",
                "--target=lint",
                "--build-root",
                str(build_root / "lint"),
                "adsb:core:adsb_rx_core:0.1.0",
            ]
        )
        _run(
            [
                "fusesoc",
                "--config",
                fusesoc_cfg,
                "run",
                "--target=lint",
                "--build-root",
                str(build_root / "lint"),
                "adsb:boards:ulx3s_85f:0.1.0",
            ]
        )

    synth_root = build_root / "synth"
    _run(
        [
            "fusesoc",
            "--config",
            fusesoc_cfg,
            "run",
            "--target=synth",
            "--build-root",
            str(synth_root),
            "adsb:boards:ulx3s_85f:0.1.0",
        ]
    )

    synth_work = (REPO_ROOT / synth_root / "adsb_boards_ulx3s_85f_0.1.0" / "synth-trellis").resolve()
    yosys_json = synth_work / "adsb_boards_ulx3s_85f_0.1.0.json"
    nextpnr_report = synth_work / "nextpnr_report.json"
    nextpnr_log = synth_work / "next.log"
    bitstream = synth_work / "adsb_boards_ulx3s_85f_0.1.0.bit"

    if not yosys_json.is_file():
        print(f"ERROR: Missing synthesized Yosys JSON: {yosys_json}", file=sys.stderr)
        return 1
    if not bitstream.is_file() or bitstream.stat().st_size == 0:
        print(f"ERROR: Missing or empty ecppack bitstream: {bitstream}", file=sys.stderr)
        return 1

    thresholds = CanaryThresholds.from_profile(
        profile=args.profile,
        min_fmax_mhz=args.min_fmax,
    )
    report = evaluate_canary(
        yosys_json_path=yosys_json,
        nextpnr_report_path=nextpnr_report,
        nextpnr_log_path=nextpnr_log,
        thresholds=thresholds,
    )
    md = format_markdown_summary(report, thresholds)
    print(md, end="")

    if args.summary_json is not None:
        out_j = (REPO_ROOT / args.summary_json) if not args.summary_json.is_absolute() else args.summary_json
        out_j.parent.mkdir(parents=True, exist_ok=True)
        out_j.write_text(
            json.dumps({"report": report.__dict__, "thresholds": thresholds.__dict__}, indent=2) + "\n",
            encoding="utf-8",
        )
    if args.summary_md is not None:
        out_m = (REPO_ROOT / args.summary_md) if not args.summary_md.is_absolute() else args.summary_md
        out_m.parent.mkdir(parents=True, exist_ok=True)
        out_m.write_text(md, encoding="utf-8")

    if args.package_rtl is not None:
        rtl_dir = _find_generated_rtl_dir(synth_work)
        out_tar = (REPO_ROOT / args.package_rtl) if not args.package_rtl.is_absolute() else args.package_rtl
        package_rtl_bundle(rtl_dir, out_tar)

    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
