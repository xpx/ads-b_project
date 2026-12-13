"""Pytest runner for Tier 2 cocotb 2.x + Verilator directed RTL system tests."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest
from cocotb_tools.runner import get_runner

pytestmark = pytest.mark.rtl


def test_rtl_directed_cocotb_suite(rtl_generated_dir: Path, tmp_path: Path) -> None:
    """Build AdsbRxCore once in Verilator (--x-initial unique, no trace) and run all 5 cocotb tests."""
    build_dir = tmp_path / "sim_build"
    build_dir.mkdir(parents=True, exist_ok=True)

    # Copy deterministic .hex ROMs into build_dir so $readmemh("./*.hex") resolves cleanly
    for hex_file in rtl_generated_dir.glob("*.hex"):
        shutil.copy2(hex_file, build_dir / hex_file.name)

    sources = [
        rtl_generated_dir / "rom_sdp_hex.v",
        rtl_generated_dir / "rom_tdp_hex.v",
        rtl_generated_dir / "cuckoo_rom_bank.v",
        rtl_generated_dir / "AdsbRxCore.v",
    ]

    runner = get_runner("verilator")
    runner.build(
        sources=sources,
        hdl_toplevel="AdsbRxCore",
        build_dir=build_dir,
        build_args=[
            "-O3",
            "--x-initial",
            "unique",
            "--x-assign",
            "unique",
            "-Wno-WIDTHTRUNC",
            "-Wno-DECLFILENAME",
            "-Wno-UNUSEDSIGNAL",
        ],
        always=False,
    )

    runner.test(
        hdl_toplevel="AdsbRxCore",
        test_module="sim.tests.rtl.cocotb_adsb_tb",
        build_dir=build_dir,
        test_dir=build_dir,
    )
