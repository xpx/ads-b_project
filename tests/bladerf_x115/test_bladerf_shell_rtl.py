"""Pytest runner for multi-clock cocotb + Verilator bladeRF x115 shell verification."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest
from cocotb_tools.runner import get_runner

pytestmark = pytest.mark.rtl

REPO_ROOT = Path(__file__).resolve().parents[2]
BLADERF_RTL_DIR = REPO_ROOT / "fpga" / "boards" / "bladerf_x115" / "rtl"


def test_bladerf_x115_shell_cocotb_suite(rtl_generated_dir: Path, tmp_path: Path) -> None:
    """Build adsb_bladerf_x115_shell + AdsbRxCore in Verilator and run all multi-clock tests."""
    build_dir = tmp_path / "sim_build"
    build_dir.mkdir(parents=True, exist_ok=True)

    for hex_file in rtl_generated_dir.glob("*.hex"):
        shutil.copy2(hex_file, build_dir / hex_file.name)

    sources = [
        rtl_generated_dir / "rom_sdp_hex.v",
        rtl_generated_dir / "rom_tdp_hex.v",
        rtl_generated_dir / "cuckoo_rom_bank.v",
        rtl_generated_dir / "AdsbRxCore.v",
        BLADERF_RTL_DIR / "adsb_async_fifo.v",
        BLADERF_RTL_DIR / "adsb_hb_ddc2x.v",
        BLADERF_RTL_DIR / "adsb_csr_mailbox.v",
        BLADERF_RTL_DIR / "adsb_iq_tap.v",
        BLADERF_RTL_DIR / "adsb_frame_packetizer.v",
        BLADERF_RTL_DIR / "adsb_bladerf_x115_shell.v",
    ]

    runner = get_runner("verilator")
    runner.build(
        sources=sources,
        hdl_toplevel="adsb_bladerf_x115_shell",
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
        hdl_toplevel="adsb_bladerf_x115_shell",
        test_module="tests.bladerf_x115.cocotb_bladerf_shell_tb",
        build_dir=build_dir,
        test_dir=build_dir,
    )
