"""Shared pytest fixtures for Tier 2 (cocotb) and Tier 3 (C++ Verilator) RTL suites."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SPINAL_DIR = REPO_ROOT / "hw" / "spinal"
RTL_GEN_DIR = REPO_ROOT / "rtl" / "generated"


def _rtl_needs_regen(out_dir: Path) -> bool:
    top_v = out_dir / "AdsbRxCore.v"
    if not top_v.exists():
        return True
    v_mtime = top_v.stat().st_mtime
    for src_dir in (SPINAL_DIR / "dsp", SPINAL_DIR / "core"):
        for f in src_dir.rglob("*"):
            if f.is_file() and f.suffix in (".scala", ".v") and f.stat().st_mtime > v_mtime:
                return True
    return False


@pytest.fixture(scope="session")
def rtl_generated_dir() -> Path:
    """Ensure rtl/generated/AdsbRxCore.v and .hex ROMs are up to date via ./millw."""
    RTL_GEN_DIR.mkdir(parents=True, exist_ok=True)
    if _rtl_needs_regen(RTL_GEN_DIR):
        subprocess.run(
            [
                "./millw",
                "--no-server",
                "adsb.runMain",
                "adsb.core.AdsbRxCoreGen",
                "--out-dir",
                str(RTL_GEN_DIR),
            ],
            cwd=SPINAL_DIR,
            check=True,
        )
    assert (RTL_GEN_DIR / "AdsbRxCore.v").exists()
    assert (RTL_GEN_DIR / "cuckoo_t0.hex").exists()
    return RTL_GEN_DIR
