"""Unit and integration tests for Step 3 FuseSoC generator and ECP5 canary checker."""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest
import yaml

from targets.fusesoc.check_ecp5_canary import (
    CanaryThresholds,
    evaluate_canary,
    format_markdown_summary,
)
from targets.fusesoc.generators import spinal_gen
from targets.fusesoc.run_ecp5_canary import package_rtl_bundle

REPO_ROOT = Path(__file__).resolve().parents[3]


def _write_mock_yosys_json(
    path: Path,
    *,
    dp16kd: int = 89,
    dsp: int = 30,
    lut4: int = 21500,
    ff: int = 16200,
    dlatch: int = 0,
    unmapped_mem: int = 0,
    unmapped_mul: int = 0,
) -> Path:
    cells: dict[str, dict[str, str]] = {}
    idx = 0
    for ctype, count in (
        ("DP16KD", dp16kd),
        ("MULT18X18D", dsp),
        ("LUT4", lut4),
        ("TRELLIS_FF", ff),
        ("EHXPLLL", 1),
        ("$dlatch", dlatch),
        ("$mem_v2", unmapped_mem),
        ("$mul", unmapped_mul),
    ):
        for _ in range(count):
            cells[f"c_{idx}"] = {"type": ctype}
            idx += 1
    payload = {
        "modules": {
            "adsb_ulx3s_85f_top": {
                "attributes": {"top": "00000000000000000000000000000001"},
                "cells": cells,
            }
        }
    }
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


def _write_mock_nextpnr_report(path: Path, fmax_mhz: float = 136.4) -> Path:
    payload = {
        "fmax": {
            "$glbnet$aclk": {"achieved": fmax_mhz, "constraint": 128.0},
            "$glbnet$clk_25mhz": {"achieved": 250.0, "constraint": 25.0},
        },
        "critical_paths": [
            {
                "from": "u_core.stage1.regA",
                "to": "u_core.stage1.regB",
                "path": [{"delay": 3.1}, {"delay": 4.2}],
            }
        ],
    }
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


@pytest.mark.unit
class TestCanaryChecker:
    def test_pass_full_16k(self, tmp_path: Path) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", dp16kd=89, dsp=30, lut4=22000)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json", fmax_mhz=132.5)
        th = CanaryThresholds.from_profile("full_16k")
        rep = evaluate_canary(yj, nr, thresholds=th)
        assert rep.passed, rep.failures
        assert rep.counts["DP16KD"] == 89
        assert rep.counts["MULT18X18D"] == 30
        assert rep.fmax_mhz == pytest.approx(132.5)
        md = format_markdown_summary(rep, th)
        assert "**PASS**" in md

    def test_pass_opt_8k(self, tmp_path: Path) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", dp16kd=74, dsp=32, lut4=24000)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json", fmax_mhz=128.0)
        th = CanaryThresholds.from_profile("opt_8k")
        rep = evaluate_canary(yj, nr, thresholds=th)
        assert rep.passed, rep.failures

    @pytest.mark.parametrize("dp16kd", [88, 92])
    def test_fail_dp16kd_out_of_range(self, tmp_path: Path, dp16kd: int) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", dp16kd=dp16kd)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json")
        rep = evaluate_canary(yj, nr, thresholds=CanaryThresholds.from_profile("full_16k"))
        assert not rep.passed
        assert any("DP16KD" in f for f in rep.failures)

    @pytest.mark.parametrize("dsp", [29, 33])
    def test_fail_dsp_out_of_range(self, tmp_path: Path, dsp: int) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", dsp=dsp)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json")
        rep = evaluate_canary(yj, nr)
        assert not rep.passed
        assert any("MULT18X18D" in f for f in rep.failures)

    def test_fail_lut4_exceeded(self, tmp_path: Path) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", lut4=40001)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json")
        rep = evaluate_canary(yj, nr)
        assert not rep.passed
        assert any("LUT4" in f for f in rep.failures)

    def test_fail_dlatch_and_unmapped(self, tmp_path: Path) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json", dlatch=1, unmapped_mem=1, unmapped_mul=2)
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json")
        rep = evaluate_canary(yj, nr)
        assert not rep.passed
        assert any("$dlatch" in f for f in rep.failures)
        assert any("$mem" in f for f in rep.failures)
        assert any("$mul" in f for f in rep.failures)

    def test_fail_fmax_below_128(self, tmp_path: Path) -> None:
        yj = _write_mock_yosys_json(tmp_path / "net.json")
        nr = _write_mock_nextpnr_report(tmp_path / "rep.json", fmax_mhz=127.9)
        rep = evaluate_canary(yj, nr)
        assert not rep.passed
        assert any("fmax" in f for f in rep.failures)
        assert any("stage1.regA" in f for f in rep.failures)

    def test_log_fallback_fmax_and_stat_json(self, tmp_path: Path) -> None:
        stat_json = tmp_path / "stat.json"
        stat_json.write_text(
            json.dumps(
                {
                    "design": {
                        "num_cells_by_type": {
                            "DP16KD": 90,
                            "MULT18X18D": 31,
                            "LUT4": 18500,
                            "TRELLIS_FF": 14000,
                        }
                    }
                }
            ),
            encoding="utf-8",
        )
        log = tmp_path / "next.log"
        log.write_text(
            "Info: Max frequency for clock '$glbnet$aclk': 119.50 MHz (FAIL at 128.00 MHz)\n"
            "Info: Max frequency for clock '$glbnet$aclk': 131.25 MHz (PASS at 128.00 MHz)\n",
            encoding="utf-8",
        )
        rep = evaluate_canary(stat_json, nextpnr_report_path=None, nextpnr_log_path=log)
        assert rep.passed, rep.failures
        assert rep.fmax_mhz == pytest.approx(131.25)


@pytest.mark.unit
class TestSpinalGenAndFuseSoC:
    def test_build_mill_command_and_build_id(self, tmp_path: Path) -> None:
        cmd = spinal_gen.build_mill_command(
            out_dir=tmp_path,
            params={
                "ring_depth": 8192,
                "with_csr": False,
                "build_id": "0xCAFEBABE",
                "trig_fifo_depth": 32,
                "icao_cache_sets": 256,
                "frame_fifo_depth": 16,
                "rom_dir": "roms",
            },
            repo_root=REPO_ROOT,
        )
        assert "--ring-depth" in cmd and "8192" in cmd
        assert "--no-csr" in cmd
        assert "--build-id" in cmd and "cafebabe" in cmd
        assert "--trig-fifo-depth" in cmd and "32" in cmd
        assert "--icao-cache-sets" in cmd and "256" in cmd
        assert "--frame-fifo-depth" in cmd and "16" in cmd
        assert "--rom-dir" in cmd and "roms" in cmd

        git_id = spinal_gen.resolve_build_id("git", REPO_ROOT)
        assert len(git_id) == 8
        int(git_id, 16)

    def test_spinal_gen_end_to_end_and_bundle(self, tmp_path: Path) -> None:
        gen_dir = tmp_path / "gen"
        gen_dir.mkdir()
        cfg_yml = tmp_path / "gen_cfg.yml"
        cfg_yml.write_text(
            yaml.safe_dump(
                {
                    "vlnv": "adsb:core:adsb_rx_core_test:0.1.0",
                    "files_root": str(REPO_ROOT / "targets" / "fusesoc"),
                    "gapi": "1.0",
                    "parameters": {
                        "ring_depth": 8192,
                        "with_csr": True,
                        "build_id": "12345678",
                    },
                }
            ),
            encoding="utf-8",
        )
        core_path = spinal_gen.run_generator(cfg_yml, work_dir=gen_dir)
        assert core_path.name == "adsb_rx_core_test.core"
        raw = core_path.read_text(encoding="utf-8")
        assert raw.startswith("CAPI=2:\n")
        manifest = json.loads((gen_dir / "manifest.json").read_text(encoding="utf-8"))
        assert manifest["parameters"]["ring_depth"] == 8192
        assert manifest["parameters"]["build_id"] == "12345678"
        for fname, expected_sha in manifest["sha256"].items():
            actual_sha = hashlib.sha256((gen_dir / fname).read_bytes()).hexdigest()
            assert actual_sha == expected_sha

        tar_path = package_rtl_bundle(gen_dir, tmp_path / "bundle.tar.gz")
        with tarfile.open(tar_path, "r:gz") as tf:
            names = set(tf.getnames())
        assert set(spinal_gen.VERILOG_FILES).issubset(names)
        assert set(spinal_gen.HEX_ROM_FILES).issubset(names)
        assert {"manifest.json", "SHA256SUMS"}.issubset(names)

    def test_fusesoc_setup_core_and_ulx3s(self, tmp_path: Path) -> None:
        fusesoc_bin = Path(sys.executable).parent / "fusesoc"
        fusesoc_cmd = str(fusesoc_bin) if fusesoc_bin.is_file() else "fusesoc"
        cfg = str(REPO_ROOT / "fusesoc.conf")

        subprocess.run(
            [
                fusesoc_cmd,
                "--config",
                cfg,
                "run",
                "--setup",
                "--target=lint",
                "--build-root",
                str(tmp_path / "core_lint"),
                "adsb:core:adsb_rx_core:0.1.0",
            ],
            cwd=REPO_ROOT,
            check=True,
        )
        subprocess.run(
            [
                fusesoc_cmd,
                "--config",
                cfg,
                "run",
                "--setup",
                "--target=synth",
                "--build-root",
                str(tmp_path / "ulx3s_synth"),
                "adsb:boards:ulx3s_85f:0.1.0",
            ],
            cwd=REPO_ROOT,
            check=True,
        )
        synth_dir = tmp_path / "ulx3s_synth" / "adsb_boards_ulx3s_85f_0.1.0" / "synth-trellis"
        assert (synth_dir / "Makefile").is_file()
        for hex_file in spinal_gen.HEX_ROM_FILES:
            assert (synth_dir / hex_file).is_file()
