#!/usr/bin/env python3
"""Automated Quartus Prime report gate parser for Nuand bladeRF 1.0 x115 (EP4CE115F23C8).

Parallels targets/fusesoc/check_ecp5_canary.py: parses Quartus .fit.summary, .fit.rpt,
.map.summary, .sta.rpt, and checks the generated .rbf bitstream against resource & timing gates.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class QuartusMetrics:
    device: str | None
    total_logic_elements: int | None
    total_logic_elements_avail: int | None
    total_registers: int | None
    total_memory_bits: int | None
    total_memory_bits_avail: int | None
    m9k_blocks: int | None
    m9k_blocks_avail: int | None
    dsp_9bit_elements: int | None
    dsp_9bit_avail: int | None
    dsp_18x18_equiv: float | None
    total_plls: int | None
    total_plls_avail: int | None
    adsb_aclk_fmax_mhz: float | None
    adsb_aclk_restricted_fmax_mhz: float | None
    worst_setup_slack_ns: float | None
    worst_hold_slack_ns: float | None
    adsb_setup_slack_ns: float | None
    adsb_hold_slack_ns: float | None
    rbf_size_bytes: int | None


@dataclass(frozen=True)
class QuartusGateThresholds:
    max_le: int = 80_000
    min_m9k: int = 180
    max_m9k: int = 340
    min_dsp_9bit: int = 60     # >= 30 18x18 multipliers (AdsbRxCore uses 30)
    max_dsp_9bit: int = 120    # <= 60 18x18 multipliers
    min_plls: int = 3
    max_plls: int = 4
    min_adsb_fmax_mhz: float = 128.0
    min_hold_slack_ns: float = 0.0
    min_rbf_bytes: int = 1_000_000


def _parse_int(s: str) -> int:
    return int(s.replace(",", "").strip())


def parse_fit_summary(text: str) -> dict[str, Any]:
    out: dict[str, Any] = {}

    m = re.search(r"Device\s*:\s*(\S+)", text)
    if m:
        out["device"] = m.group(1)

    m = re.search(r"Total logic elements\s*:\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        out["total_logic_elements"] = _parse_int(m.group(1))
        out["total_logic_elements_avail"] = _parse_int(m.group(2))

    m = re.search(r"Total registers\s*:\s*([\d,]+)", text)
    if m:
        out["total_registers"] = _parse_int(m.group(1))

    m = re.search(r"Total memory bits\s*:\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        out["total_memory_bits"] = _parse_int(m.group(1))
        out["total_memory_bits_avail"] = _parse_int(m.group(2))

    m = re.search(r"Embedded Multiplier 9-bit elements\s*:\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        out["dsp_9bit_elements"] = _parse_int(m.group(1))
        out["dsp_9bit_avail"] = _parse_int(m.group(2))
        out["dsp_18x18_equiv"] = out["dsp_9bit_elements"] / 2.0

    m = re.search(r"Total PLLs\s*:\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        out["total_plls"] = _parse_int(m.group(1))
        out["total_plls_avail"] = _parse_int(m.group(2))

    return out


def parse_fit_rpt_m9k(text: str) -> tuple[int | None, int | None]:
    # Quartus Cyclone IV fit.rpt line: "; M9Ks  ; 234 / 432 ( 54 % ) ;"
    m = re.search(r";\s*M9Ks\s*;\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        return _parse_int(m.group(1)), _parse_int(m.group(2))
    # Alternative phrasing
    m = re.search(r"M9K blocks\s*[:;]\s*([\d,]+)\s*/\s*([\d,]+)", text)
    if m:
        return _parse_int(m.group(1)), _parse_int(m.group(2))
    return None, None


def parse_sta_rpt(text: str) -> dict[str, Any]:
    """Extract worst-corner Fmax and setup/hold slack from Quartus Timing Analyzer (.sta.rpt)."""
    out: dict[str, Any] = {
        "adsb_aclk_fmax_mhz": None,
        "adsb_aclk_restricted_fmax_mhz": None,
        "worst_setup_slack_ns": None,
        "worst_hold_slack_ns": None,
        "adsb_setup_slack_ns": None,
        "adsb_hold_slack_ns": None,
    }

    # Match Slow-model Fmax rows mentioning U_adsb_pll (takes worst/minimum across all corners)
    # Row format: ; 134.52 MHz ; 134.52 MHz ; U_adsb_pll|altpll_component|auto_generated|pll1|clk[0] ;
    fmax_vals: list[float] = []
    rfmax_vals: list[float] = []
    for m in re.finditer(
        r";\s*([0-9]+(?:\.[0-9]+)?)\s*MHz\s*;\s*([0-9]+(?:\.[0-9]+)?)\s*MHz\s*;\s*([^;\n]*U_adsb_pll[^;\n]*);",
        text,
    ):
        fmax_vals.append(float(m.group(1)))
        rfmax_vals.append(float(m.group(2)))

    if fmax_vals:
        out["adsb_aclk_fmax_mhz"] = min(fmax_vals)
        out["adsb_aclk_restricted_fmax_mhz"] = min(rfmax_vals)

    # Parse Setup Summary and Hold Summary sections across all operating corners
    # Table rows: ; <clock_name> ; <slack> ; <tns> ;
    current_section: str | None = None
    setup_slacks: list[float] = []
    hold_slacks: list[float] = []
    adsb_setup_slacks: list[float] = []
    adsb_hold_slacks: list[float] = []

    for line in text.splitlines():
        if "Setup Summary" in line and line.strip().startswith(";"):
            current_section = "setup"
            continue
        if "Hold Summary" in line and line.strip().startswith(";"):
            current_section = "hold"
            continue
        if line.strip().startswith("+--") and current_section in ("setup", "hold"):
            continue
        if current_section in ("setup", "hold"):
            if line.strip().startswith(";") and "Clock" not in line and "Slack" not in line:
                parts = [p.strip() for p in line.strip().strip(";").split(";")]
                if len(parts) >= 2:
                    clk_name = parts[0]
                    try:
                        slack = float(parts[1])
                    except ValueError:
                        current_section = None
                        continue
                    if current_section == "setup":
                        setup_slacks.append(slack)
                        if "U_adsb_pll" in clk_name:
                            adsb_setup_slacks.append(slack)
                    else:
                        hold_slacks.append(slack)
                        if "U_adsb_pll" in clk_name:
                            adsb_hold_slacks.append(slack)
            elif not line.strip().startswith(";"):
                current_section = None

    if setup_slacks:
        out["worst_setup_slack_ns"] = min(setup_slacks)
    if hold_slacks:
        out["worst_hold_slack_ns"] = min(hold_slacks)
    if adsb_setup_slacks:
        out["adsb_setup_slack_ns"] = min(adsb_setup_slacks)
    if adsb_hold_slacks:
        out["adsb_hold_slack_ns"] = min(adsb_hold_slacks)

    return out


def collect_metrics(report_dir: Path) -> QuartusMetrics:
    fit_summaries = sorted(report_dir.glob("*.fit.summary"))
    fit_rpts = sorted(report_dir.glob("*.fit.rpt"))
    sta_rpts = sorted(report_dir.glob("*.sta.rpt"))
    rbfs = sorted(report_dir.glob("*.rbf"))

    fit_data: dict[str, Any] = {}
    if fit_summaries:
        fit_data = parse_fit_summary(fit_summaries[0].read_text(encoding="utf-8", errors="replace"))

    m9k_used, m9k_avail = (None, None)
    if fit_rpts:
        m9k_used, m9k_avail = parse_fit_rpt_m9k(
            fit_rpts[0].read_text(encoding="utf-8", errors="replace")
        )

    sta_data: dict[str, Any] = {}
    if sta_rpts:
        sta_data = parse_sta_rpt(sta_rpts[0].read_text(encoding="utf-8", errors="replace"))

    rbf_size = rbfs[0].stat().st_size if rbfs else None

    return QuartusMetrics(
        device=fit_data.get("device"),
        total_logic_elements=fit_data.get("total_logic_elements"),
        total_logic_elements_avail=fit_data.get("total_logic_elements_avail"),
        total_registers=fit_data.get("total_registers"),
        total_memory_bits=fit_data.get("total_memory_bits"),
        total_memory_bits_avail=fit_data.get("total_memory_bits_avail"),
        m9k_blocks=m9k_used,
        m9k_blocks_avail=m9k_avail,
        dsp_9bit_elements=fit_data.get("dsp_9bit_elements"),
        dsp_9bit_avail=fit_data.get("dsp_9bit_avail"),
        dsp_18x18_equiv=fit_data.get("dsp_18x18_equiv"),
        total_plls=fit_data.get("total_plls"),
        total_plls_avail=fit_data.get("total_plls_avail"),
        adsb_aclk_fmax_mhz=sta_data.get("adsb_aclk_fmax_mhz"),
        adsb_aclk_restricted_fmax_mhz=sta_data.get("adsb_aclk_restricted_fmax_mhz"),
        worst_setup_slack_ns=sta_data.get("worst_setup_slack_ns"),
        worst_hold_slack_ns=sta_data.get("worst_hold_slack_ns"),
        adsb_setup_slack_ns=sta_data.get("adsb_setup_slack_ns"),
        adsb_hold_slack_ns=sta_data.get("adsb_hold_slack_ns"),
        rbf_size_bytes=rbf_size,
    )


def evaluate_gates(
    metrics: QuartusMetrics,
    thresholds: QuartusGateThresholds = QuartusGateThresholds(),
) -> list[str]:
    failures: list[str] = []

    if metrics.total_logic_elements is None:
        failures.append("Missing total_logic_elements from .fit.summary")
    elif metrics.total_logic_elements > thresholds.max_le:
        failures.append(
            f"Logic elements {metrics.total_logic_elements} > max {thresholds.max_le}"
        )

    if metrics.m9k_blocks is None:
        failures.append("Missing M9K block count from .fit.rpt")
    elif not (thresholds.min_m9k <= metrics.m9k_blocks <= thresholds.max_m9k):
        failures.append(
            f"M9K blocks {metrics.m9k_blocks} outside expected [{thresholds.min_m9k}, {thresholds.max_m9k}]"
        )

    if metrics.dsp_9bit_elements is None:
        failures.append("Missing 9-bit DSP element count from .fit.summary")
    elif not (thresholds.min_dsp_9bit <= metrics.dsp_9bit_elements <= thresholds.max_dsp_9bit):
        failures.append(
            f"9-bit DSP elements {metrics.dsp_9bit_elements} outside [{thresholds.min_dsp_9bit}, {thresholds.max_dsp_9bit}]"
        )

    if metrics.total_plls is None:
        failures.append("Missing PLL count from .fit.summary")
    elif not (thresholds.min_plls <= metrics.total_plls <= thresholds.max_plls):
        failures.append(
            f"PLLs {metrics.total_plls} outside [{thresholds.min_plls}, {thresholds.max_plls}]"
        )

    if metrics.adsb_aclk_fmax_mhz is None:
        failures.append("Missing U_adsb_pll Fmax from .sta.rpt")
    elif metrics.adsb_aclk_fmax_mhz < thresholds.min_adsb_fmax_mhz:
        failures.append(
            f"adsb_aclk Fmax {metrics.adsb_aclk_fmax_mhz:.2f} MHz < {thresholds.min_adsb_fmax_mhz:.2f} MHz"
        )

    if metrics.adsb_hold_slack_ns is not None and metrics.adsb_hold_slack_ns < thresholds.min_hold_slack_ns:
        failures.append(
            f"adsb_aclk hold slack {metrics.adsb_hold_slack_ns:.3f} ns < {thresholds.min_hold_slack_ns:.3f} ns"
        )

    if metrics.worst_hold_slack_ns is not None and metrics.worst_hold_slack_ns < thresholds.min_hold_slack_ns:
        failures.append(
            f"Overall worst hold slack {metrics.worst_hold_slack_ns:.3f} ns < {thresholds.min_hold_slack_ns:.3f} ns"
        )

    if metrics.rbf_size_bytes is None:
        failures.append("Missing .rbf bitstream output")
    elif metrics.rbf_size_bytes < thresholds.min_rbf_bytes:
        failures.append(
            f".rbf bitstream too small: {metrics.rbf_size_bytes} bytes < {thresholds.min_rbf_bytes}"
        )

    return failures


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate bladeRF x115 Quartus Prime reports")
    parser.add_argument("report_dir", type=Path, help="Directory containing .fit.summary, .fit.rpt, .sta.rpt, .rbf")
    parser.add_argument("--json", action="store_true", help="Emit JSON summary")
    parser.add_argument("--min-fmax", type=float, default=128.0, help="Minimum adsb_aclk Fmax (MHz)")
    args = parser.parse_args(argv)

    metrics = collect_metrics(args.report_dir)
    thresholds = QuartusGateThresholds(min_adsb_fmax_mhz=args.min_fmax)
    failures = evaluate_gates(metrics, thresholds)

    if args.json:
        print(json.dumps({"metrics": asdict(metrics), "failures": failures, "passed": not failures}, indent=2))
    else:
        print("=== bladeRF x115 (EP4CE115F23C8) Quartus Report Check ===")
        for k, v in asdict(metrics).items():
            print(f"  {k:32s}: {v}")
        if failures:
            print("\nFAILURES:")
            for f in failures:
                print(f"  - {f}")
        else:
            print("\nSTATUS: PASS")

    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
