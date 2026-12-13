#!/usr/bin/env python3
"""Automated Lattice ECP5 (LFE5U-85F) resource & 128 MHz timing regression gate."""

from __future__ import annotations

import argparse
import json
import re
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

PROFILE_BRAM_BOUNDS: dict[str, tuple[int, int]] = {
    "full_16k": (89, 91),
    "opt_8k": (73, 75),
}

TRACKED_CELLS = (
    "DP16KD",
    "MULT18X18D",
    "LUT4",
    "TRELLIS_FF",
    "TRELLIS_DPR16X4",
    "CCU2C",
    "EHXPLLL",
)


@dataclass
class CanaryThresholds:
    profile: str = "full_16k"
    min_dp16kd: int = 89
    max_dp16kd: int = 91
    min_dsp: int = 30
    max_dsp: int = 32
    max_lut4: int = 40000
    min_fmax_mhz: float = 128.0
    clock_name: str = "aclk"

    @classmethod
    def from_profile(
        cls,
        profile: str = "full_16k",
        min_dsp: int = 30,
        max_dsp: int = 32,
        max_lut4: int = 40000,
        min_fmax_mhz: float = 128.0,
        clock_name: str = "aclk",
    ) -> CanaryThresholds:
        if profile not in PROFILE_BRAM_BOUNDS:
            raise ValueError(f"Unknown profile {profile!r}; expected one of {sorted(PROFILE_BRAM_BOUNDS)}")
        min_bram, max_bram = PROFILE_BRAM_BOUNDS[profile]
        return cls(
            profile=profile,
            min_dp16kd=min_bram,
            max_dp16kd=max_bram,
            min_dsp=min_dsp,
            max_dsp=max_dsp,
            max_lut4=max_lut4,
            min_fmax_mhz=min_fmax_mhz,
            clock_name=clock_name,
        )


@dataclass
class CanaryReport:
    passed: bool
    profile: str
    counts: dict[str, int]
    dlatch_count: int
    unmapped_mem_count: int
    unmapped_mul_count: int
    clock_matched: str | None
    fmax_mhz: float | None
    fmax_constraint_mhz: float | None
    worst_critical_path: dict[str, Any] | None
    failures: list[str] = field(default_factory=list)


def _count_module_cells(
    modules: dict[str, Any],
    mod_name: str,
    cache: dict[str, Counter[str]],
) -> Counter[str]:
    if mod_name in cache:
        return cache[mod_name]
    mod = modules[mod_name]
    counts: Counter[str] = Counter()
    for cell in (mod.get("cells") or {}).values():
        ctype = str(cell.get("type", ""))
        if ctype in modules and not (modules[ctype].get("attributes") or {}).get("blackbox"):
            counts.update(_count_module_cells(modules, ctype, cache))
        else:
            counts[ctype] += 1
    cache[mod_name] = counts
    return counts


def parse_yosys_cell_counts(yosys_json_path: Path) -> Counter[str]:
    """Parse primitive counts from either Yosys netlist JSON or `stat -json`."""
    data = json.loads(yosys_json_path.read_text(encoding="utf-8"))

    # Case 1: Yosys `stat -json` format
    if "design" in data and isinstance(data["design"], dict):
        by_type = data["design"].get("num_cells_by_type")
        if isinstance(by_type, dict):
            return Counter({str(k): int(v) for k, v in by_type.items()})

    # Case 2: Yosys `write_json` / `synth_ecp5 -json` netlist format
    modules = data.get("modules")
    if not isinstance(modules, dict) or not modules:
        raise ValueError(f"Unrecognized Yosys JSON structure in {yosys_json_path}")

    top_name: str | None = None
    for name, mod in modules.items():
        attrs = mod.get("attributes") or {}
        top_attr = attrs.get("top")
        if top_attr in (1, "1", "00000000000000000000000000000001"):
            top_name = name
            break
    if top_name is None:
        # Fallback: single non-blackbox module or largest cell-count module
        non_bb = [
            n for n, m in modules.items() if not (m.get("attributes") or {}).get("blackbox")
        ]
        candidates = non_bb or list(modules.keys())
        top_name = max(candidates, key=lambda n: len(modules[n].get("cells") or {}))

    cache: dict[str, Counter[str]] = {}
    return _count_module_cells(modules, top_name, cache)


def _match_clock_key(fmax_map: dict[str, Any], clock_name: str) -> str | None:
    if clock_name in fmax_map:
        return clock_name
    glb_key = f"$glbnet${clock_name}"
    if glb_key in fmax_map:
        return glb_key
    # Case-insensitive exact or suffix match (e.g. `$glbnet$aclk$TRELLIS_IO_IN` or `u_pll.CLKOP`)
    lowered = clock_name.lower()
    matches = [k for k in fmax_map if lowered in k.lower()]
    if matches:
        return min(matches, key=len)
    return None


def parse_nextpnr_timing(
    report_path: Path | None,
    log_path: Path | None,
    clock_name: str = "aclk",
) -> tuple[str | None, float | None, float | None, dict[str, Any] | None]:
    """Extract achieved/constraint fmax (MHz) and worst critical path from nextpnr output."""
    matched_clk: str | None = None
    achieved: float | None = None
    constraint: float | None = None
    worst_path: dict[str, Any] | None = None

    if report_path is not None and report_path.is_file():
        data = json.loads(report_path.read_text(encoding="utf-8"))
        fmax_map = data.get("fmax") or {}
        if isinstance(fmax_map, dict) and fmax_map:
            matched_clk = _match_clock_key(fmax_map, clock_name)
            if matched_clk is not None:
                entry = fmax_map[matched_clk]
                if isinstance(entry, dict):
                    if entry.get("achieved") is not None:
                        achieved = float(entry["achieved"])
                    if entry.get("constraint") is not None:
                        constraint = float(entry["constraint"])

        crit_paths = data.get("critical_paths") or []
        if isinstance(crit_paths, list) and crit_paths:
            best = crit_paths[0]
            if isinstance(best, dict):
                path_items = best.get("path") or []
                total_ns = sum(float(p.get("delay", 0.0)) for p in path_items if isinstance(p, dict))
                worst_path = {
                    "from": best.get("from"),
                    "to": best.get("to"),
                    "delay_ns": round(total_ns, 3),
                    "hops": len(path_items),
                }

    if achieved is None and log_path is not None and log_path.is_file():
        text = log_path.read_text(encoding="utf-8", errors="replace")
        pattern = re.compile(
            r"Max frequency for clock\s+'([^']+)':\s*([0-9]+(?:\.[0-9]+)?)\s*MHz"
            r"(?:\s*\((?:PASS|FAIL)\s+at\s+([0-9]+(?:\.[0-9]+)?)\s*MHz\))?",
            re.IGNORECASE,
        )
        candidates: list[tuple[str, float, float | None]] = []
        for m in pattern.finditer(text):
            clk = m.group(1)
            ach = float(m.group(2))
            con = float(m.group(3)) if m.group(3) else None
            if clock_name.lower() in clk.lower():
                candidates.append((clk, ach, con))
        if candidates:
            # Prefer last occurrence (post-routing fmax)
            matched_clk, achieved, constraint = candidates[-1]

    return matched_clk, achieved, constraint, worst_path


def evaluate_canary(
    yosys_json_path: Path,
    nextpnr_report_path: Path | None = None,
    nextpnr_log_path: Path | None = None,
    thresholds: CanaryThresholds | None = None,
) -> CanaryReport:
    """Evaluate all ECP5 resource, latch/inference, and fmax regression gates."""
    th = thresholds or CanaryThresholds()
    raw_counts = parse_yosys_cell_counts(yosys_json_path)

    counts = {cell: int(raw_counts.get(cell, 0)) for cell in TRACKED_CELLS}
    dlatch_count = sum(
        cnt
        for ctype, cnt in raw_counts.items()
        if ctype.startswith("$dlatch") or ctype.startswith("$_DLATCH")
    )
    unmapped_mem_count = sum(
        cnt for ctype, cnt in raw_counts.items() if ctype.startswith("$mem")
    )
    unmapped_mul_count = int(raw_counts.get("$mul", 0))

    clock_matched, fmax_mhz, fmax_constraint, worst_path = parse_nextpnr_timing(
        nextpnr_report_path, nextpnr_log_path, clock_name=th.clock_name
    )

    failures: list[str] = []
    dp16kd = counts["DP16KD"]
    dsp = counts["MULT18X18D"]
    lut4 = counts["LUT4"]

    if not (th.min_dp16kd <= dp16kd <= th.max_dp16kd):
        failures.append(
            f"DP16KD={dp16kd} outside [{th.min_dp16kd}, {th.max_dp16kd}] for profile '{th.profile}'"
        )
    if not (th.min_dsp <= dsp <= th.max_dsp):
        failures.append(f"MULT18X18D={dsp} outside [{th.min_dsp}, {th.max_dsp}]")
    if lut4 > th.max_lut4:
        failures.append(f"LUT4={lut4} exceeds max {th.max_lut4}")
    if dlatch_count > 0:
        failures.append(f"$dlatch={dlatch_count} (zero latches allowed)")
    if unmapped_mem_count > 0:
        failures.append(f"unmapped $mem*={unmapped_mem_count} (must be 0)")
    if unmapped_mul_count > 0:
        failures.append(f"unmapped $mul={unmapped_mul_count} (must be 0)")

    if fmax_mhz is None:
        failures.append(f"Could not find achieved fmax for clock '{th.clock_name}'")
    elif fmax_mhz < th.min_fmax_mhz:
        extra = ""
        if worst_path:
            extra = (
                f" (worst path: {worst_path.get('from')} -> {worst_path.get('to')}, "
                f"{worst_path.get('delay_ns')} ns across {worst_path.get('hops')} hops)"
            )
        failures.append(f"{th.clock_name} fmax={fmax_mhz:.2f} MHz < {th.min_fmax_mhz:.2f} MHz{extra}")

    return CanaryReport(
        passed=len(failures) == 0,
        profile=th.profile,
        counts=counts,
        dlatch_count=dlatch_count,
        unmapped_mem_count=unmapped_mem_count,
        unmapped_mul_count=unmapped_mul_count,
        clock_matched=clock_matched,
        fmax_mhz=fmax_mhz,
        fmax_constraint_mhz=fmax_constraint,
        worst_critical_path=worst_path,
        failures=failures,
    )


def format_markdown_summary(report: CanaryReport, thresholds: CanaryThresholds) -> str:
    status = "PASS" if report.passed else "FAIL"
    fmax_str = f"{report.fmax_mhz:.2f} MHz" if report.fmax_mhz is not None else "N/A"
    lines = [
        f"## Lattice ECP5 Portability Canary Summary (`{report.profile}`): **{status}**",
        "",
        "| Metric | Observed | Gate | Status |",
        "| :--- | ---: | :--- | :---: |",
        f"| `DP16KD` (EBR18) | {report.counts['DP16KD']} | `{thresholds.min_dp16kd}..{thresholds.max_dp16kd}` | {'PASS' if thresholds.min_dp16kd <= report.counts['DP16KD'] <= thresholds.max_dp16kd else 'FAIL'} |",
        f"| `MULT18X18D` (DSP) | {report.counts['MULT18X18D']} | `{thresholds.min_dsp}..{thresholds.max_dsp}` | {'PASS' if thresholds.min_dsp <= report.counts['MULT18X18D'] <= thresholds.max_dsp else 'FAIL'} |",
        f"| `LUT4` | {report.counts['LUT4']} | `<= {thresholds.max_lut4}` | {'PASS' if report.counts['LUT4'] <= thresholds.max_lut4 else 'FAIL'} |",
        f"| `TRELLIS_FF` | {report.counts['TRELLIS_FF']} | info | - |",
        f"| `TRELLIS_DPR16X4` | {report.counts['TRELLIS_DPR16X4']} | info | - |",
        f"| `CCU2C` | {report.counts['CCU2C']} | info | - |",
        f"| `EHXPLLL` | {report.counts['EHXPLLL']} | info | - |",
        f"| `$dlatch` | {report.dlatch_count} | `== 0` | {'PASS' if report.dlatch_count == 0 else 'FAIL'} |",
        f"| Unmapped `$mem*` / `$mul` | {report.unmapped_mem_count} / {report.unmapped_mul_count} | `0 / 0` | {'PASS' if (report.unmapped_mem_count == 0 and report.unmapped_mul_count == 0) else 'FAIL'} |",
        f"| `{thresholds.clock_name}` `fmax` | {fmax_str} | `>= {thresholds.min_fmax_mhz:.1f} MHz` | {'PASS' if (report.fmax_mhz is not None and report.fmax_mhz >= thresholds.min_fmax_mhz) else 'FAIL'} |",
    ]
    if report.worst_critical_path:
        wp = report.worst_critical_path
        lines.extend(
            [
                "",
                f"**Worst Critical Path:** `{wp.get('from')}` -> `{wp.get('to')}` "
                f"({wp.get('delay_ns')} ns, {wp.get('hops')} hops)",
            ]
        )
    if report.failures:
        lines.extend(["", "### Failures", *(f"- {msg}" for msg in report.failures)])
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yosys-json", type=Path, required=True, help="Yosys JSON netlist or stat -json")
    parser.add_argument("--nextpnr-report", type=Path, default=None, help="nextpnr-ecp5 --report JSON")
    parser.add_argument("--nextpnr-log", type=Path, default=None, help="nextpnr-ecp5 log fallback")
    parser.add_argument("--profile", choices=sorted(PROFILE_BRAM_BOUNDS), default="full_16k")
    parser.add_argument("--min-dsp", type=int, default=30)
    parser.add_argument("--max-dsp", type=int, default=32)
    parser.add_argument("--max-lut4", type=int, default=40000)
    parser.add_argument("--min-fmax", type=float, default=128.0)
    parser.add_argument("--clock-name", default="aclk")
    parser.add_argument("--summary-json", type=Path, default=None)
    parser.add_argument("--summary-md", type=Path, default=None)
    args = parser.parse_args(argv)

    thresholds = CanaryThresholds.from_profile(
        profile=args.profile,
        min_dsp=args.min_dsp,
        max_dsp=args.max_dsp,
        max_lut4=args.max_lut4,
        min_fmax_mhz=args.min_fmax,
        clock_name=args.clock_name,
    )
    report = evaluate_canary(
        yosys_json_path=args.yosys_json,
        nextpnr_report_path=args.nextpnr_report,
        nextpnr_log_path=args.nextpnr_log,
        thresholds=thresholds,
    )
    md = format_markdown_summary(report, thresholds)
    print(md, end="")

    if args.summary_json is not None:
        args.summary_json.parent.mkdir(parents=True, exist_ok=True)
        payload = {"report": asdict(report), "thresholds": asdict(thresholds)}
        args.summary_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    if args.summary_md is not None:
        args.summary_md.parent.mkdir(parents=True, exist_ok=True)
        args.summary_md.write_text(md, encoding="utf-8")

    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
