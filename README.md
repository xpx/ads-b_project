# High-Sensitivity Multi-Vendor FPGA ADS-B Receiver (`more1090`-Class)

A vendor-agnostic FPGA implementation and bit-accurate fixed-point reference model of a high-sensitivity coherent Mode-S Extended Squitter (DF17/DF18) receiver operating on 8 Msps I/Q streams.

## Documentation

- [ADS-B Receiver Research](doc/adsb_receiver_research.md)
- [FPGA Architecture & Sizing Study](doc/fpga_architecture.md)
- [Multi-Vendor FPGA Tool Flow & Verification Guide](doc/tool_flow.md)
- [Architecture Review & Design Decision Log](doc/architecture_review.md)

## Quick Start (Step 1: Python Golden Model)

This project uses [`uv`](https://docs.astral.sh/uv/) with Python `>= 3.12`:

```bash
# Create/sync virtual environment
uv sync

# Run unit & directed tests
uv run pytest -n auto -m "not montecarlo and not more1090"

# Run full Monte Carlo sensitivity sweep & AWGN false-positive audit
uv run pytest -v -s -m montecarlo

# Export deterministic .hex ROM tables (2-slot Cuckoo & quarter-wave pre-twiddle)
uv run python -m sim.golden_model.export --out-dir /tmp/adsb_hex
```

## Quick Start (Step 2: SpinalHDL RTL Core & 3-Tier Verification)

Requires JDK 21, Verilator (`>= 5.054`), and `cocotb >= 2.0` (installed via `uv sync`):

```bash
# Tier 1: SpinalSim micro-unit & smoke tests (Scala + Verilator)
cd hw/spinal && ./millw --no-server adsb.test

# Emit AdsbRxCore.v + deterministic .hex ROM tables into rtl/generated/
cd hw/spinal && ./millw --no-server adsb.runMain adsb.core.AdsbRxCoreGen --out-dir ../../rtl/generated

# Tier 2: cocotb 2.x + Verilator directed system tests (vs Python golden model)
uv run pytest -v -s -m rtl sim/tests/rtl/test_rtl_directed.py

# Tier 3: Non-tracing -O3 C++ Verilator harness (Monte Carlo, 1.0s AWGN & 20s Madrid SigMF)
make -C sim/verilator_harness release
uv run pytest -v -s -m rtl_montecarlo sim/tests/rtl/test_rtl_montecarlo_and_sigmf.py
```

## Repository Structure

```text
ads-b_project/
├── hw/spinal/             # Step 2: SpinalHDL RTL (core/, dsp/, cdc/)
├── rtl/generated/         # .gitignore'd build output (FuseSoC spinal_gen.py)
├── targets/               # FuseSoC manifests & per-board vendor shells
├── sim/
│   ├── golden_model/      # Step 1: Bit-accurate Python/NumPy fixed-point model
│   ├── tests/             # pytest unit, directed, and Monte Carlo suites
│   └── verilator_harness/ # Step 2/3: Non-tracing -O3 C++ Verilator harness
└── doc/                   # Research, architecture, tool flow, and design log
```
