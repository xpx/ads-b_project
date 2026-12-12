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
