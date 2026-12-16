# High-Sensitivity Multi-Vendor FPGA ADS-B Receiver (`more1090`-Class)

A vendor-agnostic FPGA implementation and bit-accurate fixed-point reference model of a high-sensitivity coherent Mode-S Extended Squitter (DF17/DF18) receiver operating on 8 Msps I/Q streams.

## Documentation

- [ADS-B Receiver Research](doc/adsb_receiver_research.md)
- [FPGA Architecture & Sizing Study](doc/fpga_architecture.md)
- [DSP & SpinalHDL Implementation Guide](doc/dsp_and_spinalhdl_guide.md)
- [Multi-Vendor FPGA Tool Flow & Verification Guide](doc/tool_flow.md)
- [Architecture Review & Design Decision Log](doc/architecture_review.md)
- [Lattice ECP5 ULX3S-85F Resource & Timing Report](doc/ecp5_ulx3s_85f_resource_report.md)
- [Nuand bladeRF 1.0 x115 Resource & Timing Report](doc/bladerf_x115_resource_report.md)
- [bladeRF 1.0 x115 Host CLI Reference (`adsb-bladerf`)](doc/bladerf_cli_guide.md)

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
uv run python -m sw.golden_model.export --out-dir /tmp/adsb_hex
```

## Quick Start (Step 2: SpinalHDL RTL Core & 3-Tier Verification)

Requires JDK 21, Verilator (`>= 5.054`), and `cocotb >= 2.0` (installed via `uv sync`):

```bash
# Tier 1: SpinalSim micro-unit & smoke tests (Scala + Verilator)
cd fpga/core && ./millw --no-server adsb.test

# Emit AdsbRxCore.v + deterministic .hex ROM tables into build/rtl/
cd fpga/core && ./millw --no-server adsb.runMain adsb.core.AdsbRxCoreGen --out-dir ../../build/rtl

# Tier 2: cocotb 2.x + Verilator directed system tests (vs Python golden model)
uv run pytest -v -s -m rtl tests/rtl/test_rtl_directed.py

# Tier 3: Non-tracing -O3 C++ Verilator harness (Monte Carlo, 1.0s AWGN & 20s Madrid SigMF)
make -C tests/verilator release
uv run pytest -v -s -m rtl_montecarlo tests/rtl/test_rtl_montecarlo_and_sigmf.py
```

## Quick Start (Step 3: Dockerized FuseSoC & Lattice ECP5 128 MHz Portability Canary)

Build the pinned toolchain container (OSS CAD Suite `2026-12-12`, JDK 21 + pre-warmed `./millw`, Python/`uv` with FuseSoC/Edalize/cocotb/pytest; auto-detects `docker` or `podman`):

```bash
# Build the local pinned FPGA toolchain image
./docker/run.sh --build

# Strict Verilator lint on core and ULX3S-85F shell via FuseSoC
./docker/run.sh fusesoc --config fusesoc.conf run --target=lint adsb:core:adsb_rx_core:0.1.0
./docker/run.sh fusesoc --config fusesoc.conf run --target=lint adsb:boards:ulx3s_85f:0.1.0

# End-to-end Lattice ECP5 (LFE5U-85F-6BG381C, 128 MHz) canary + resource/timing gate + RTL tarball
./docker/run.sh python fpga/fusesoc/run_ecp5_canary.py --package-rtl build/adsb_core_rtl.tar.gz

# Step 3 FuseSoC generator and canary checker unit tests
./docker/run.sh pytest -v tests/unit/test_fusesoc_and_canary.py
```

## Quick Start (Step 4: Nuand bladeRF 1.0 x115 Deployment & Host CLI)

Requires Quartus Prime Lite 22.1std installers placed under `tools/` (built into `adsb-quartus-lite:22.1std`) and `libbladeRF` on the host PC for live hardware operation:

```bash
# Build the Dockerized Quartus Prime Lite 22.1std + Cyclone IV + Nios II EDS image
./docker/run_quartus.sh --build

# Strict Verilator lint, multi-clock cocotb shell verification, and host unit tests
uv run fusesoc --config fusesoc.conf run --target=lint adsb:boards:bladerf_x115:0.1.0
uv run pytest -v -s -m rtl tests/bladerf_x115/test_bladerf_shell_rtl.py
uv run pytest -v tests/bladerf_x115/test_bladerf_host.py

# Build the bladeRF 1.0 x115 bitstream (build/bladerf_x115/out/adsb_more1090x115.rbf) and check reports
./fpga/boards/bladerf_x115/build_bladerf_x115.sh --docker
uv run python fpga/boards/bladerf_x115/check_quartus_reports.py build/bladerf_x115/out/

# Host CLI (adsb-bladerf): auto-loads bundled FPGA bitstream if needed; see doc/bladerf_cli_guide.md#quick-start-live-rf--csv-logging--tar1090
source .venv/bin/activate
adsb-bladerf run --mode rf --lo-profile +4m --gain 60 --beast-listen 0.0.0.0:30005 --ctrl-listen 127.0.0.1:30099 \
  --csv "logs/rf_adsb_$(date +%Y%m%d_%H%M)_p4m_g60.csv" --quiet
adsb-bladerf ctl status
adsb-bladerf ctl snapshot --out logs/snap --plot logs/snap.png
adsb-bladerf selftest
adsb-bladerf rf-verify --lo-profile +4m --gain 60 --seconds 3.0 --max-sigmf-mb 100 \
  --record-sigmf logs/rf_verify --plot logs/rf_verify.png --csv logs/rf_verify.csv --quiet
adsb-bladerf sigmf tests/datasets/madrid_1090/ADS-B_8Msps_2026-08-27T08:36:39.sigmf-meta \
  --disable-dc-notch --compare-jsonl tests/datasets/madrid_1090/madrid_cuckoo_v1.jsonl --quiet

# Live ADS-B map (Dockerized readsb + tar1090 bound on 0.0.0.0:8080, default 57.0086/9.9350, fed from Beast TCP :30005)
./docker/run_tar1090.sh start
# Or global CPR mode (no site pin): ADSB_LAT="" ADSB_LON="" TAR1090_ZOOM=5 ./docker/run_tar1090.sh start
```

## Repository Structure

```text
ads-b_project/
├── fpga/
│   ├── core/              # Step 2: SpinalHDL RTL (core/, dsp/, test/)
│   ├── fusesoc/           # Step 3: FuseSoC CAPI2 manifests, spinal_gen.py & ECP5 canary tools
│   └── boards/            # Per-board vendor shells (ulx3s_85f/, bladerf_x115/)
├── sw/
│   ├── bladerf_adsb/      # Step 4: Host PC libbladeRF CLI, SigMF streamer, Beast/AVR & plotters
│   ├── golden_model/      # Step 1: Bit-accurate Python/NumPy fixed-point DSP model
│   └── plot_ebn0_curves.py
├── tests/
│   ├── unit/              # Fast unit & FuseSoC generator/canary tests
│   ├── directed/          # End-to-end directed DSP verification tests
│   ├── montecarlo/        # Sensitivity curve & AWGN false-positive sweeps
│   ├── rtl/               # Tier 2 cocotb + Tier 3 C++ Verilator RTL suites
│   ├── bladerf_x115/      # Multi-clock bladeRF shell RTL + host runtime tests
│   └── verilator/         # Non-tracing -O3 C++ Verilator harness
├── docker/                # Pinned FPGA toolchains (OSS CAD Suite, Quartus Lite) & tar1090
├── doc/                   # Research, architecture, guides, reports, figures & ideas
└── build/                 # (.gitignore'd) Generated RTL (build/rtl/) & FPGA build outputs
```
