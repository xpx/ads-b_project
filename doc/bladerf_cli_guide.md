# bladeRF 1.0 x115 Host CLI Reference (`adsb-bladerf`)

Complete usage guide for `host/bladerf_adsb/cli.py` — the host runtime, live RF receiver, simultaneous post-DDC IQ tap / SigMF recorder, diagnostic plotter, Mode 2 HIL tester, and Mode-S Beast/AVR server for the Nuand bladeRF 1.0 x115 (`EP4CE115F23C8`).

---

## Quick Start: Live RF + CSV Logging + `tar1090`

End-to-end commands to bring up the live 1090 MHz RF receiver with CSV logging, Beast TCP (`:30005`), live control socket (`:30099`), and the `adsb-tar1090` web map (`http://localhost:8080`).

> **Auto-loading FPGA bitstream:** `adsb-bladerf` bundles the hardware-verified `adsb_more1090x115` bitstream (`host/bladerf_adsb/bitstreams/adsb_more1090x115.rbf.gz`) and automatically loads it on startup if the bladeRF FPGA is unconfigured (e.g. after power-cycle / USB reconnect) or running a different image. If our ADS-B bitstream is already loaded and PLL-locked, startup skips reprogramming.

1. **Activate the virtual environment** (run `uv sync` once so `adsb-bladerf` is installed in `.venv/bin/`):
   ```bash
   source .venv/bin/activate
   ```

2. **Start the persistent live RF receiver daemon** (`+4m` LO profile, `60 dB` gain, timestamped CSV log):
   ```bash
   adsb-bladerf run \
     --mode rf \
     --lo-profile +4m \
     --gain 60 \
     --beast-listen 0.0.0.0:30005 \
     --ctrl-listen 127.0.0.1:30099 \
     --csv "logs/rf_adsb_$(date +%Y%m%d_%H%M)_p4m_g60.csv" \
     --quiet
   ```
   *(Omit `--quiet` to also stream decoded frames to stdout. Override auto-loading with `--bitstream <path>`, `--reload-fpga`, or `--no-auto-load`.)*

3. **Start `adsb-tar1090`** (bound on `0.0.0.0:8080`, default receiver location `57.0086, 9.9350`, zoom `8`):
   ```bash
   ./docker/run_tar1090.sh start

   # Or global CPR mode (no fixed site pin / no --max-range filter)
   ADSB_LAT="" ADSB_LON="" TAR1090_ZOOM=5 ./docker/run_tar1090.sh start
   ```

4. **Monitor or stop cleanly** (from a second terminal with `.venv` activated):
   ```bash
   adsb-bladerf ctl status          # Check FPGA lock, noise floor, frame/drop counters
   ./docker/run_tar1090.sh logs     # Verify readsb Beast TCP connection
   adsb-bladerf ctl stop            # Gracefully stop the receiver daemon
   ./docker/run_tar1090.sh stop     # Stop and remove the tar1090 container
   ```

---

## 1. Invocation & Environment

Activate the project virtual environment (after a one-time `uv sync`) to use `adsb-bladerf`, or invoke the Python module directly:

```bash
source .venv/bin/activate
adsb-bladerf <subcommand> [options]
# or without re-syncing entry points:
python -m host.bladerf_adsb.cli <subcommand> [options]
```

**Global option (before `<subcommand>`):**
- `--device <spec>` — Optional `libbladeRF` device specifier (e.g. `*:serial=0598...`). Omit to open the first attached bladeRF.

**Automatic Bitstream Resolution (`run`, `rf`, `rf-verify`, `sigmf`, `selftest`, `load`):**
When the FPGA needs programming (unconfigured, mismatched `SHELL_ID`/`CORE_BUILD_ID`, PLL unlocked, or `--reload-fpga`), bitstreams (`.rbf` or `.rbf.gz`) are resolved in priority order:
1. Explicit `--bitstream <path>` CLI argument
2. `ADSB_BLADERF_BITSTREAM` environment variable
3. Local Quartus build output `build/bladerf_x115/out/adsb_more1090x115.rbf` (if present)
4. Bundled package bitstream `host/bladerf_adsb/bitstreams/adsb_more1090x115.rbf.gz`

Pass `--no-auto-load` to disable automatic FPGA programming on startup, or `--reload-fpga` to force a fresh load.

**Library & Hardware Requirements:**
- **`libbladeRF.so.2`:** Resolved in order from `BLADERF_LIB_PATH`, system library search path, or locally built `build/bladerf_x115/libbladerf_build/output/libbladeRF.so.2`.
- **FX3 Firmware:** Must be **`>= v2.6.0`** to match Nuand FPGA BSP `v0.16.0`.
- **USB Link:** Live ADS-B decoding, `ctl snapshot`, and `on-frame` IQ tap work cleanly on both **USB 2.0 `HIGH_SPEED`** and **USB 3.0 `SUPER_SPEED`**. Continuous simultaneous `8.000 Msps` IQ recording (`--tap-mode continuous`, `32.3 MB/s`) requires **USB 3.0 `SUPER_SPEED`** for zero drops.

---

## 2. Coordinated LO Profiles & RX Gain Tuning

### LO Profiles (`--lo-profile`)

| Profile | LMS6002D LO | ADC Rate | Analog LPF | FPGA Shell DDC | Core LO Offset | Recommended Use |
| :--- | ---: | ---: | ---: | :--- | ---: | :--- |
| **`+4m`** *(default)* | `1,094.0 MHz` | `16.0 Msps` | `14 MHz` | Pre-DC + `+fs/4` + 2× HB FIR | `0 Hz` | **Best for live RF** — moves LMS6002D DC/LO spurs out of band |
| **`-4m`** | `1,086.0 MHz` | `16.0 Msps` | `14 MHz` | Pre-DC + `-fs/4` + 2× HB FIR | `0 Hz` | Alternate offset if strong interference sits near `1,094–1,100 MHz` |
| **`+500k`** | `1,090.5 MHz` | `16.0 Msps` | `7 MHz` | `0 Hz` + 2× HB FIR | `+500 kHz` (DC notch on) | Narrower analog LPF; requires LMS6002D DC cal to avoid spurs near `+500 kHz` |
| **`direct8m`** | `1,090.5 MHz` | `8.0 Msps` | `7 MHz` | Bypassed (`ddc_enable=0`) | `+500 kHz` (DC notch on) | Direct 8 Msps testing / DDC bypass debug |

### Dialing In `--gain` (LMS6002D Manual Gain)
- **Valid range on bladeRF 1.0:** **`5–60 dB`** (unified manual gain across LNA + RXVGA1 + RXVGA2; values `>60` clamp to `60 dB`).
- **Passive antenna directly on RX:** Start at **`55–60 dB`** (default `60`).
- **External 1090 MHz LNA + SAW filter:** Typically **`35–48 dB`**.
- **Verify with `ctl status`:**
  - `core_noise_floor_u36`: sweet spot is **`~5,000 – 80,000`** (`<1,000` is quantization-limited).
  - `iq_ovf` (in CSV) / `sticky_rf_ovf`: should be `0` / `false`; step `--gain` down in `3–5 dB` increments if clipping occurs.
  - Quiet-sky `core_trig_rx` rate: healthy AWGN baseline is `~80–100 triggers/sec`.

---

## 3. Subcommand Reference

### 3.1 `load` — Program FPGA Bitstream & Verify IDs
Loads an `.rbf` or `.rbf.gz` bitstream into the Cyclone IV E FPGA and verifies `SHELL_ID = 0x42524631` (`"BRF1"`), `CORE_BUILD_ID = 0x41445342` (`"ADSB"`), and `128 MHz` PLL lock. Omit the path argument to load the default resolved bitstream (local build or bundled package image).

```bash
adsb-bladerf load                                               # Default local build or bundled image
adsb-bladerf load build/bladerf_x115/out/adsb_more1090x115.rbf  # Explicit .rbf or .rbf.gz path
```

### 3.2 `selftest` — Automated 5-Stage Hardware Self-Test
Runs 5 deterministic bring-up stages directly on physical silicon:
1. `fpga_ids`: optional bitstream load + `SHELL_ID` / `CORE_BUILD_ID` / PLL lock.
2. `csr_loopback`: R/W loopback across Bank `0x01` (Shell) and Bank `0x00` (Core AXI4-Lite).
3. `sigmf_hil`: Mode 2 synthetic 3-burst DF17 HIL (`0 Hz`, `+250 kHz`, `-300 kHz`) checked bit-exact (`0.0 Hz`, `0.0 ns`, `0` drops/CRC errors).
4. `raw_iq_passthrough`: Mode 0 raw IQ DMA block check (`8,192 B`).
5. `live_rf_heartbeat`: Mode 1 live RF heartbeat + noise floor check (skip without antenna via `--skip-rf`).

```bash
# Full 5-stage check (with antenna connected)
adsb-bladerf selftest --bitstream build/bladerf_x115/out/adsb_more1090x115.rbf

# Mode 2 HIL check without antenna
adsb-bladerf selftest --bitstream build/bladerf_x115/out/adsb_more1090x115.rbf --skip-rf
```

### 3.3 `rf` — Foreground Live 1090 MHz RF Receiver
Streams live decoded frames from the antenna to console, CSV/JSONL logs, and/or Mode-S Beast & AVR TCP servers, with optional simultaneous post-DDC SigMF recording.

```bash
adsb-bladerf rf \
  --lo-profile +4m \
  --gain 60 \
  --beast-listen 0.0.0.0:30005 \
  --avr-listen 0.0.0.0:30002 \
  --csv logs/live_frames.csv
```

**Options:**
- `--bitstream <path>`, `--reload-fpga`, `--no-auto-load` — Override automatic FPGA bitstream loading on startup
- `--lo-profile {+4m,-4m,+500k,direct8m}` (default `+4m`)
- `--gain <dB>` (default `60`)
- `--rf-lshift <0..4>` — 12→16-bit alignment shift (default `4`)
- `--csv <path>` — Append decoded frames to CSV (auto-writes header if new/empty)
- `--jsonl <path>` — Append JSONL frame records (`DecodedFrame.to_json_dict()`)
- `--beast-listen <[host]:port>` — Mode-S Beast binary TCP server (e.g. `0.0.0.0:30005`)
- `--beast-connect <host:port>` — Auto-reconnecting Mode-S Beast push client (e.g. `127.0.0.1:30004`)
- `--avr-listen <[host]:port>` — Mode-S AVR ASCII TCP server (`*<28-hex>;\n`)
- `--record-sigmf <prefix>` — Simultaneously record post-DDC `8.000 Msps ci16_le` IQ to `<prefix>.sigmf-{meta,data}`
- `--tap-mode {off,continuous,snapshot,on-frame}` — IQ tap mode (defaults to `continuous` when `--record-sigmf` is set)
- `--max-sigmf-mb <MiB>` — Safety cap on recorded `.sigmf-data` size (default **`128.0` MiB ≈ 4 s**; `0` = unlimited). When reached, cleanly finalizes `.sigmf-meta` and turns `IqTapMode.OFF` without interrupting live decoding.
- `--quiet` — Suppress per-frame console output.

### 3.4 `run` & `ctl` — Persistent Daemon + Live Runtime Control
`run` owns the single `libbladeRF` USB handle continuously (serving Beast/AVR + CSV/JSONL/SigMF) while exposing a JSON TCP control socket (`--ctrl-listen`, default `127.0.0.1:30099`) so `ctl` can inspect status, tune gain/LO, capture live RF snapshots, or replay SigMF files **without restarting the daemon or disconnecting `tar1090`**.

```bash
# Start persistent live RF receiver daemon
adsb-bladerf run \
  --mode rf \
  --lo-profile +4m \
  --gain 60 \
  --beast-listen 0.0.0.0:30005 \
  --ctrl-listen 127.0.0.1:30099 \
  --csv logs/live_frames.csv
```

**Live `ctl` commands** (accepts `--ctrl-addr host:port`, default `127.0.0.1:30099`):

```bash
# Query live FPGA CSRs, noise floor, trigger/frame/drop/CRC counters
adsb-bladerf ctl status

# Change LO profile or RX gain live without stopping Beast TCP / tar1090
adsb-bladerf ctl rf --lo-profile +4m --gain 55

# Capture a lossless 1.024 ms (8,192-sample, 32 KiB) post-DDC IQ snapshot + 4-panel PNG live
adsb-bladerf ctl snapshot --out logs/snap --plot logs/snap.png
# Optional: also run reference decoder on the snapshot
adsb-bladerf ctl snapshot --out logs/snap --plot logs/snap.png --run-ref

# Read or write any Bank 0x00 (Core) or Bank 0x01 (Shell) CSR live
adsb-bladerf ctl csr read 0x00 0x18
adsb-bladerf ctl csr write 0x01 0x10 32000000

# Replay a SigMF recording live through the daemon, switch to raw IQ, or stop gracefully
adsb-bladerf ctl sigmf sim/datasets/madrid_1090/ADS-B_8Msps_2026-08-27T08:36:39.sigmf-meta --disable-dc-notch
adsb-bladerf ctl raw
adsb-bladerf ctl stop
```

### 3.5 `rf-verify` — Simultaneous Live RF Capture & Reference Parity Verification
Captures simultaneous post-DDC `8.000 Msps` IQ **while the FPGA decodes live RF**, computes RF front-end health metrics, optionally saves a SigMF recording and 4-panel PNG diagnostic plot, and compares on-target FPGA decoded frames directly against `AdsbRxGoldenModel` (fixed-point), `FloatAdsbReceiver` (float64), and external `more1090` (if installed) on the **exact same sample-aligned IQ stream**.

```bash
# 3-second simultaneous capture (91.6 MiB) + SigMF + 4-panel PNG + FPGA-vs-reference report
adsb-bladerf rf-verify \
  --lo-profile +4m \
  --gain 60 \
  --tap-mode continuous \
  --seconds 3.0 \
  --max-sigmf-mb 100 \
  --record-sigmf logs/rf_verify \
  --plot logs/rf_verify.png \
  --csv logs/rf_verify.csv \
  --quiet

# Fast lossless 1.024 ms snapshot + RF health plot (works on USB 2.0 HS too)
adsb-bladerf rf-verify --tap-mode snapshot --plot logs/snap.png --no-ref
```

**Options:**
- `--bitstream <path>`, `--reload-fpga`, `--no-auto-load` — Override automatic FPGA bitstream loading on startup
- `--lo-profile`, `--gain`, `--rf-lshift` — RF preset (defaults `+4m`, `60 dB`, `4`)
- `--tap-mode {continuous,snapshot,on-frame}` (default `continuous`)
- `--seconds <float>` — Capture duration (default `2.0`)
- `--record-sigmf <prefix>` — Save persistent `.sigmf-{meta,data}` (otherwise uses a temp file during scoring)
- `--max-sigmf-mb <MiB>` — Size cap in MiB (default `128.0`; `0` = unlimited)
- `--plot <path.png>` — Save 4-panel RF diagnostic PNG (envelope + frame markers, Welch PSD, I/Q histogram, `200 µs` burst zoom)
- `--csv <path>`, `--jsonl <path>`, `--beast-listen <[host]:port>` — Optional frame outputs during capture
- `--no-ref` — Skip software reference decoders (RF stats/plot only)
- `--no-float-ref` — Skip float64 reference decoder
- `--no-more1090` — Skip external `more1090` CLI check

### 3.6 `sigmf` — Mode 2 Hardware-in-the-Loop (HIL) SigMF Replay
Streams a local `8.000 Msps` (`ci16_le` or `cf32_le`) SigMF file over USB TX into the FPGA's exact `8.000 Msps` pacer (`AdsbRxCore`), collects decoded frames over USB RX, and optionally compares against a golden JSONL or runs Python golden verification.

```bash
# Score 20 s Madrid capture against precomputed golden JSONL
adsb-bladerf sigmf sim/datasets/madrid_1090/ADS-B_8Msps_2026-08-27T08:36:39.sigmf-meta \
  --disable-dc-notch \
  --compare-jsonl sim/datasets/madrid_1090/madrid_cuckoo_v1.jsonl \
  --quiet

# Full-duplex HIL + simultaneous IQ tap loopback verification
adsb-bladerf sigmf sim/datasets/madrid_1090/ADS-B_8Msps_2026-08-27T08:36:39.sigmf-meta \
  --disable-dc-notch --max-seconds 1.0 --tap-mode continuous --record-sigmf /tmp/hil_tap --quiet

# Continuous loop replay feeding readsb / tar1090 on :30005
adsb-bladerf sigmf sim/datasets/madrid_1090/ADS-B_8Msps_2026-08-27T08:36:39.sigmf-meta \
  --disable-dc-notch --beast-listen 0.0.0.0:30005 --wait-beast --loop --quiet
```

**Options:**
- `meta` — Path to `.sigmf-meta` file
- `--bitstream <path>`, `--reload-fpga`, `--no-auto-load` — Override automatic FPGA bitstream loading on startup
- `--sigmf-lshift <0..4>` (default `0`), `--pace-div <N>` (default `16` = `128 MHz / 16 = 8.000 Msps`), `--lo-offset-hz <Hz>` (default `0.0`)
- `--disable-dc-notch` — Disable `±2`-bin DC notch (matches 1090.0 MHz clean captures such as Madrid)
- `--max-seconds <float>` — Limit replay duration
- `--compare-jsonl <path>` — Score against precomputed golden JSONL
- `--verify-golden` — Run Python `AdsbRxGoldenModel` directly on the input SigMF
- `--loop`, `--wait-beast` — Loop continuously / wait for Beast TCP client before starting
- `--tap-mode`, `--record-sigmf`, `--csv`, `--jsonl`, `--beast-listen`, `--beast-connect`, `--avr-listen`, `--quiet`

### 3.7 `csr` — One-Shot Direct CSR Inspection
Reads/writes FPGA registers directly over the `expansion_gpio` CSR mailbox (use `ctl csr` instead if `adsb-bladerf run` is already running).

```bash
adsb-bladerf csr dump
adsb-bladerf csr read 0x01 0x00     # Shell ID (0x42524631 = "BRF1")
adsb-bladerf csr read 0x00 0x7c     # Core BUILD_ID (0x41445342 = "ADSB")
adsb-bladerf csr write 0x01 0x10 32000000
```

---

## 4. Live ADS-B Map (`docker/run_tar1090.sh`)

Launches Dockerized `readsb` + `tar1090` bound on `0.0.0.0:8080` (accessible on `http://localhost:8080` and LAN IPs) reading Mode-S Beast binary frames from `host.docker.internal:30005`:

```bash
# Default: live RF centered on receiver coordinates (57.0086, 9.9350, zoom 8, bound to 0.0.0.0:8080)
./docker/run_tar1090.sh start

# Global CPR mode (no site pin / no --max-range filter)
ADSB_LAT="" ADSB_LON="" TAR1090_ZOOM=5 ./docker/run_tar1090.sh start

# Madrid LEMD coordinates (for Madrid SigMF HIL replay)
ADSB_LAT=40.4722 ADSB_LON=-3.5608 TAR1090_ZOOM=9 ./docker/run_tar1090.sh start

# Logs / Stop
./docker/run_tar1090.sh logs
./docker/run_tar1090.sh stop
```

Environment overrides: `TAR1090_BIND` (default `0.0.0.0`), `TAR1090_PORT` (default `8080`), `BEAST_PORT` (default `30005`), `ADSB_LAT` (default `57.0086`), `ADSB_LON` (default `9.9350`), `TAR1090_ZOOM` (default `8`), `TAR1090_CONTAINER` (default `adsb-tar1090`).

---

## 5. Output Data Formats

### CSV Columns (`--csv`)
```text
utc_iso,unix_s,seq,df,icao,err_bits,icao_hit,shift_ambig,iq_ovf,trig_ovf,cn0_dbhz,freq_hz,toa_s,toa_samples,payload
```
- `utc_iso` / `unix_s`: Host UTC wall-clock timestamp when received.
- `toa_s` / `toa_samples`: Sub-sample FPGA TOA (`UQ48.16 / 65536`) relative to `shell_sample_cnt = 0`.
- `cn0_dbhz`: Coherent carrier-to-noise density estimate (`Q8.8` dB-Hz).
- `freq_hz`: Carrier frequency offset from nominal `1,090.0 MHz` (`Q1.31` cycles/sample × `8 MHz`).
- `payload`: 28-character lowercase hex 112-bit Extended Squitter payload.

**Coverage Plot from CSV Logs (`host/bladerf_adsb/plot_coverage.py`):**
```bash
python -m host.bladerf_adsb.plot_coverage logs/*.csv --out logs/rf_adsb_all_range_alt.png
# Optional overrides: --rx-lat 57.0086 --rx-lon 9.9350 --sector-deg 1
```

### SigMF Recordings (`--record-sigmf <prefix>`)
- Writes compliant `<prefix>.sigmf-data` (`ci16_le`, `8.000 Msps` post-DDC Q1.15) and `<prefix>.sigmf-meta` including `adsb:first_sample_cnt`, `adsb:lo_profile`, `adsb:gain_db`, `adsb:tap_mode`, `adsb:capped`, and automatic `annotations` if any USB sample gap occurs.
- Default `--max-sigmf-mb 128` caps recordings at `128 MiB` (`~4.0 s`) to prevent runaway disk usage during long live runs (`--max-sigmf-mb 0` disables the cap).
