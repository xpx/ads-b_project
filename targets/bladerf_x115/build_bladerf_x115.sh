#!/usr/bin/env bash
# Automated end-to-end build script for Nuand bladeRF 1.0 x115 (EP4CE115F23C8)
# High-Sensitivity Coherent ADS-B Receiver (revision: adsb_more1090).
#
# Usage:
#   ./targets/bladerf_x115/build_bladerf_x115.sh --docker
#   ./targets/bladerf_x115/build_bladerf_x115.sh --docker --flow synth
#   ./targets/bladerf_x115/build_bladerf_x115.sh --bladerf-repo /path/to/bladeRF --seed 1
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

USE_DOCKER=0
FLOW="full"
SEED="1"
NIOS_REV="Tiny"
KEEP_WORK=0
REGEN_RTL=0
BLADERF_REPO="${REPO_ROOT}/build/bladerf_x115/bladeRF"
BLADERF_URL="https://github.com/Nuand/bladeRF.git"
RTL_DIR="${REPO_ROOT}/build/bladerf_x115/rtl"
OUT_DIR="${REPO_ROOT}/build/bladerf_x115/out"

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --docker               Run RTL generation via docker/run.sh and Quartus via docker/run_quartus.sh
  --flow <gen|synth|full> Quartus build flow (default: full)
  --seed <N>             Quartus Fitter seed (default: 1)
  --nios <Tiny|Fast>     Nios II Gen 2 core variant (default: Tiny for Lite Edition)
  --keep-work            Keep Quartus work directory for incremental builds (-k)
  --regen-rtl            Force regenerating AdsbRxCore.v + .hex ROMs via SpinalHDL
  --bladerf-repo <path>  Path to Nuand/bladeRF checkout (default: build/bladerf_x115/bladeRF)
  -h, --help             Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --docker)       USE_DOCKER=1; shift ;;
        --flow)         FLOW="$2"; shift 2 ;;
        --seed)         SEED="$2"; shift 2 ;;
        --nios)         NIOS_REV="$2"; shift 2 ;;
        --keep-work)    KEEP_WORK=1; shift ;;
        --regen-rtl)    REGEN_RTL=1; shift ;;
        --bladerf-repo) BLADERF_REPO="$2"; shift 2 ;;
        -h|--help)      usage; exit 0 ;;
        *)              echo "ERROR: Unknown option: $1" >&2; usage; exit 1 ;;
    esac
done

mkdir -p "${RTL_DIR}" "${OUT_DIR}"

# =============================================================================
# 1. Generate (or reuse) deterministic AdsbRxCore.v + .hex ROMs + blackboxes
# =============================================================================
REQUIRED_RTL=(
    "AdsbRxCore.v"
    "cuckoo_rom_bank.v"
    "rom_sdp_hex.v"
    "rom_tdp_hex.v"
    "cuckoo_t0.hex"
    "cuckoo_t1.hex"
    "pretwiddle_qwave.hex"
    "nco_qwave.hex"
    "parabolic_bias_lut.hex"
)

NEED_RTL="${REGEN_RTL}"
if [[ "${REGEN_RTL}" -eq 0 && -f "${REPO_ROOT}/rtl/generated/AdsbRxCore.v" ]]; then
    # Always sync from rtl/generated/ when present so updated core RTL is never stale
    NEED_RTL=1
fi
for f in "${REQUIRED_RTL[@]}"; do
    if [[ ! -f "${RTL_DIR}/${f}" ]]; then
        NEED_RTL=1
        break
    fi
done

if [[ "${NEED_RTL}" -eq 1 ]]; then
    if [[ "${REGEN_RTL}" -eq 0 && -f "${REPO_ROOT}/rtl/generated/AdsbRxCore.v" ]]; then
        echo "==> Copying verified AdsbRxCore RTL from rtl/generated/..."
        cp -f "${REPO_ROOT}/rtl/generated/"*.v "${REPO_ROOT}/rtl/generated/"*.hex "${RTL_DIR}/" 2>/dev/null || true
    elif [[ "${REGEN_RTL}" -eq 0 && -f "${REPO_ROOT}/build/adsb_core_rtl.tar.gz" ]]; then
        echo "==> Unpacking verified AdsbRxCore RTL bundle from build/adsb_core_rtl.tar.gz..."
        tar -xzf "${REPO_ROOT}/build/adsb_core_rtl.tar.gz" -C "${RTL_DIR}"
        # Flatten if extracted into a nested directory
        for f in "${REQUIRED_RTL[@]}"; do
            if [[ ! -f "${RTL_DIR}/${f}" ]]; then
                FOUND="$(find "${RTL_DIR}" -name "${f}" -type f | head -n 1 || true)"
                if [[ -n "${FOUND}" ]]; then
                    cp -f "${FOUND}" "${RTL_DIR}/${f}"
                fi
            fi
        done
    fi
fi

# Re-check whether SpinalHDL regeneration is still needed
STILL_MISSING=0
for f in "${REQUIRED_RTL[@]}"; do
    if [[ ! -f "${RTL_DIR}/${f}" ]]; then
        STILL_MISSING=1
        break
    fi
done

if [[ "${REGEN_RTL}" -eq 1 || "${STILL_MISSING}" -eq 1 ]]; then
    echo "==> Generating fresh AdsbRxCore.v + .hex ROMs via SpinalHDL (./millw)..."
    if [[ "${USE_DOCKER}" -eq 1 ]]; then
        "${REPO_ROOT}/docker/run.sh" bash -c \
            "cd /work/hw/spinal && ./millw --no-server adsb.runMain adsb.core.AdsbRxCoreGen --out-dir /work/build/bladerf_x115/rtl --ring-depth 16384 --trig-fifo-depth 64 --icao-cache-sets 512 --frame-fifo-depth 32 --build-id 41445342 --rom-dir ."
    else
        (cd "${REPO_ROOT}/hw/spinal" && ./millw --no-server adsb.runMain adsb.core.AdsbRxCoreGen \
            --out-dir "${RTL_DIR}" \
            --ring-depth 16384 \
            --trig-fifo-depth 64 \
            --icao-cache-sets 512 \
            --frame-fifo-depth 32 \
            --build-id 41445342 \
            --rom-dir ".")
    fi
    cp -f "${REPO_ROOT}/hw/spinal/dsp/verilog/"*.v "${RTL_DIR}/"
fi

for f in "${REQUIRED_RTL[@]}"; do
    if [[ ! -f "${RTL_DIR}/${f}" ]]; then
        echo "ERROR: Required RTL artifact missing: ${RTL_DIR}/${f}" >&2
        exit 1
    fi
done

# =============================================================================
# 2. Ensure Nuand/bladeRF BSP repository exists
# =============================================================================
if [[ ! -d "${BLADERF_REPO}/hdl/quartus" ]]; then
    echo "==> Cloning Nuand/bladeRF into ${BLADERF_REPO}..."
    mkdir -p "$(dirname "${BLADERF_REPO}")"
    git clone --depth 1 "${BLADERF_URL}" "${BLADERF_REPO}"
fi

# =============================================================================
# 3. Install adsb_more1090 revision into Nuand/bladeRF platform tree
# =============================================================================
PLAT_DIR="${BLADERF_REPO}/hdl/fpga/platforms/bladerf"
REV_DIR="${PLAT_DIR}/adsb_more1090"
mkdir -p "${REV_DIR}"

echo "==> Installing adsb_more1090 revision files into ${REV_DIR}..."
# Core RTL + .hex ROMs
for f in "${REQUIRED_RTL[@]}"; do
    cp -f "${RTL_DIR}/${f}" "${REV_DIR}/${f}"
done
# Portable bladeRF x115 Verilog shell
cp -f "${SCRIPT_DIR}/rtl/"*.v "${REV_DIR}/"
# Quartus top-level VHDL, PLL, SDC, QSF overrides
cp -f "${SCRIPT_DIR}/quartus/adsb_pll.vhd"             "${REV_DIR}/adsb_pll.vhd"
cp -f "${SCRIPT_DIR}/quartus/bladerf-adsb_more1090.vhd" "${REV_DIR}/bladerf-adsb_more1090.vhd"
cp -f "${SCRIPT_DIR}/quartus/bladerf_adsb_more1090.sdc" "${REV_DIR}/bladerf_adsb_more1090.sdc"
cp -f "${SCRIPT_DIR}/quartus/adsb_more1090_qsf.tcl"     "${REV_DIR}/adsb_more1090_qsf.tcl"
# Revision QIP file expected by Nuand's bladerf.tcl
cp -f "${SCRIPT_DIR}/quartus/adsb_more1090.qip"         "${PLAT_DIR}/bladerf-adsb_more1090.qip"

# Register adsb_more1090 in platform.conf and bladerf.tcl (idempotent)
PLAT_CONF="${PLAT_DIR}/build/platform.conf"
if ! grep -q '"adsb_more1090"' "${PLAT_CONF}"; then
    sed -i 's/PLATFORM_REVISIONS=(/PLATFORM_REVISIONS=("adsb_more1090" /' "${PLAT_CONF}"
fi

BLADERF_TCL="${PLAT_DIR}/build/bladerf.tcl"
if ! grep -q 'make_revision adsb_more1090' "${BLADERF_TCL}"; then
    sed -i 's/make_revision adsb/make_revision adsb\n\n# Create high-sensitivity coherent ADS-B receiver\nmake_revision adsb_more1090\nsource [file normalize $opts(platdir)\/adsb_more1090\/adsb_more1090_qsf.tcl]/' "${BLADERF_TCL}"
elif ! grep -q 'adsb_more1090_qsf.tcl' "${BLADERF_TCL}"; then
    sed -i 's/make_revision adsb_more1090/make_revision adsb_more1090\nsource [file normalize $opts(platdir)\/adsb_more1090\/adsb_more1090_qsf.tcl]/' "${BLADERF_TCL}"
fi

# Guard irrelevant offline submodule update in build_bladerf.sh (no-OS is bladeRF-micro only)
BUILD_SH="${BLADERF_REPO}/hdl/quartus/build_bladerf.sh"
if grep -q '^if \[ -f \.gitmodules \]; then$' "${BUILD_SH}"; then
    sed -i 's/^if \[ -f \.gitmodules \]; then$/if [ -f .gitmodules ] \&\& [ "${BLADERF_SKIP_SUBMODULES:-0}" != "1" ]; then/' "${BUILD_SH}"
fi

# =============================================================================
# 4. Run Quartus Prime Lite + Nios II EDS build
# =============================================================================
REL_BLADERF_QUARTUS="$(realpath --relative-to="${REPO_ROOT}" "${BLADERF_REPO}/hdl/quartus")"
KEEP_FLAG=""
if [[ "${KEEP_WORK}" -eq 1 ]]; then
    KEEP_FLAG="-k"
fi

BUILD_CMD="cd /work/${REL_BLADERF_QUARTUS} && BLADERF_SKIP_SUBMODULES=1 ./build_bladerf.sh ${KEEP_FLAG} -b bladeRF -r adsb_more1090 -s 115 -n ${NIOS_REV} -l ${FLOW} -S ${SEED} -D"

echo "==> Running Quartus build (flow=${FLOW}, seed=${SEED}, nios=${NIOS_REV})..."
if [[ "${USE_DOCKER}" -eq 1 ]]; then
    "${REPO_ROOT}/docker/run_quartus.sh" bash -c "${BUILD_CMD}"
else
    (cd "${BLADERF_REPO}/hdl/quartus" && BLADERF_SKIP_SUBMODULES=1 ./build_bladerf.sh ${KEEP_FLAG} -b bladeRF -r adsb_more1090 -s 115 -n "${NIOS_REV}" -l "${FLOW}" -S "${SEED}" -D)
fi

# =============================================================================
# 5. Copy bitstream and Quartus reports into build/bladerf_x115/out/
# =============================================================================
WORK_OUT="${BLADERF_REPO}/hdl/quartus/work/bladerf-115-adsb_more1090/output_files"
FINAL_DIR="${BLADERF_REPO}/hdl/quartus/adsb_more1090x115"

if [[ -d "${FINAL_DIR}" ]]; then
    cp -f "${FINAL_DIR}/"* "${OUT_DIR}/"
elif [[ -d "${WORK_OUT}" ]]; then
    cp -f "${WORK_OUT}/"* "${OUT_DIR}/"
fi

echo "==> Build outputs collected in ${OUT_DIR}:"
ls -lh "${OUT_DIR}"
