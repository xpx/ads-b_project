#!/usr/bin/env bash
# Runner for the local Quartus Prime Lite + Nios II EDS container (Docker / Podman).
#
# Usage:
#   ./docker/run_quartus.sh --build          # Build image from installers in ./tools/
#   ./docker/run_quartus.sh quartus_sh -v    # Run command inside Nios II environment
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
TOOLS_DIR="${QUARTUS_TOOLS_DIR:-${REPO_ROOT}/tools}"
IMAGE_NAME="${ADSB_QUARTUS_IMAGE:-adsb-quartus-lite:22.1std}"

if [[ -n "${CONTAINER_ENGINE:-}" ]]; then
    ENGINE="${CONTAINER_ENGINE}"
elif command -v docker >/dev/null 2>&1; then
    ENGINE="docker"
elif command -v podman >/dev/null 2>&1; then
    ENGINE="podman"
else
    echo "ERROR: Neither 'docker' nor 'podman' was found in PATH." >&2
    exit 1
fi

build_image() {
    if [[ ! -d "${TOOLS_DIR}" ]]; then
        echo "ERROR: Quartus installer directory not found: ${TOOLS_DIR}" >&2
        echo "Place Quartus-lite-*-linux.tar (or QuartusLiteSetup-*-linux.run + cyclone-*.qdz) in ${TOOLS_DIR}" >&2
        exit 1
    fi
    echo "+ DOCKER_BUILDKIT=1 ${ENGINE} build --build-context tools=${TOOLS_DIR} -t ${IMAGE_NAME} -f docker/Dockerfile.quartus docker" >&2
    DOCKER_BUILDKIT=1 "${ENGINE}" build \
        --build-context "tools=${TOOLS_DIR}" \
        -t "${IMAGE_NAME}" \
        -f "${REPO_ROOT}/docker/Dockerfile.quartus" \
        "${REPO_ROOT}/docker"
}

if [[ "${1:-}" == "--build" ]]; then
    shift
    build_image
    if [[ $# -eq 0 ]]; then
        exit 0
    fi
elif ! "${ENGINE}" image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "Image '${IMAGE_NAME}' not found locally; building..." >&2
    build_image
fi

TTY_FLAGS=()
if [[ -t 0 && -t 1 ]]; then
    TTY_FLAGS=(-it)
fi

USER_FLAGS=()
if [[ "${ENGINE}" == "podman" ]]; then
    USER_FLAGS=(--userns=keep-id)
else
    USER_FLAGS=(--user "$(id -u):$(id -g)")
fi

LIC_FLAGS=()
if [[ -n "${LM_LICENSE_FILE:-}" ]]; then
    LIC_FLAGS=(-e "LM_LICENSE_FILE=${LM_LICENSE_FILE}")
fi

if [[ $# -eq 0 ]]; then
    set -- bash
fi

exec "${ENGINE}" run --rm \
    "${TTY_FLAGS[@]}" \
    "${USER_FLAGS[@]}" \
    "${LIC_FLAGS[@]}" \
    -v "${REPO_ROOT}:/work" \
    -w /work \
    -e HOME=/tmp \
    "${IMAGE_NAME}" \
    /opt/quartus_current/nios2eds/nios2_command_shell.sh "$@"
