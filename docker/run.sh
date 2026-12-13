#!/usr/bin/env bash
# Local runner for the pinned ADS-B FPGA toolchain container (Docker or Podman).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IMAGE_NAME="${ADSB_CI_IMAGE:-adsb-fpga-ci:local}"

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
    echo "+ ${ENGINE} build -t ${IMAGE_NAME} -f docker/Dockerfile ." >&2
    "${ENGINE}" build -t "${IMAGE_NAME}" -f "${REPO_ROOT}/docker/Dockerfile" "${REPO_ROOT}"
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

if [[ $# -eq 0 ]]; then
    set -- bash
fi

exec "${ENGINE}" run --rm \
    "${TTY_FLAGS[@]}" \
    "${USER_FLAGS[@]}" \
    -v "${REPO_ROOT}:/work" \
    -w /work \
    -e HOME=/tmp \
    -e COURSIER_CACHE=/opt/cache/coursier \
    -e XDG_CACHE_HOME=/opt/cache \
    -e PYTHONPATH=/work \
    "${IMAGE_NAME}" \
    "$@"
