#!/usr/bin/env bash
# Launch Dockerized readsb + tar1090 live ADS-B map fed by adsb-bladerf Beast TCP (:30005).
#
# Usage:
#   ./docker/run_tar1090.sh start   # Start tar1090 at http://0.0.0.0:8080 (default)
#   ./docker/run_tar1090.sh stop    # Stop and remove container
#   ./docker/run_tar1090.sh logs    # Tail container logs
#
# Environment overrides:
#   TAR1090_BIND=0.0.0.0  TAR1090_PORT=8080  BEAST_PORT=30005  ADSB_LAT=57.0086  ADSB_LON=9.9350  TAR1090_ZOOM=8
set -euo pipefail

CMD="${1:-start}"
CONTAINER_NAME="${TAR1090_CONTAINER:-adsb-tar1090}"
IMAGE="${TAR1090_IMAGE:-ghcr.io/sdr-enthusiasts/docker-tar1090:latest}"
BIND_HOST="${TAR1090_BIND:-0.0.0.0}"
HTTP_PORT="${TAR1090_PORT:-8080}"
BEAST_PORT="${BEAST_PORT:-30005}"
ADSB_LAT="${ADSB_LAT-57.0086}"
ADSB_LON="${ADSB_LON-9.9350}"
TAR1090_ZOOM="${TAR1090_ZOOM:-8}"

if command -v docker >/dev/null 2>&1; then
    ENGINE="docker"
elif command -v podman >/dev/null 2>&1; then
    ENGINE="podman"
else
    echo "ERROR: Neither docker nor podman found on PATH." >&2
    exit 1
fi

case "${CMD}" in
    stop)
        "${ENGINE}" rm -f "${CONTAINER_NAME}" 2>/dev/null || true
        echo "Stopped ${CONTAINER_NAME}."
        ;;
    logs)
        exec "${ENGINE}" logs -f "${CONTAINER_NAME}"
        ;;
    start)
        "${ENGINE}" rm -f "${CONTAINER_NAME}" 2>/dev/null || true
        GEO_ARGS=()
        if [[ -n "${ADSB_LAT}" && -n "${ADSB_LON}" ]]; then
            GEO_ARGS+=(
                -e "LAT=${ADSB_LAT}"
                -e "LONG=${ADSB_LON}"
                -e "TAR1090_DEFAULTCENTERLAT=${ADSB_LAT}"
                -e "TAR1090_DEFAULTCENTERLON=${ADSB_LON}"
                -e "TAR1090_DEFAULTZOOM=${TAR1090_ZOOM}"
                -e TAR1090_SITESHOW=true
                -e "READSB_EXTRA_ARGS=--net-beast-reduce-interval=0.25 --max-range=450"
            )
        else
            GEO_ARGS+=(
                -e "TAR1090_DEFAULTZOOM=${TAR1090_ZOOM}"
                -e TAR1090_SITESHOW=false
                -e "READSB_EXTRA_ARGS=--net-beast-reduce-interval=0.25"
            )
        fi
        "${ENGINE}" run -d \
            --name "${CONTAINER_NAME}" \
            --restart unless-stopped \
            -p "${BIND_HOST}:${HTTP_PORT}:80" \
            --add-host=host.docker.internal:host-gateway \
            -e TZ=UTC \
            -e BEASTHOST=host.docker.internal \
            -e "BEASTPORT=${BEAST_PORT}" \
            "${GEO_ARGS[@]}" \
            -e "TAR1090_PAGETITLE=bladeRF x115 FPGA ADS-B Receiver (more1090-class)" \
            -e TAR1090_ENABLE_AC_DB=true \
            -e UPDATE_TAR1090=false \
            --tmpfs /run:exec,size=64M \
            --tmpfs /var/log \
            "${IMAGE}"
        echo "Started ${CONTAINER_NAME} -> http://${BIND_HOST}:${HTTP_PORT} (reading Beast TCP from host:${BEAST_PORT})"
        ;;
    *)
        echo "Usage: $(basename "$0") [start|stop|logs]" >&2
        exit 1
        ;;
esac
