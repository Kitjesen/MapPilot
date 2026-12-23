#!/usr/bin/env bash
# Start the native Livox SDK2 -> Zenoh publisher.
#
# The important bit is that this script generates a field config before SDK2
# starts. Never point production at the vendor sample JSON: the host IP is
# robot-specific and must match the active LiDAR NIC.

set -euo pipefail

source /opt/lingtu/config/thunder-runtime-env.sh
if [ -r /run/lingtu/session.env ]; then
    set -a
    # shellcheck disable=SC1091
    source /run/lingtu/session.env
    set +a
fi

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_LIVOX_BIN:=${LINGTU_REPO}/bin/livox_sdk2_stream}"
: "${LINGTU_LIVOX_CONFIG_DIR:=/opt/lingtu/config/livox}"
: "${LINGTU_CONFIG_PATH:?LINGTU_CONFIG_PATH is required from the Product session}"
: "${LINGTU_LIVOX_NET_IFACE:?LINGTU_LIVOX_NET_IFACE is required from the Product session}"
: "${LINGTU_LIVOX_HOST_IP:?LINGTU_LIVOX_HOST_IP is required from the Product session}"
: "${LINGTU_LIVOX_LIDAR_IP:?LINGTU_LIVOX_LIDAR_IP is required from the Product session}"
: "${LINGTU_LIVOX_LIDAR_FRAME:?required from the Product session}"
: "${LINGTU_LIVOX_IMU_FRAME:?required from the Product session}"
: "${LINGTU_LIVOX_SCAN_HZ:?required from the Product session}"
: "${LINGTU_LIVOX_IMU_HZ:?required from the Product session}"
: "${LINGTU_DDS_DOMAIN_ID:=0}"
: "${LINGTU_LIDAR_AUTO_DETECT:=1}"
: "${LINGTU_LIDAR_REQUIRED:=0}"
: "${LINGTU_LIDAR_DISABLED_MARKER:=/run/lingtu/lidar_disabled}"
: "${LINGTU_LIDAR_DISABLE_FLAG:=/etc/doso/features/lidar.disabled}"

disable_lidar_cleanly() {
    local reason="$1"
    echo "LingTu LiDAR disabled by default (${reason}); exiting cleanly without crash-loop." >&2
    mkdir -p "$(dirname "${LINGTU_LIDAR_DISABLED_MARKER}")" 2>/dev/null || true
    printf 'disabled=1\nreason=%s\n' "${reason}" > "${LINGTU_LIDAR_DISABLED_MARKER}" 2>/dev/null || true
    exit 0
}

if [ -f "${LINGTU_LIDAR_DISABLE_FLAG}" ] && [ "${LINGTU_LIDAR_REQUIRED}" != "1" ]; then
    disable_lidar_cleanly "feature_flag:${LINGTU_LIDAR_DISABLE_FLAG}"
fi

# Auto-detect physical LiDAR link/device at boot; if absent and not explicitly required, default off.
if [ "${LINGTU_LIDAR_AUTO_DETECT}" = "1" ] && [ "${LINGTU_LIDAR_REQUIRED}" != "1" ]; then
    rm -f "${LINGTU_LIDAR_DISABLED_MARKER}" 2>/dev/null || true
    detect_wait_s="${LINGTU_NET_WAIT_TIMEOUT_S:-8}"
    detect_deadline=$(( SECONDS + detect_wait_s ))
    iface_ready=0
    while [ "${SECONDS}" -lt "${detect_deadline}" ]; do
        if [ -d "/sys/class/net/${LINGTU_LIVOX_NET_IFACE}" ]; then
            carrier="$(cat "/sys/class/net/${LINGTU_LIVOX_NET_IFACE}/carrier" 2>/dev/null || echo 0)"
            if [ "${carrier}" = "1" ] && command -v ip >/dev/null 2>&1 && \
               ip -o -4 addr show dev "${LINGTU_LIVOX_NET_IFACE}" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -Fxq "${LINGTU_LIVOX_HOST_IP}"; then
                iface_ready=1
                break
            fi
        fi
        sleep 0.5
    done
    if [ "${iface_ready}" != "1" ]; then
        disable_lidar_cleanly "no_carrier_or_iface:${LINGTU_LIVOX_NET_IFACE}"
    fi
    if command -v ping >/dev/null 2>&1; then
        lidar_alive=0
        for _ in 1 2 3; do
            if ping -c 1 -W 1 -I "${LINGTU_LIVOX_NET_IFACE}" "${LINGTU_LIVOX_LIDAR_IP}" >/dev/null 2>&1; then
                lidar_alive=1
                break
            fi
            sleep 0.3
        done
        if [ "${lidar_alive}" != "1" ] && command -v ip >/dev/null 2>&1; then
            if ip neigh show dev "${LINGTU_LIVOX_NET_IFACE}" to "${LINGTU_LIVOX_LIDAR_IP}" 2>/dev/null | grep -Eq 'REACHABLE|DELAY|STALE'; then
                lidar_alive=1
            fi
        fi
        if [ "${lidar_alive}" != "1" ]; then
            disable_lidar_cleanly "lidar_unreachable:${LINGTU_LIVOX_LIDAR_IP}"
        fi
    fi
fi

if [ ! -x "${LINGTU_LIVOX_BIN}" ]; then
    echo "ERROR: native Livox DDS publisher is missing or not executable: ${LINGTU_LIVOX_BIN}" >&2
    echo "Build it with: LINGTU_LIVOX_SDK2_STREAM_BUILD_DDS=ON bash scripts/build/build_livox_sdk2_stream.sh" >&2
    exit 2
fi

if [ -z "${LINGTU_LIVOX_CONFIG:-}" ]; then
    : "${LINGTU_LIVOX_CONFIG_JSON:?required from the Product session}"
    mkdir -p "${LINGTU_LIVOX_CONFIG_DIR}"
    LINGTU_LIVOX_CONFIG="$(
        "${LINGTU_PYTHON}" - <<'PY'
import os

from runtime.utils.livox_config import ensure_mid360_config_file

print(ensure_mid360_config_file(None, os.environ["LINGTU_LIVOX_CONFIG_DIR"]))
PY
    )"
    export LINGTU_LIVOX_CONFIG
fi

if [ ! -f "${LINGTU_LIVOX_CONFIG}" ]; then
    echo "ERROR: generated Livox config is missing: ${LINGTU_LIVOX_CONFIG}" >&2
    exit 2
fi

echo "LingTu Livox DDS config: ${LINGTU_LIVOX_CONFIG}"
echo "LingTu Livox host IP: ${LINGTU_LIVOX_HOST_IP:-from robot_config.yaml}"
echo "LingTu Livox scan Hz: ${LINGTU_LIVOX_SCAN_HZ}"
echo "LingTu Livox IMU Hz: ${LINGTU_LIVOX_IMU_HZ} (0 means SDK rate)"

# Wait briefly for cold-boot Ethernet PHY/static IP bring-up when LINGTU_LIDAR_REQUIRED=1.
if [ "${LINGTU_LIDAR_REQUIRED}" = "1" ] && command -v ip >/dev/null 2>&1; then
    net_wait_s="${LINGTU_NET_WAIT_TIMEOUT_S:-15}"
    net_deadline=$(( SECONDS + net_wait_s ))
    while [ "${SECONDS}" -lt "${net_deadline}" ]; do
        if [ -d "/sys/class/net/${LINGTU_LIVOX_NET_IFACE}" ] && \
           ip -o -4 addr show dev "${LINGTU_LIVOX_NET_IFACE}" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -Fxq "${LINGTU_LIVOX_HOST_IP}"; then
            break
        fi
        sleep 0.5
    done
fi

args=(
    --dds \
    --domain-id "${LINGTU_DDS_DOMAIN_ID}" \
    --publish-freq "${LINGTU_LIVOX_SCAN_HZ}" \
    --imu-publish-freq "${LINGTU_LIVOX_IMU_HZ}" \
    --lidar-frame "${LINGTU_LIVOX_LIDAR_FRAME}" \
    --imu-frame "${LINGTU_LIVOX_IMU_FRAME}"
)

exec "${LINGTU_LIVOX_BIN}" "${args[@]}" "${LINGTU_LIVOX_CONFIG}"
