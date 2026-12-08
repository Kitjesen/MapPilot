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

# Wait briefly for cold-boot Ethernet PHY/static IP bring-up before starting Livox SDK2.
if command -v ip >/dev/null 2>&1; then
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
