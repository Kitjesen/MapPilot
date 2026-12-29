#!/usr/bin/env bash
# Start the native WTRTK-980 serial -> Zenoh GNSS publisher.

set -euo pipefail

source /opt/lingtu/config/thunder-runtime-env.sh

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_GNSS_DDS_BIN:=${LINGTU_REPO}/bin/lingtu_gnss_dds}"
: "${LINGTU_GNSS_DEVICE:=/dev/wtrtk980}"
: "${LINGTU_GNSS_BAUD:=115200}"
: "${LINGTU_GNSS_TIMEOUT_MS:=1000}"
: "${LINGTU_GNSS_FRAME_ID:=gnss_antenna}"
: "${LINGTU_GNSS_MAP_FRAME_ID:=map}"
: "${LINGTU_GNSS_STATUS_FILE:=/dev/shm/lingtu/gnss_status.json}"
: "${LINGTU_GNSS_FIX_TOPIC:=rt/gnss/fix}"
: "${LINGTU_GNSS_HEADING_TOPIC:=rt/gnss/heading}"
: "${LINGTU_GNSS_STATUS_TOPIC:=rt/gnss/status}"
: "${LINGTU_GNSS_ODOM_TOPIC:=rt/gnss/odom}"
: "${LINGTU_GNSS_PUBLISH_ODOM:=0}"
: "${LINGTU_GNSS_BASELINE_YAW_OFFSET_DEG:=0}"
: "${LINGTU_GNSS_TIME_OFFSET_S:=0}"
: "${LINGTU_GNSS_INIT_UM982:=0}"
: "${LINGTU_NTRIP_PORT:=2101}"
: "${LINGTU_NTRIP_GGA_INTERVAL_S:=5}"
: "${LINGTU_DDS_DOMAIN_ID:=0}"

if [ ! -x "${LINGTU_GNSS_DDS_BIN}" ]; then
    echo "ERROR: native GNSS DDS publisher is missing or not executable: ${LINGTU_GNSS_DDS_BIN}" >&2
    echo "Build it with: bash scripts/build/build_gnss_dds.sh" >&2
    exit 2
fi

args=(
    --device "${LINGTU_GNSS_DEVICE}"
    --baud "${LINGTU_GNSS_BAUD}"
    --timeout-ms "${LINGTU_GNSS_TIMEOUT_MS}"
    --domain-id "${LINGTU_DDS_DOMAIN_ID}"
    --frame-id "${LINGTU_GNSS_FRAME_ID}"
    --map-frame-id "${LINGTU_GNSS_MAP_FRAME_ID}"
    --status-file "${LINGTU_GNSS_STATUS_FILE}"
    --fix-topic "${LINGTU_GNSS_FIX_TOPIC}"
    --heading-topic "${LINGTU_GNSS_HEADING_TOPIC}"
    --status-topic "${LINGTU_GNSS_STATUS_TOPIC}"
    --odom-topic "${LINGTU_GNSS_ODOM_TOPIC}"
    --publish-odom "${LINGTU_GNSS_PUBLISH_ODOM}"
    --baseline-yaw-offset-deg "${LINGTU_GNSS_BASELINE_YAW_OFFSET_DEG}"
    --time-offset-s "${LINGTU_GNSS_TIME_OFFSET_S}"
)

if [ "${LINGTU_GNSS_INIT_UM982}" = "1" ] || [ "${LINGTU_GNSS_INIT_UM982}" = "true" ]; then
    args+=(--init-um982 1)
fi

if [ -n "${LINGTU_GNSS_ORIGIN_LAT:-}" ] && [ -n "${LINGTU_GNSS_ORIGIN_LON:-}" ]; then
    args+=(--origin-lat "${LINGTU_GNSS_ORIGIN_LAT}")
    args+=(--origin-lon "${LINGTU_GNSS_ORIGIN_LON}")
    args+=(--origin-alt "${LINGTU_GNSS_ORIGIN_ALT:-0}")
fi

if [ -n "${LINGTU_NTRIP_HOST:-}" ] && [ -n "${LINGTU_NTRIP_MOUNT:-}" ]; then
    args+=(--ntrip-host "${LINGTU_NTRIP_HOST}")
    args+=(--ntrip-port "${LINGTU_NTRIP_PORT}")
    args+=(--ntrip-mount "${LINGTU_NTRIP_MOUNT}")
    args+=(--ntrip-gga-interval-s "${LINGTU_NTRIP_GGA_INTERVAL_S}")
    if [ -n "${LINGTU_NTRIP_USER:-}" ]; then
        args+=(--ntrip-user "${LINGTU_NTRIP_USER}")
    fi
    if [ -n "${LINGTU_NTRIP_PASSWORD:-}" ]; then
        args+=(--ntrip-password "${LINGTU_NTRIP_PASSWORD}")
    fi
fi

exec "${LINGTU_GNSS_DDS_BIN}" "${args[@]}"
