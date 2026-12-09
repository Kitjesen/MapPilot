#!/usr/bin/env bash
# Opt-in launcher for the pure-Rust lingtu_gateway binary (LINGTU_GATEWAY_IMPL=rust).
# Invoked by lt-host.service when operators enable the zero-Python gateway path.

set -euo pipefail

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_GATEWAY_BIN:=${LINGTU_REPO}/bin/lingtu_gateway}"
: "${LINGTU_GATEWAY_HOST:=0.0.0.0}"
: "${LINGTU_GATEWAY_PORT:=5050}"
: "${LINGTU_WEB_DIST:=${LINGTU_REPO}/web/dist}"
: "${LINGTU_MAPS_DIR:=${NAV_MAP_DIR:-/var/lib/lingtu/maps}}"
: "${LINGTU_MODES_DIR:=${LINGTU_REPO}/config/system/modes}"
: "${LINGTU_ROBOTS_DIR:=${LINGTU_REPO}/config/robots}"
: "${LINGTU_WHEP_URL:=${LINGTU_WEBRTC_URL:-http://127.0.0.1:9090}}"
: "${LINGTU_RECORDING_ROOT:=${HOME:-/var/lib/lingtu}/data/lingtu/recordings}"
: "${LINGTU_INSPECTION_DIR:=/var/lib/lingtu/inspection}"
: "${LINGTU_BRAINSTEM_ADMIN_URL:=http://127.0.0.1:5054}"
: "${LINGTU_ROBOT_MODEL:=${LINGTU_ROBOT:-}}"
: "${LINGTU_PROFILE:=standard}"
: "${LINGTU_AGENT_PORT:=5051}"
: "${LINGTU_DDS_DOMAIN_ID:=0}"

if [ ! -x "${LINGTU_GATEWAY_BIN}" ]; then
    echo "ERROR: pure-Rust gateway binary is missing or not executable: ${LINGTU_GATEWAY_BIN}" >&2
    echo "Build it with: bash scripts/build/build_gateway_rt.sh" >&2
    exit 2
fi

args=(
    --host "${LINGTU_GATEWAY_HOST}"
    --port "${LINGTU_GATEWAY_PORT}"
    --web-dist "${LINGTU_WEB_DIST}"
    --maps-dir "${LINGTU_MAPS_DIR}"
    --modes-dir "${LINGTU_MODES_DIR}"
    --robots-dir "${LINGTU_ROBOTS_DIR}"
    --whep-url "${LINGTU_WHEP_URL}"
    --recording-root "${LINGTU_RECORDING_ROOT}"
    --inspection-dir "${LINGTU_INSPECTION_DIR}"
    --brainstem-admin-url "${LINGTU_BRAINSTEM_ADMIN_URL}"
    --profile "${LINGTU_PROFILE}"
    --domain-id "${LINGTU_DDS_DOMAIN_ID}"
)

if [ -n "${LINGTU_ROBOT_MODEL}" ]; then
    args+=(--robot-model "${LINGTU_ROBOT_MODEL}")
fi

agent_upstream="${LINGTU_AGENT_UPSTREAM_URL:-}"
if [ -z "${agent_upstream}" ] && { [ "${LINGTU_PROFILE}" = "semantic" ] || [ "${LINGTU_ENABLE_AGENT_SIDECAR:-0}" = "1" ]; }; then
    agent_upstream="http://127.0.0.1:${LINGTU_AGENT_PORT}"
fi
if [ -n "${agent_upstream}" ]; then
    args+=(--agent-upstream "${agent_upstream}")
fi

if [ "${LINGTU_GATEWAY_NO_ZENOH:-0}" = "1" ]; then
    args+=(--no-zenoh)
fi

if [ -n "${LINGTU_CAMERA_DEPTH_SHM:-}" ]; then
    args+=(--depth-shm "${LINGTU_CAMERA_DEPTH_SHM}")
fi

if [ -n "${LINGTU_VISION_URL:-}" ]; then
    args+=(--vision-service-url "${LINGTU_VISION_URL}")
fi

if [ -n "${LINGTU_YOLO_TRT_ENGINE:-}" ]; then
    args+=(--yolo-trt-engine "${LINGTU_YOLO_TRT_ENGINE}")
fi

if [ -n "${LINGTU_DINO_TRT_ENGINE:-}" ]; then
    args+=(--dino-trt-engine "${LINGTU_DINO_TRT_ENGINE}")
fi

if [ -n "${LINGTU_VLM_URL:-}" ]; then
    args+=(--vlm-url "${LINGTU_VLM_URL}")
fi

if [ -n "${LINGTU_VLM_MODEL:-}" ]; then
    args+=(--vlm-model "${LINGTU_VLM_MODEL}")
fi

exec "${LINGTU_GATEWAY_BIN}" "${args[@]}"
