#!/usr/bin/env bash
# Launcher for the optional lt-agent Python semantic AI sidecar (127.0.0.1:5051).
# Active only when LINGTU_PROFILE=semantic or LINGTU_ENABLE_AGENT_SIDECAR=1.

set -euo pipefail

if [ -r /opt/lingtu/config/thunder-runtime-env.sh ]; then
    # shellcheck disable=SC1091
    source /opt/lingtu/config/thunder-runtime-env.sh
fi

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_PROFILE:=standard}"
: "${LINGTU_ENABLE_AGENT_SIDECAR:=0}"
: "${LINGTU_AGENT_HOST:=127.0.0.1}"
: "${LINGTU_AGENT_PORT:=5051}"
: "${LINGTU_AGENT_GRPC_PORT:=5053}"

if [ "${LINGTU_PROFILE}" != "semantic" ] && [ "${LINGTU_ENABLE_AGENT_SIDECAR}" != "1" ]; then
    echo "lt-agent sidecar skipped: profile=${LINGTU_PROFILE} (requires LINGTU_PROFILE=semantic or LINGTU_ENABLE_AGENT_SIDECAR=1)"
    exit 0
fi

case "${LINGTU_AGENT_HOST}" in
    127.0.0.1|localhost|::1) ;;
    *)
        echo "ERROR: lt-agent sidecar must bind strictly to loopback (got LINGTU_AGENT_HOST=${LINGTU_AGENT_HOST})" >&2
        exit 2
        ;;
esac

if [[ ! "${LINGTU_AGENT_PORT}" =~ ^[0-9]+$ ]] || [ "${LINGTU_AGENT_PORT}" -lt 1 ] || [ "${LINGTU_AGENT_PORT}" -gt 65535 ]; then
    echo "ERROR: invalid LINGTU_AGENT_PORT=${LINGTU_AGENT_PORT}" >&2
    exit 2
fi

if [ -z "${LINGTU_PYTHON:-}" ]; then
    if [ -r "${LINGTU_REPO}/scripts/deploy/python-runtime.sh" ]; then
        # shellcheck disable=SC1091
        source "${LINGTU_REPO}/scripts/deploy/python-runtime.sh"
        LINGTU_PYTHON="$(resolve_lingtu_python)"
    else
        LINGTU_PYTHON="python3"
    fi
fi

if [ -d "${LINGTU_REPO}/src" ]; then
    export PYTHONPATH="${LINGTU_REPO}/src${PYTHONPATH:+:${PYTHONPATH}}"
fi

export LINGTU_AGENT_SIDECAR=1
export LINGTU_AGENT_HOST
export LINGTU_AGENT_PORT
export LINGTU_GATEWAY_HOST="${LINGTU_AGENT_HOST}"
export LINGTU_GATEWAY_PORT="${LINGTU_AGENT_PORT}"
export LINGTU_GATEWAY_GRPC_PORT="${LINGTU_AGENT_GRPC_PORT}"
export LINGTU_YUNZHUO_AVOID_BRIDGE=0
export LINGTU_DRIFT_WATCHDOG=0
export LINGTU_BLACKBOX_ENABLED=0
export LINGTU_MODE_RECONCILER_ENABLED="${LINGTU_MODE_RECONCILER_ENABLED:-0}"
export LINGTU_VOICE_AUDIO_URL=""

exec "${LINGTU_PYTHON}" -m lingtu.real.host
