#!/usr/bin/env bash
# Canonical on-robot deployment entrypoint for the real environment.
#
# The workstation SSH target is deliberately outside this script. Example:
#   ssh "${LINGTU_TARGET_USER}@${LINGTU_TARGET_HOST}" 'bash -s' \
#     < scripts/deploy/deploy_robot.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/python-runtime.sh"

REPO="${LINGTU_REPO:-$HOME/data/inovxio/lingtu}"
PRODUCT="${LINGTU_DEPLOY_PRODUCT:-}"
if [ -z "${PRODUCT}" ] && [ $# -gt 0 ]; then
    case "$1" in
        -*) ;;
        *)
            PRODUCT="$1"
            shift
            ;;
    esac
fi
if [ -z "${PRODUCT}" ]; then
    echo "ERROR: specify the Product as the first argument or LINGTU_DEPLOY_PRODUCT." >&2
    exit 64
fi

PYTHON_BIN="$(resolve_lingtu_python)"
export LINGTU_PYTHON="${PYTHON_BIN}"

cd "${REPO}"
# Update before resolving RobotConfig / build scripts so real deployments build
# from the same revision they activate; plan-only remains strictly read-only.
if [ "${LINGTU_DEPLOY_PLAN_ONLY:-0}" != "1" ]; then
    if [ "${LINGTU_DEPLOY_UPDATE:-0}" = "1" ]; then
        echo "[1/5] Updating repository with git pull --ff-only..."
        git fetch origin
        git pull --ff-only
        echo "  revision: $(git log --oneline -1)"
    else
        echo "[1/5] Repository update skipped (set LINGTU_DEPLOY_UPDATE=1 to enable)."
        echo "  revision: $(git log --oneline -1 2>/dev/null || echo unknown)"
    fi
fi

read -r ROBOT configured_backend configured_camera_driver < <(
    PYTHONPATH="${REPO}/src:${PYTHONPATH:-}" "${PYTHON_BIN}" - <<'PY'
import os, sys
from lingtu.assembly.config.product import resolve_env_spec

robot_arg = (os.environ.get("LINGTU_DEPLOY_ROBOT") or os.environ.get("LINGTU_ROBOT") or "").strip()
if not robot_arg:
    sys.stderr.write("ERROR: specify LINGTU_DEPLOY_ROBOT (or LINGTU_ROBOT), e.g. unitree/go2.\n")
    sys.exit(64)
spec = resolve_env_spec("real", robot=robot_arg)
cfg = spec.robot_config
print(spec.robot, cfg.driver.backend, cfg.camera.capture_driver)
PY
)
export LINGTU_CAMERA_DRIVER="${configured_camera_driver}"
BACKEND="${LINGTU_DRIVER_BACKEND:-${configured_backend}}"
if [ "${BACKEND}" != "${configured_backend}" ]; then
    echo "ERROR: LINGTU_DRIVER_BACKEND=${BACKEND} disagrees with RobotConfig (${configured_backend})." >&2
    echo "Change the selected robot's robot.yaml; deployment variables do not own robot identity." >&2
    exit 64
fi

mapfile -t NATIVE_BUILD_SCRIPTS < <(
    PYTHONPATH="${REPO}/src:${PYTHONPATH:-}" "${PYTHON_BIN}" - "${PRODUCT}" "${LINGTU_CAMERA_DRIVER}" "$@" <<'PY'
import argparse
import sys

from lingtu.assembly.build_scripts import product_native_build_scripts

product = sys.argv[1]
parser = argparse.ArgumentParser(add_help=False)
parser.add_argument("--variant")
parser.add_argument("--profile")
args, _ = parser.parse_known_args(sys.argv[3:])
scripts = product_native_build_scripts(product, product_variant=(args.profile or args.variant), camera_driver=sys.argv[2])
sys.stdout.write("\n".join(scripts))
if scripts:
    sys.stdout.write("\n")
PY
)
if [ "${#NATIVE_BUILD_SCRIPTS[@]}" -eq 0 ]; then
    echo "ERROR: native build plan is empty." >&2
    exit 2
fi

echo "========================================"
echo "  LingTu real-environment deployment"
echo "========================================"
echo "  repo:    ${REPO}"
echo "  robot:   ${ROBOT}"
echo "  driver:  ${BACKEND}"
echo "  product: ${PRODUCT}"
echo "  builds:  ${NATIVE_BUILD_SCRIPTS[*]}"
echo ""

if [ "${LINGTU_DEPLOY_PLAN_ONLY:-0}" = "1" ]; then
    echo "Deployment plan resolved; no files, services, or network settings were changed."
    exit 0
fi

echo "[2/5] Provisioning the robot-facing network..."
if [ "${BACKEND}" = "go2" ]; then
    read -r GO2_INTERFACE GO2_ADDRESS GO2_PROBE_IP < <(
        PYTHONPATH="${REPO}/src:${PYTHONPATH:-}" "${PYTHON_BIN}" - "${ROBOT}" <<'PY'
import sys
from lingtu.assembly.config.product import resolve_env_spec

driver = resolve_env_spec("real", robot=sys.argv[1]).robot_config.driver
print(driver.network_interface, driver.network_address, driver.probe_ip)
PY
    )
    bash "${REPO}/scripts/deploy/configure_go2_network.sh" \
        "${GO2_INTERFACE}" "${GO2_ADDRESS}" "${GO2_PROBE_IP}"
else
    echo "  skipped: ${BACKEND} does not use the Go2 wired subnet"
fi

echo "[3/5] Building native runtimes selected by the Product..."
if [ "${LINGTU_DEPLOY_BUILD_NATIVE:-1}" = "1" ]; then
    export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${REPO}/build/cargo-target}"
    export LINGTU_ZENOH_BUS_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR:-${CARGO_TARGET_DIR}}"
    export LINGTU_SKIP_TESTS="${LINGTU_SKIP_TESTS:-1}"
    export LINGTU_ENABLE_IPO="${LINGTU_ENABLE_IPO:-OFF}"
    if [ -f "${REPO}/scripts/build/rust_env.sh" ]; then
        # shellcheck source=scripts/build/rust_env.sh
        source "${REPO}/scripts/build/rust_env.sh"
    fi
    for build_script in "${NATIVE_BUILD_SCRIPTS[@]}"; do
        echo "  -> ${build_script}"
        if [ "${build_script}" = "scripts/build/build_driver.sh" ]; then
            LINGTU_DRIVER_BACKEND="${BACKEND}" bash "${REPO}/${build_script}"
        else
            bash "${REPO}/${build_script}"
        fi
    done
    if [ -f "${REPO}/scripts/build/build_python_kernels.sh" ]; then
        echo "  -> scripts/build/build_python_kernels.sh"
        bash "${REPO}/scripts/build/build_python_kernels.sh"
    fi
else
    echo "  skipped: set LINGTU_DEPLOY_BUILD_NATIVE=1 to enable native builds"
fi

echo "[4/5] Installing field services when requested..."
if [ "${LINGTU_DEPLOY_INSTALL_SERVICES:-0}" = "1" ]; then
    LINGTU_DRIVER_BACKEND="${BACKEND}" \
        bash "${REPO}/scripts/deploy/thunder/install_services.sh" \
        "${LINGTU_DEPLOY_SERVICE_MODE:-field-cpp}"
else
    echo "  skipped: set LINGTU_DEPLOY_INSTALL_SERVICES=1 to install systemd units"
fi

echo "[5/5] Activation through ProductControl..."
profile="standard"
mode_args=()
if [ -n "${LINGTU_DEPLOY_MAP:-}" ]; then
    mode_args+=(--map "${LINGTU_DEPLOY_MAP}")
fi
while [ $# -gt 0 ]; do
    case "$1" in
        --variant|--profile)
            profile="${2:-standard}"
            shift 2
            ;;
        --variant=*|--profile=*)
            profile="${1#*=}"
            shift
            ;;
        *)
            mode_args+=("$1")
            shift
            ;;
    esac
done
target_mode="${PRODUCT}"
case "${target_mode}" in
    tracking|inspection)
        target_mode="nav"
        ;;
esac
bash "${REPO}/scripts/lingtu" --robot "${ROBOT}" --env real up --profile "${profile}"
if [ "${target_mode}" != "teleop_avoid" ] || [ "${#mode_args[@]}" -gt 0 ]; then
    bash "${REPO}/scripts/lingtu" mode "${target_mode}" "${mode_args[@]}"
fi

echo "Deployment complete."
