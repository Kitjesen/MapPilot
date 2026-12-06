#!/usr/bin/env bash
# Fast on-robot incremental build and direct staging helper.
#
# Combines single-pass Cargo compilation, dirty-only C++ rebuilds, and direct
# signed directory staging (no redundant tar/gzip/untar cycle) with per-stage timing.

set -euo pipefail

WORK="${LINGTU_WORK_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
VERSION="${1:?usage: fast_robot_release.sh <vMAJOR.MINOR.PATCH[-suffix]> <stage-parent-dir>}"
STAGE_PARENT="${2:?usage: fast_robot_release.sh <vMAJOR.MINOR.PATCH[-suffix]> <stage-parent-dir>}"
TIMING_FILE="${LINGTU_TIMING_FILE:-}"
FORCE_CPP="${LINGTU_FORCE_CPP_REBUILD:-0}"

export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${WORK}/build/cargo-target}"
export LINGTU_ZENOH_BUS_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR:-${CARGO_TARGET_DIR}}"
export LINGTU_PURE_RUST="${LINGTU_PURE_RUST:-1}"
export LINGTU_SKIP_TESTS="${LINGTU_SKIP_TESTS:-1}"
export LINGTU_ENABLE_IPO="${LINGTU_ENABLE_IPO:-OFF}"
export LINGTU_BUILD_JOBS="${LINGTU_BUILD_JOBS:-6}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-${LINGTU_BUILD_JOBS}}"
# Resolve robot identity, driver backend, and camera driver from the active RobotConfig
# unless explicitly overridden by the caller (never hard-code one robot model).
_resolve_robot_defaults() {
  local py=""
  if [[ -f "${WORK}/scripts/deploy/python-runtime.sh" ]]; then
    # shellcheck source=scripts/deploy/python-runtime.sh
    source "${WORK}/scripts/deploy/python-runtime.sh"
    py="$(resolve_lingtu_python 2>/dev/null || true)"
  fi
  if [[ -z "${py}" ]]; then
    py="$(command -v python3 || command -v python || true)"
  fi
  if [[ -z "${py}" ]]; then
    return 1
  fi
  PYTHONPATH="${WORK}/src:${PYTHONPATH:-}" "${py}" - <<'PY'
import os, sys
from lingtu.assembly.config.product import resolve_env_spec

robot_arg = (os.environ.get("LINGTU_PACKAGE_ROBOT") or os.environ.get("LINGTU_ROBOT") or "").strip()
if not robot_arg:
    sys.exit(1)
spec = resolve_env_spec("real", robot=robot_arg)
cfg = spec.robot_config
print(spec.robot, cfg.driver.backend, cfg.camera.capture_driver)
PY
}
if [[ -z "${LINGTU_DRIVER_BACKEND:-}" || -z "${LINGTU_CAMERA_DRIVER:-}" || -z "${LINGTU_PACKAGE_ROBOT:-}" ]]; then
  if read -r _def_robot _def_backend _def_cam < <(_resolve_robot_defaults); then
    export LINGTU_PACKAGE_ROBOT="${LINGTU_PACKAGE_ROBOT:-${_def_robot}}"
    export LINGTU_DRIVER_BACKEND="${LINGTU_DRIVER_BACKEND:-${_def_backend}}"
    export LINGTU_CAMERA_DRIVER="${LINGTU_CAMERA_DRIVER:-${_def_cam}}"
  else
    echo "ERROR: set LINGTU_PACKAGE_ROBOT (or LINGTU_ROBOT) to resolve RobotConfig defaults, or set LINGTU_PACKAGE_ROBOT, LINGTU_DRIVER_BACKEND, and LINGTU_CAMERA_DRIVER explicitly." >&2
    exit 64
  fi
fi
export LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${WORK}"

mkdir -p "${STAGE_PARENT}"
if [[ -n "${TIMING_FILE}" ]]; then
  mkdir -p "$(dirname "${TIMING_FILE}")"
  : > "${TIMING_FILE}"
fi

cd "${WORK}"

run_stage() {
  local name="$1"
  shift
  local t0 t1 elapsed rc=0
  t0="$(date +%s.%N)"
  if "$@"; then
    rc=0
  else
    rc=$?
  fi
  t1="$(date +%s.%N)"
  elapsed="$(awk "BEGIN {printf \"%.2f\", ${t1} - ${t0}}")"
  if [[ -n "${TIMING_FILE}" ]]; then
    echo "[TIMING] ${name}=${elapsed}s" | tee -a "${TIMING_FILE}"
  else
    echo "[TIMING] ${name}=${elapsed}s"
  fi
  return "${rc}"
}

needs_cpp_build() {
  local binary="$1"
  shift
  if [[ "${FORCE_CPP}" == "1" || ! -x "${binary}" ]]; then
    return 0
  fi
  # Rebuild if any source/header under the target's watched paths is newer.
  local watch
  for watch in "$@"; do
    [[ -e "${watch}" ]] || continue
    if [[ -f "${watch}" && "${watch}" -nt "${binary}" ]]; then
      return 0
    fi
    if [[ -d "${watch}" ]] && find "${watch}" -type f -newer "${binary}" -print -quit | grep -q .; then
      return 0
    fi
  done
  return 1
}

run_cpp_if_dirty() {
  local name="$1"
  local binary="$2"
  local script="$3"
  shift 3
  if needs_cpp_build "${binary}" "$@"; then
    run_stage "${name}" bash "${script}"
  else
    echo "[TIMING] ${name}=0.00s (up-to-date)" | { [[ -n "${TIMING_FILE}" ]] && tee -a "${TIMING_FILE}" || cat; }
  fi
}

TOTAL_T0="$(date +%s.%N)"

CARGO_OFFLINE_FLAG=()
if [[ "${LINGTU_CARGO_OFFLINE:-1}" == "1" ]]; then
  CARGO_OFFLINE_FLAG=(--offline)
fi

# Auto-enable fast Linux/ARM64 linker (mold -> lld) and sccache when installed.
if [[ -f "${WORK}/scripts/build/rust_env.sh" ]]; then
  # shellcheck source=scripts/build/rust_env.sh
  source "${WORK}/scripts/build/rust_env.sh"
fi

# Opt-in ARM64 NEON/native SIMD tuning on robot hosts; set LINGTU_RUST_TARGET_CPU=off to disable.
if [[ "$(uname -m)" == "aarch64" \
    && "${LINGTU_RUST_TARGET_CPU:-native}" != "off" \
    && "${RUSTFLAGS:-}" != *"target-cpu="* ]]; then
  export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C target-cpu=${LINGTU_RUST_TARGET_CPU:-native}"
fi

DRIVER_CARGO_ARGS=(-p lingtu_motion_core_rs --bin lingtu_driver)
if [[ "${LINGTU_DRIVER_BACKEND}" == "go2" ]]; then
  export LINGTU_UNITREE_SDK2_PREFIX="${LINGTU_UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}"
  DRIVER_CARGO_ARGS+=(--features lingtu_motion_core_rs/go2)
fi

VIDEO_CARGO_ARGS=()
if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
  VIDEO_CARGO_ARGS=(-p lingtu_whep --bin lingtu_whep --bin lingtu_camera_webrtc --bin lingtu_video_enc)
fi

run_stage "rust_workspace_unified" \
  cargo build --release "${CARGO_OFFLINE_FLAG[@]}" --jobs "${LINGTU_BUILD_JOBS}" \
    -p lingtu_pointcloud_codec -p lingtu_vision_core -p lingtu_zenoh_bus \
    -p lingtu_inspection_core_rs -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_map_core_rs \
    -p lingtu_maps_rt -p lingtu_recording_cli -p lingtu_gnss_dds \
    -p lingtu_livox_lidar \
    -p lingtu_slam_rt -p lingtu_map_opt_core -p lingtu_camera_rt \
    -p lingtu_gateway \
    "${DRIVER_CARGO_ARGS[@]}" \
    --lib \
    --bin lingtu_dds_probe --bin slamd --bin slamctl \
    --bin lt_pgo --bin lt_loop_verify --bin navd --bin mapd \
    --bin prune --bin lingtu_recorder --bin lingtu_gnss_dds --bin livox_sdk2_stream \
    --bin lingtu_camera_dds --bin lingtu_gateway --bin lingtu \
    "${VIDEO_CARGO_ARGS[@]}"

stage_all_rust() {
  # Explicitly propagate every wrapper exit code because `run_stage` invokes this
  # function inside `if "$@"`, where Bash disables `set -e`.
  local wrappers=(
    scripts/build/build_nav_endpoint.sh
    scripts/build/build_mapd.sh
    scripts/build/build_slam_core.sh
    scripts/build/build_map_opt.sh
    scripts/build/build_dds_probe.sh
    scripts/build/build_gnss_dds.sh
    scripts/build/build_livox_sdk2_stream.sh
    scripts/build/build_driver.sh
    scripts/build/build_camera_dds.sh
  )
  if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
    wrappers+=(scripts/build/build_camera_video.sh)
  fi
  wrappers+=(scripts/build/build_native_recording.sh)
  if [[ -f "${WORK}/scripts/build/build_gateway_rt.sh" ]]; then
    wrappers+=(scripts/build/build_gateway_rt.sh)
  fi
  wrappers+=(scripts/build/build_python_kernels.sh)

  local w
  for w in "${wrappers[@]}"; do
    bash "${w}" || return $?
  done
}
run_stage "stage_rust_wrappers" stage_all_rust

if [[ "${LINGTU_CAMERA_DRIVER}" == "realsense_native" ]]; then
  run_cpp_if_dirty "cpp_realsense_native" \
    "build/realsense_native/realsense_capture" \
    "scripts/build/build_realsense_native.sh" \
    "src/drivers/real/camera"
elif [[ "${LINGTU_CAMERA_DRIVER}" == "orbbec_native" ]]; then
  run_cpp_if_dirty "cpp_orbbec_native" \
    "build/orbbec_native/orbbec_capture" \
    "scripts/build/build_orbbec_native.sh" \
    "src/drivers/real/camera"
fi

run_stage "stage_native_release_direct" \
  env LINGTU_STAGE_DIR="${STAGE_PARENT}" \
  bash scripts/deploy/package_native_release.sh "${VERSION}" "${STAGE_PARENT}"

TOTAL_T1="$(date +%s.%N)"
TOTAL_ELAPSED="$(awk "BEGIN {printf \"%.2f\", ${TOTAL_T1} - ${TOTAL_T0}}")"
if [[ -n "${TIMING_FILE}" ]]; then
  echo "[TIMING] total_fast_build=${TOTAL_ELAPSED}s" | tee -a "${TIMING_FILE}"
else
  echo "[TIMING] total_fast_build=${TOTAL_ELAPSED}s"
fi
