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

export LINGTU_PURE_RUST="${LINGTU_PURE_RUST:-1}"
export LINGTU_SKIP_TESTS="${LINGTU_SKIP_TESTS:-1}"
export LINGTU_ENABLE_IPO="${LINGTU_ENABLE_IPO:-OFF}"
export LINGTU_BUILD_JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 6)}"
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
export LINGTU_CARGO_OFFLINE="${LINGTU_CARGO_OFFLINE:-1}"

# shellcheck disable=SC1091
source "${WORK}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env

mkdir -p "${STAGE_PARENT}"
if [[ -n "${TIMING_FILE}" ]]; then
  mkdir -p "$(dirname "${TIMING_FILE}")"
  : > "${TIMING_FILE}"
fi

cd "${WORK}"

log_timing() {
  local line="$1"
  if [[ -n "${TIMING_FILE}" ]]; then
    echo "${line}" | tee -a "${TIMING_FILE}"
  else
    echo "${line}"
  fi
}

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
  log_timing "[TIMING] ${name}=${elapsed}s"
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

TOTAL_T0="$(date +%s.%N)"

RUST_PKGS=(
  -p lingtu_pointcloud_codec -p lingtu_vision_core -p lingtu_zenoh_bus
  -p lingtu_motion_core_rs -p lingtu_inspection_core_rs -p lingtu_nav_rt
  -p lingtu_map_core_rs -p lingtu_maps_rt -p lingtu_recording_cli
  -p lingtu_gnss_dds -p lingtu_slam_rt -p lingtu_map_opt_core
)
RUST_BINS=(
  --bin lingtu_dds_probe --bin slamd
  --bin lt_pgo --bin lt_loop_verify --bin navd --bin mapd
  --bin prune --bin lingtu_recorder --bin lingtu_gnss_dds
)
if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
  RUST_PKGS+=(-p lingtu_whep)
  RUST_BINS+=(--bin lingtu_whep)
fi

run_stage "rust_workspace_unified" \
  cargo build --release "${LINGTU_CARGO_COMMON_ARGS[@]}" \
    "${RUST_PKGS[@]}" --lib "${RUST_BINS[@]}"

export LINGTU_PREBUILT_CARGO_TARGET_DIR="${CARGO_TARGET_DIR}"
export LINGTU_PREBUILT_CARGO_PROFILE="release"

stage_all_rust() {
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_nav_endpoint.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_mapd.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_slam_core.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_map_opt.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_dds_probe.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_gnss_dds.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_native_recording.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_python_kernels.sh
  if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
    mkdir -p build/camera_video
    install -m 0755 "${CARGO_TARGET_DIR}/release/lingtu_whep" build/camera_video/lingtu_whep
  fi
}
run_stage "stage_rust_wrappers" stage_all_rust

DIRTY_CPP_NAMES=()
DIRTY_CPP_SCRIPTS=()
queue_cpp_if_dirty() {
  local name="$1"
  local binary="$2"
  local script="$3"
  shift 3
  if needs_cpp_build "${binary}" "$@"; then
    DIRTY_CPP_NAMES+=("${name}")
    DIRTY_CPP_SCRIPTS+=("${script}")
  else
    log_timing "[TIMING] ${name}=0.00s (up-to-date)"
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

# Enable ThinLTO + 4-CGU parallel codegen for field deploys unless opted out
# (set LINGTU_RELEASE_LTO=off for fastest incremental dev iterations).
if [[ -z "${CARGO_PROFILE_RELEASE_LTO:-}" && "${LINGTU_RELEASE_LTO:-thin}" != "off" ]]; then
  export CARGO_PROFILE_RELEASE_LTO="${LINGTU_RELEASE_LTO:-thin}"
  export CARGO_PROFILE_RELEASE_CODEGEN_UNITS="${CARGO_PROFILE_RELEASE_CODEGEN_UNITS:-${LINGTU_RELEASE_CGU:-4}}"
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
    --bin lingtu_camera_dds --bin lingtu_gateway \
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
  queue_cpp_if_dirty "cpp_realsense_native" \
    "build/realsense_native/realsense_capture" \
    "scripts/build/build_realsense_native.sh" \
    "src/drivers/real/camera"
elif [[ "${LINGTU_CAMERA_DRIVER}" == "orbbec_native" ]]; then
  queue_cpp_if_dirty "cpp_orbbec_native" \
    "build/orbbec_native/orbbec_capture" \
    "scripts/build/build_orbbec_native.sh" \
    "src/drivers/real/camera" "${LINGTU_ORBBEC_SDK_ROOT:-build/deps/orbbec-sdk}"
fi

# Build independent dirty C++ targets concurrently while strictly respecting LINGTU_BUILD_JOBS.
n_dirty_cpp="${#DIRTY_CPP_NAMES[@]}"
jobs_budget="${LINGTU_BUILD_JOBS:-1}"
[[ "${jobs_budget}" =~ ^[0-9]+$ ]] && [[ "${jobs_budget}" -ge 1 ]] || jobs_budget=1

if [[ "${n_dirty_cpp}" -eq 1 || "${jobs_budget}" -le 1 ]]; then
  for i in "${!DIRTY_CPP_NAMES[@]}"; do
    run_stage "${DIRTY_CPP_NAMES[$i]}" \
      env LINGTU_SKIP_CARGO_BUILD=1 \
      LINGTU_BUILD_JOBS="${jobs_budget}" \
      CMAKE_BUILD_PARALLEL_LEVEL="${jobs_budget}" \
      bash "${DIRTY_CPP_SCRIPTS[$i]}"
  done
elif [[ "${n_dirty_cpp}" -gt 1 ]]; then
  cpp_t0="$(date +%s.%N)"
  max_slots=$(( jobs_budget < n_dirty_cpp ? jobs_budget : n_dirty_cpp ))
  cpp_log_dir="$(mktemp -d "${TMPDIR:-/tmp}/lingtu-cpp-build.XXXXXX")"
  trap 'rm -rf -- "${cpp_log_dir}"' EXIT
  cpp_failed=0
  for (( start = 0; start < n_dirty_cpp; start += max_slots )); do
    wave_end=$(( start + max_slots ))
    (( wave_end > n_dirty_cpp )) && wave_end="${n_dirty_cpp}"
    wave_len=$(( wave_end - start ))
    base_jobs=$(( jobs_budget / wave_len ))
    rem_jobs=$(( jobs_budget % wave_len ))
    cpp_pids=()
    for (( offset = 0; offset < wave_len; offset++ )); do
      idx=$(( start + offset ))
      slot_jobs=$(( base_jobs + (offset < rem_jobs ? 1 : 0) ))
      (
        LINGTU_SKIP_CARGO_BUILD=1 \
        LINGTU_BUILD_JOBS="${slot_jobs}" \
        CMAKE_BUILD_PARALLEL_LEVEL="${slot_jobs}" \
          bash "${DIRTY_CPP_SCRIPTS[$idx]}"
      ) >"${cpp_log_dir}/${DIRTY_CPP_NAMES[$idx]}.log" 2>&1 &
      cpp_pids+=("$!")
    done
    for (( offset = 0; offset < wave_len; offset++ )); do
      idx=$(( start + offset ))
      if ! wait "${cpp_pids[$offset]}"; then
        echo "=== FAILED ${DIRTY_CPP_NAMES[$idx]} ===" >&2
        cat "${cpp_log_dir}/${DIRTY_CPP_NAMES[$idx]}.log" >&2
        cpp_failed=1
      else
        cat "${cpp_log_dir}/${DIRTY_CPP_NAMES[$idx]}.log"
      fi
    done
    if [[ "${cpp_failed}" -ne 0 ]]; then
      break
    fi
  done
  rm -rf -- "${cpp_log_dir}"
  trap - EXIT
  cpp_t1="$(date +%s.%N)"
  cpp_elapsed="$(awk "BEGIN {printf \"%.2f\", ${cpp_t1} - ${cpp_t0}}")"
  log_timing "[TIMING] cpp_parallel(${DIRTY_CPP_NAMES[*]})=${cpp_elapsed}s"
  if [[ "${cpp_failed}" -ne 0 ]]; then
    exit 1
  fi
fi

run_stage "stage_native_release_direct" \
  env LINGTU_STAGE_DIR="${STAGE_PARENT}" \
  bash scripts/deploy/package_native_release.sh "${VERSION}" "${STAGE_PARENT}"

TOTAL_T1="$(date +%s.%N)"
TOTAL_ELAPSED="$(awk "BEGIN {printf \"%.2f\", ${TOTAL_T1} - ${TOTAL_T0}}")"
log_timing "[TIMING] total_fast_build=${TOTAL_ELAPSED}s"
