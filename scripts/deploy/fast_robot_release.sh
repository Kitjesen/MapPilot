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
export LINGTU_BUILD_JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 6)}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-${LINGTU_BUILD_JOBS}}"
export LINGTU_DRIVER_BACKEND="${LINGTU_DRIVER_BACKEND:-go2}"
export LINGTU_CAMERA_DRIVER="${LINGTU_CAMERA_DRIVER:-realsense_native}"
export LINGTU_PACKAGE_ROBOT="${LINGTU_PACKAGE_ROBOT:-unitree/go2}"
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
  # Rebuild if any source/header under the target's watched paths or liblingtu_zenoh_bus.so is newer.
  local zenoh_lib="${CARGO_TARGET_DIR}/release/liblingtu_zenoh_bus.so"
  if [[ -f "${zenoh_lib}" && "${zenoh_lib}" -nt "${binary}" ]]; then
    return 0
  fi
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

stage_all_rust() {
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_nav_endpoint.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_mapd.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_slam_core.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_map_opt.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_dds_probe.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_gnss_dds.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_native_recording.sh
  LINGTU_SKIP_CARGO_BUILD=1 bash scripts/build/build_python_kernels.sh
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

queue_cpp_if_dirty "cpp_livox_sdk2_stream" \
  "build/livox_sdk2_stream/livox_sdk2_stream" \
  "scripts/build/build_livox_sdk2_stream.sh" \
  "src/drivers/real/lidar" "src/transport/zenoh" "src/message/generated"

queue_cpp_if_dirty "cpp_driver" \
  "build/driver/lingtu_driver" \
  "scripts/build/build_driver.sh" \
  "src/drivers/real/motion" "src/kernels/drivers/motion_core" "src/transport/zenoh" "src/message/generated"

queue_cpp_if_dirty "cpp_camera_dds" \
  "build/camera_dds/lingtu_camera_dds" \
  "scripts/build/build_camera_dds.sh" \
  "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated"

if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
  if needs_cpp_build "build/camera_video/lingtu_camera_webrtc" "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated" \
      || needs_cpp_build "build/camera_video/lingtu_video_enc" "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated" \
      || needs_cpp_build "build/camera_video/lingtu_whep" "src/kernels/media/whep_server" "src/message/generated"; then
    DIRTY_CPP_NAMES+=("cpp_camera_video")
    DIRTY_CPP_SCRIPTS+=("scripts/build/build_camera_video.sh")
  else
    log_timing "[TIMING] cpp_camera_video=0.00s (up-to-date)"
  fi
fi

if [[ "${LINGTU_CAMERA_DRIVER}" == "realsense_native" ]]; then
  queue_cpp_if_dirty "cpp_realsense_native" \
    "build/realsense_native/realsense_capture" \
    "scripts/build/build_realsense_native.sh" \
    "src/drivers/real/camera"
elif [[ "${LINGTU_CAMERA_DRIVER}" == "orbbec_native" ]]; then
  queue_cpp_if_dirty "cpp_orbbec_native" \
    "build/orbbec_native/orbbec_capture" \
    "scripts/build/build_orbbec_native.sh" \
    "src/drivers/real/camera"
fi

# Build independent dirty C++ targets concurrently to saturate multi-core ARM64 hosts.
n_dirty_cpp="${#DIRTY_CPP_NAMES[@]}"
if [[ "${n_dirty_cpp}" -eq 1 ]]; then
  run_stage "${DIRTY_CPP_NAMES[0]}" env LINGTU_SKIP_CARGO_BUILD=1 bash "${DIRTY_CPP_SCRIPTS[0]}"
elif [[ "${n_dirty_cpp}" -gt 1 ]]; then
  cpp_t0="$(date +%s.%N)"
  per_job=$(( (LINGTU_BUILD_JOBS + n_dirty_cpp - 1) / n_dirty_cpp ))
  [[ "${per_job}" -lt 1 ]] && per_job=1
  cpp_log_dir="$(mktemp -d "${TMPDIR:-/tmp}/lingtu-cpp-build.XXXXXX")"
  trap 'rm -rf -- "${cpp_log_dir}"' EXIT
  cpp_pids=()
  for i in "${!DIRTY_CPP_NAMES[@]}"; do
    (
      LINGTU_SKIP_CARGO_BUILD=1 \
      LINGTU_BUILD_JOBS="${per_job}" \
      CMAKE_BUILD_PARALLEL_LEVEL="${per_job}" \
        bash "${DIRTY_CPP_SCRIPTS[$i]}"
    ) >"${cpp_log_dir}/${DIRTY_CPP_NAMES[$i]}.log" 2>&1 &
    cpp_pids+=("$!")
  done
  cpp_failed=0
  for i in "${!DIRTY_CPP_NAMES[@]}"; do
    if ! wait "${cpp_pids[$i]}"; then
      echo "=== FAILED ${DIRTY_CPP_NAMES[$i]} ===" >&2
      cat "${cpp_log_dir}/${DIRTY_CPP_NAMES[$i]}.log" >&2
      cpp_failed=1
    else
      cat "${cpp_log_dir}/${DIRTY_CPP_NAMES[$i]}.log"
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
