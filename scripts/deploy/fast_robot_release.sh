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
export LINGTU_DRIVER_BACKEND="${LINGTU_DRIVER_BACKEND:-go2}"
export LINGTU_CAMERA_DRIVER="${LINGTU_CAMERA_DRIVER:-realsense_native}"
export LINGTU_PACKAGE_ROBOT="${LINGTU_PACKAGE_ROBOT:-unitree/go2}"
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

run_stage "rust_workspace_unified" \
  cargo build --release "${CARGO_OFFLINE_FLAG[@]}" --jobs "${LINGTU_BUILD_JOBS}" \
    -p lingtu_pointcloud_codec -p lingtu_vision_core -p lingtu_zenoh_bus \
    -p lingtu_inspection_core_rs -p lingtu_nav_rt -p lingtu_map_core_rs \
    -p lingtu_maps_rt -p lingtu_recording_cli -p lingtu_gnss_dds \
    -p lingtu_slam_rt -p lingtu_map_opt_core -p lingtu_whep \
    --lib \
    --bin lingtu_dds_probe --bin slamd --bin slamctl \
    --bin lt_pgo --bin lt_loop_verify --bin navd --bin mapd \
    --bin prune --bin lingtu_recorder --bin lingtu_gnss_dds --bin lingtu_whep

stage_all_rust() {
  bash scripts/build/build_nav_endpoint.sh
  bash scripts/build/build_mapd.sh
  bash scripts/build/build_slam_core.sh
  bash scripts/build/build_map_opt.sh
  bash scripts/build/build_dds_probe.sh
  bash scripts/build/build_gnss_dds.sh
  bash scripts/build/build_native_recording.sh
  bash scripts/build/build_python_kernels.sh
}
run_stage "stage_rust_wrappers" stage_all_rust

run_cpp_if_dirty "cpp_livox_sdk2_stream" \
  "build/livox_sdk2_stream/livox_sdk2_stream" \
  "scripts/build/build_livox_sdk2_stream.sh" \
  "src/drivers/real/lidar" "src/transport/zenoh" "src/message/generated"

run_cpp_if_dirty "cpp_driver" \
  "build/driver/lingtu_driver" \
  "scripts/build/build_driver.sh" \
  "src/drivers/real/motion" "src/transport/zenoh" "src/message/generated"

run_cpp_if_dirty "cpp_camera_dds" \
  "build/camera_dds/lingtu_camera_dds" \
  "scripts/build/build_camera_dds.sh" \
  "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated"

if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
  if needs_cpp_build "build/camera_video/lingtu_camera_webrtc" "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated" \
      || needs_cpp_build "build/camera_video/lingtu_video_enc" "src/drivers/real/camera" "src/transport/zenoh" "src/message/generated" \
      || needs_cpp_build "build/camera_video/lingtu_whep" "src/kernels/media/whep_server" "src/message/generated"; then
    run_stage "cpp_camera_video" bash "scripts/build/build_camera_video.sh"
  else
    echo "[TIMING] cpp_camera_video=0.00s (up-to-date)" | { [[ -n "${TIMING_FILE}" ]] && tee -a "${TIMING_FILE}" || cat; }
  fi
fi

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
