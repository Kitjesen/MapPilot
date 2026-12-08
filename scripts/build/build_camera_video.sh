#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cmake_fast.sh"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${ROOT}/build/camera_video"
BUILD_DIR="${LINGTU_CAMERA_VIDEO_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir camera_video "${OUT_DIR}")}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"

lingtu_cmake_fast_args "${BUILD_DIR}"
if lingtu_cmake_needs_configure "${BUILD_DIR}" \
  "CMAKE_BUILD_TYPE=${BUILD_TYPE}" \
  "BUILD_TESTING=OFF"; then
  cmake -S "${ROOT}/src/drivers/real/camera/native/video" -B "${BUILD_DIR}" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" -DBUILD_TESTING=OFF
fi
cmake --build "${BUILD_DIR}" --target lingtu_camera_webrtc lingtu_video_enc lingtu_camera_video \
  --parallel "${JOBS}"

if ! lingtu_cargo_can_skip "${CARGO_TARGET_DIR}" "release"; then
  cargo build --release "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_whep --bin lingtu_whep --manifest-path "${ROOT}/Cargo.toml"
fi
WHEP_BIN="${CARGO_TARGET_DIR}/release/lingtu_whep"
if [[ ! -x "${WHEP_BIN}" ]]; then
  echo "ERROR: built lingtu_whep binary missing: ${WHEP_BIN}" >&2
  exit 1
fi

lingtu_sync_build_artifacts "${BUILD_DIR}" "${OUT_DIR}" lingtu_camera_webrtc lingtu_video_enc lingtu_camera_video
install -m 0755 "${WHEP_BIN}" "${OUT_DIR}/lingtu_whep"

echo "${OUT_DIR}/lingtu_camera_webrtc"
echo "${OUT_DIR}/lingtu_video_enc"
echo "${OUT_DIR}/lingtu_whep"
echo "${OUT_DIR}/lingtu_camera_video"
