#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cmake_fast.sh"
OUT_DIR="${ROOT}/build/camera_dds"
BUILD_DIR="${LINGTU_CAMERA_DDS_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir camera_dds "${OUT_DIR}")}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"

lingtu_cmake_fast_args "${BUILD_DIR}"
if lingtu_cmake_needs_configure "${BUILD_DIR}" "CMAKE_BUILD_TYPE=${BUILD_TYPE}"; then
  cmake -S "${ROOT}/src/drivers/real/camera/native" -B "${BUILD_DIR}" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
fi
cmake --build "${BUILD_DIR}" --target lingtu_camera_dds --parallel "${JOBS}"
lingtu_sync_build_artifacts "${BUILD_DIR}" "${OUT_DIR}" lingtu_camera_dds

BIN="${OUT_DIR}/lingtu_camera_dds"
if [[ ! -x "$BIN" ]]; then
  echo "ERROR: build finished but native camera DDS publisher is missing: $BIN" >&2
  echo "Rebuild with: bash scripts/build/build_camera_dds.sh" >&2
  exit 1
fi

echo "$BIN"
