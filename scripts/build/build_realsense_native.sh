#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cmake_fast.sh"
OUT_DIR="${ROOT}/build/realsense_native"
BUILD_DIR="${LINGTU_REALSENSE_NATIVE_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir realsense_native "${OUT_DIR}")}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"
lingtu_cmake_fast_args "${BUILD_DIR}"
if [[ $# -gt 0 ]] || lingtu_cmake_needs_configure "${BUILD_DIR}" "CMAKE_BUILD_TYPE=${BUILD_TYPE}"; then
  cmake -S "${ROOT}/src/drivers/real/camera/impl/realsense" -B "${BUILD_DIR}" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" "$@"
fi
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  cmake --build "${BUILD_DIR}" --target realsense_capture --parallel "${JOBS}"
else
  cmake --build "${BUILD_DIR}" --parallel "${JOBS}"
  ctest --test-dir "${BUILD_DIR}" --output-on-failure -R '^realsense_'
fi
lingtu_sync_build_artifacts "${BUILD_DIR}" "${OUT_DIR}" realsense_capture
