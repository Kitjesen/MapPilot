#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cmake_fast.sh"
OUT_DIR="${ROOT}/build/driver"
BACKEND="${LINGTU_DRIVER_BACKEND:?set LINGTU_DRIVER_BACKEND to doso or go2}"
BUILD_DIR="${LINGTU_DRIVER_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir "driver_${BACKEND}" "${OUT_DIR}")}"
BUILD_TESTS="${LINGTU_DRIVER_BUILD_TESTS:-ON}"
RUN_TESTS="${LINGTU_DRIVER_RUN_TESTS:-1}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
  RUN_TESTS="0"
fi
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"

lingtu_cmake_fast_args "${BUILD_DIR}"
if lingtu_cmake_needs_configure "${BUILD_DIR}" \
  "CMAKE_BUILD_TYPE=${BUILD_TYPE}" \
  "LINGTU_DRIVER_BUILD_RUNTIME=ON" \
  "LINGTU_DRIVER_BACKEND=${BACKEND}" \
  "BUILD_TESTING=${BUILD_TESTS}"; then
  cmake -S "${ROOT}/src/drivers/real/motion" -B "${BUILD_DIR}" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DLINGTU_DRIVER_BUILD_RUNTIME=ON \
    -DLINGTU_DRIVER_BACKEND="${BACKEND}" \
    -DBUILD_TESTING="${BUILD_TESTS}"
fi
cmake --build "${BUILD_DIR}" --parallel "${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"
lingtu_sync_build_artifacts "${BUILD_DIR}" "${OUT_DIR}" lingtu_driver

case "${RUN_TESTS}" in
  1|on|ON|true|TRUE|yes|YES)
    (cd "${BUILD_DIR}" && ctest --output-on-failure)
    ;;
esac

BIN="${OUT_DIR}/lingtu_driver"
[[ -x "${BIN}" ]] || { echo "ERROR: driver binary is missing: ${BIN}" >&2; exit 1; }
echo "${BIN} (${BACKEND})"
