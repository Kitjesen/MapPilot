#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/scripts/build/cmake_fast.sh"
OUT_DIR="$ROOT/build/livox_sdk2_stream"
BUILD_DIR="${LINGTU_LIVOX_SDK2_STREAM_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir livox_sdk2_stream "$OUT_DIR")}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"
BUILD_DDS="${LINGTU_LIVOX_SDK2_STREAM_BUILD_DDS:-ON}"

lingtu_cmake_fast_args "$BUILD_DIR"
if lingtu_cmake_needs_configure "$BUILD_DIR" \
  "CMAKE_BUILD_TYPE=$BUILD_TYPE" \
  "LINGTU_LIVOX_SDK2_STREAM_BUILD_DDS=$BUILD_DDS" \
  "BUILD_TESTING=$( [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]] && echo OFF || echo ON )"; then
  cmake -S "$ROOT/src/drivers/real/lidar/sdk2_stream" -B "$BUILD_DIR" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DLIVOX_SDK2_DIR="$ROOT/src/drivers/real/lidar/deps/livox/Livox-SDK2" \
    -DLINGTU_LIVOX_SDK2_STREAM_BUILD_DDS="$BUILD_DDS"
fi
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  cmake --build "$BUILD_DIR" --target livox_sdk2_stream --parallel "$JOBS"
else
  cmake --build "$BUILD_DIR" --parallel "$JOBS"
fi
lingtu_sync_build_artifacts "$BUILD_DIR" "$OUT_DIR" livox_sdk2_stream

BIN="$OUT_DIR/livox_sdk2_stream"
if [[ ! -x "$BIN" ]]; then
  echo "build finished but binary is missing: $BIN" >&2
  exit 1
fi

echo "$BIN"
