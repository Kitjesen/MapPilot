#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_NATIVE_RECORDING_BUILD_DIR:-$ROOT/build/native-recording}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_TESTS="${LINGTU_RECORDING_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi

command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: Rust cargo is required to build native recording tools." >&2
  exit 2
}

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "$BUILD_TYPE" == "Debug" || "$BUILD_TYPE" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

EXT=""
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*|Windows_NT) EXT=".exe" ;;
esac

TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/build/cargo-target}"
mkdir -p "$BUILD_DIR"
if [[ -z "$EXT" ]]; then
  if ! lingtu_cargo_can_skip "$TARGET_DIR" "$PROFILE_DIR"; then
    (
      cd "$ROOT"
      CARGO_TARGET_DIR="$TARGET_DIR" \
        cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_recording_cli --bin lingtu_recorder
    )
  fi
else
  if ! lingtu_cargo_can_skip "$TARGET_DIR" "$PROFILE_DIR" 1; then
    (
      cd "$ROOT"
      CARGO_TARGET_DIR="$TARGET_DIR" \
        cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_recording_cli --bins
    )
  fi
fi

if [[ "$BUILD_TESTS" == "ON" ]]; then
  (
    cd "$ROOT"
    CARGO_TARGET_DIR="$TARGET_DIR" \
      cargo test "${PROFILE_ARGS[@]}" \
        -p lingtu_recording_core_rs \
        -p lingtu_recording_cli
  )
fi

if [[ -z "$EXT" ]]; then
  install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/lingtu_recorder" "$BUILD_DIR/lingtu_recorder"
  printf '%s\n' "$BUILD_DIR/lingtu_recorder"
  for bin_name in \
    lingtu_dds_recorder \
    lingtu_dds_player \
    ltplay \
    lingtu_dds_observer \
    lingtu_camera_recorder \
    lingtu_camera_player; do
    ln -f "$BUILD_DIR/lingtu_recorder" "$BUILD_DIR/${bin_name}"
    printf '%s\n' "$BUILD_DIR/${bin_name}"
  done
else
  for bin_name in \
    lingtu_recorder \
    lingtu_dds_recorder \
    lingtu_dds_player \
    ltplay \
    lingtu_dds_observer \
    lingtu_camera_recorder \
    lingtu_camera_player; do
    install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/${bin_name}${EXT}" "$BUILD_DIR/${bin_name}${EXT}"
    printf '%s\n' "$BUILD_DIR/${bin_name}${EXT}"
  done
fi
