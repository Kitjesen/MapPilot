#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
source "${REPO_ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env

DEFAULT_BUILD_DIR="${REPO_ROOT}/build/prune"
if grep -qiE "(microsoft|wsl)" /proc/version 2>/dev/null; then
  DEFAULT_BUILD_DIR="${REPO_ROOT}/build/prune_wsl"
fi
BUILD_DIR="${LINGTU_PRUNE_BUILD_DIR:-${DEFAULT_BUILD_DIR}}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"

command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build prune." >&2
  exit 2
}

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

mkdir -p "${BUILD_DIR}"
TARGET_DIR="${CARGO_TARGET_DIR:-${REPO_ROOT}/build/cargo-target}"
if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
  CARGO_TARGET_DIR="${TARGET_DIR}" \
    cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" \
      --manifest-path "${REPO_ROOT}/src/kernels/maps/map_core/Cargo.toml" \
      --bin prune
fi

EXT=""
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*|Windows_NT) EXT=".exe" ;;
esac
install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/prune${EXT}" "${BUILD_DIR}/prune${EXT}"
printf 'Built %s (pure Rust)\n' "${BUILD_DIR}/prune${EXT}"
