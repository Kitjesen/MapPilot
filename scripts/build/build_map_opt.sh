#!/usr/bin/env bash
# Build and test the pure-Rust saved-map optimization library (lingtu_map_opt_core).
# Linked directly in-process by mapd; zero C++ / GTSAM / PCL runtime dependencies.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_TESTS="${LINGTU_MAP_OPT_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi

bool_on() {
  case "${1^^}" in
    1|ON|TRUE|YES) return 0 ;;
    *) return 1 ;;
  esac
}

if ! command -v cargo >/dev/null 2>&1 && [[ -x "${HOME:-}/.cargo/bin/cargo" ]]; then
  PATH="${HOME}/.cargo/bin:${PATH}"
  export PATH
fi
command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build lingtu_map_opt_core." >&2
  exit 2
}

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"

if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" \
        -p lingtu_map_opt_core --lib
  )
fi

if bool_on "${BUILD_TESTS}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" -p lingtu_map_opt_core
  )
fi

echo "lingtu_map_opt_core (${PROFILE_DIR}) ready"
