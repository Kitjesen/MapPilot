#!/usr/bin/env bash
# Build and test the pure-Rust saved-map optimizer tools (lt_pgo, lt_loop_verify).
# Zero C++ / GTSAM / PCL runtime dependencies.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${LINGTU_MAP_OPT_OUT_DIR:-${ROOT}/build/map_optimization}"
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
  echo "ERROR: cargo is required to build lt_pgo and lt_loop_verify." >&2
  exit 2
}

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

EXT=""
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*|Windows_NT) EXT=".exe" ;;
esac

TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"
mkdir -p "${OUT_DIR}"

if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" \
        -p lingtu_map_opt_core --bin lt_pgo --bin lt_loop_verify
  )
fi

PGO_BIN="${OUT_DIR}/lt_pgo${EXT}"
LOOP_VERIFY_BIN="${OUT_DIR}/lt_loop_verify${EXT}"
install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/lt_pgo${EXT}" "${PGO_BIN}"
install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/lt_loop_verify${EXT}" "${LOOP_VERIFY_BIN}"

if bool_on "${BUILD_TESTS}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" -p lingtu_map_opt_core
  )
fi

if [[ ! -x "${PGO_BIN}" ]]; then
  echo "ERROR: native saved-map optimizer is missing after build: ${PGO_BIN}" >&2
  exit 1
fi
if [[ ! -x "${LOOP_VERIFY_BIN}" ]]; then
  echo "ERROR: native loop verifier is missing after build: ${LOOP_VERIFY_BIN}" >&2
  exit 1
fi

echo "${PGO_BIN}"
echo "${LOOP_VERIFY_BIN}"
