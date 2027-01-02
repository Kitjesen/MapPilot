#!/usr/bin/env bash
# Build the pure-Rust Zenoh surface semantics daemon (surfaced).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_SURFACE_BUILD_DIR:-${ROOT}/build/surface}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_TESTS="${LINGTU_SURFACE_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi

if ! command -v cargo >/dev/null 2>&1 && [[ -x "${HOME:-}/.cargo/bin/cargo" ]]; then
  PATH="${HOME}/.cargo/bin:${PATH}"
  export PATH
fi
command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build surfaced." >&2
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

mkdir -p "${BUILD_DIR}"
TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"
(
  cd "${ROOT}"
  CARGO_TARGET_DIR="${TARGET_DIR}" \
    cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_surface_rt --bin surfaced
)

OUT_BIN="${BUILD_DIR}/surfaced${EXT}"
install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/surfaced${EXT}" "${OUT_BIN}"
if [[ ! -x "${OUT_BIN}" ]]; then
  echo "ERROR: native surfaced binary is missing after build: ${OUT_BIN}" >&2
  exit 1
fi

case "${BUILD_TESTS,,}" in
  1|on|true|yes)
    (
      cd "${ROOT}"
      CARGO_TARGET_DIR="${TARGET_DIR}" \
        cargo test "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_surface_rt
    )
    ;;
esac

echo "${OUT_BIN}"
