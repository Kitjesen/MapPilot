#!/usr/bin/env bash
# Build the pure-Rust LingTu Gateway Server binary (lingtu_gateway).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="${LINGTU_GATEWAY_BUILD_DIR:-${ROOT}/build/gateway_rt}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_TESTS="${LINGTU_GATEWAY_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi
BIN_OUT="${BUILD_DIR}/lingtu_gateway"

if ! command -v cargo >/dev/null 2>&1 && [[ -x "${HOME:-}/.cargo/bin/cargo" ]]; then
  PATH="${HOME}/.cargo/bin:${PATH}"
  export PATH
fi
command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build lingtu_gateway." >&2
  exit 2
}

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

OFFLINE_ARGS=()
if [[ "${LINGTU_CARGO_OFFLINE:-0}" == "1" ]]; then
  OFFLINE_ARGS=(--offline)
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
    cargo build "${OFFLINE_ARGS[@]}" "${PROFILE_ARGS[@]}" -p lingtu_gateway --bin lingtu_gateway
)

install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/lingtu_gateway${EXT}" "${BIN_OUT}${EXT}"

if [[ ! -x "${BIN_OUT}${EXT}" ]]; then
  echo "ERROR: lingtu_gateway binary missing after build: ${BIN_OUT}${EXT}" >&2
  exit 1
fi

if [[ -z "${EXT}" ]] && command -v ldd >/dev/null 2>&1; then
  if ldd "${BIN_OUT}" | grep -Eq 'libpython|libddsc|libpcl_|libvtk'; then
    echo "ERROR: pure-Rust lingtu_gateway must not link libpython/CycloneDDS/PCL/VTK: ${BIN_OUT}" >&2
    exit 1
  fi
fi

case "${BUILD_TESTS,,}" in
  1|on|true|yes)
    (
      cd "${ROOT}"
      CARGO_TARGET_DIR="${TARGET_DIR}" \
        cargo test "${OFFLINE_ARGS[@]}" "${PROFILE_ARGS[@]}" -p lingtu_gateway
    )
    ;;
esac

echo "${BIN_OUT}${EXT}"
