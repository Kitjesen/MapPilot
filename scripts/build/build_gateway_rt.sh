#!/usr/bin/env bash
# Build the pure-Rust LingTu Gateway Server binary (lingtu_gateway).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ -f "${ROOT}/scripts/build/rust_env.sh" ]]; then
  # shellcheck source=scripts/build/rust_env.sh
  source "${ROOT}/scripts/build/rust_env.sh"
fi
# shellcheck source=scripts/build/cargo_fast.sh
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env

BUILD_DIR="${LINGTU_GATEWAY_BUILD_DIR:-${ROOT}/build/gateway_rt}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_TESTS="${LINGTU_GATEWAY_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi
BIN_OUT="${BUILD_DIR}/lingtu_gateway"

command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build lingtu_gateway." >&2
  exit 2
}

CARGO_PROFILE="${LINGTU_CARGO_PROFILE:-}"
if [[ -n "${CARGO_PROFILE}" ]]; then
  case "${CARGO_PROFILE}" in
    debug|dev)
      PROFILE_ARGS=()
      PROFILE_DIR="debug"
      ;;
    release)
      PROFILE_ARGS=(--release)
      PROFILE_DIR="release"
      ;;
    *)
      PROFILE_ARGS=(--profile "${CARGO_PROFILE}")
      PROFILE_DIR="${CARGO_PROFILE}"
      ;;
  esac
elif [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
elif [[ "${BUILD_TYPE}" == "Field" || "${BUILD_TYPE}" == "field" ]]; then
  PROFILE_ARGS=(--profile field)
  PROFILE_DIR="field"
else
  PROFILE_ARGS=(--release)
  PROFILE_DIR="release"
fi

EXT=""
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*|Windows_NT) EXT=".exe" ;;
esac

mkdir -p "${BUILD_DIR}"
TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"
if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${LINGTU_CARGO_COMMON_ARGS[@]}" "${PROFILE_ARGS[@]}" -p lingtu_gateway --bin lingtu_gateway
  )
fi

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
        cargo test "${LINGTU_CARGO_COMMON_ARGS[@]}" "${PROFILE_ARGS[@]}" -p lingtu_gateway
    )
    ;;
esac

echo "${BIN_OUT}${EXT}"
