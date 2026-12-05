#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_GNSS_DDS_BUILD_DIR:-${ROOT}/build/gnss_dds}"
CRATE_MANIFEST="${ROOT}/src/kernels/drivers/gnss/Cargo.toml"
TARGET_DIR="${LINGTU_GNSS_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build lingtu_gnss_dds." >&2
  exit 2
fi

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

mkdir -p "${BUILD_DIR}"

(
  cd "${ROOT}"
  if [[ "${LINGTU_GNSS_RUN_TESTS:-0}" == "1" || "${BUILD_TESTING:-OFF}" == "ON" ]]; then
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_gnss_dds
  fi

  if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_gnss_dds --bin lingtu_gnss_dds
  fi
)

BUILT_BIN="${TARGET_DIR}/${PROFILE_DIR}/lingtu_gnss_dds"
BIN="${BUILD_DIR}/lingtu_gnss_dds"
if [[ ! -x "${BUILT_BIN}" ]]; then
  echo "ERROR: cargo finished but native GNSS binary is missing: ${BUILT_BIN}" >&2
  exit 1
fi

install -m 0755 "${BUILT_BIN}" "${BIN}"
if [[ ! -x "${BIN}" ]]; then
  echo "ERROR: build finished but native GNSS DDS publisher is missing: ${BIN}" >&2
  exit 1
fi

echo "${BIN}"
