#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${LINGTU_CAMERA_DDS_BUILD_DIR:-${ROOT}/build/camera_dds}"
TARGET_DIR="${LINGTU_CAMERA_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build lingtu_camera_dds." >&2
  exit 2
fi

CARGO_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  CARGO_ARGS=()
  PROFILE_DIR="debug"
fi
if [[ "${LINGTU_CARGO_OFFLINE:-0}" == "1" ]]; then
  CARGO_ARGS+=(--offline)
fi
if [[ -n "${LINGTU_BUILD_JOBS:-}" ]]; then
  CARGO_ARGS+=(--jobs "${LINGTU_BUILD_JOBS}")
fi

mkdir -p "${OUT_DIR}"
if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${CARGO_ARGS[@]}" -p lingtu_camera_rt --bin lingtu_camera_dds \
        --manifest-path "${ROOT}/Cargo.toml"
  )
fi

BUILT_BIN="${TARGET_DIR}/${PROFILE_DIR}/lingtu_camera_dds"
BIN="${OUT_DIR}/lingtu_camera_dds"
if [[ ! -x "${BUILT_BIN}" ]]; then
  echo "ERROR: cargo finished but native camera DDS publisher is missing: ${BUILT_BIN}" >&2
  exit 1
fi
install -m 0755 "${BUILT_BIN}" "${BIN}"

if [[ ! -x "${BIN}" ]]; then
  echo "ERROR: build finished but native camera DDS publisher is missing: ${BIN}" >&2
  echo "Rebuild with: bash scripts/build/build_camera_dds.sh" >&2
  exit 1
fi

echo "${BIN}"
