#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${ROOT}/build/livox_sdk2_stream"
RUN_TESTS="${LINGTU_LIVOX_RUN_TESTS:-1}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  RUN_TESTS="0"
fi
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
TARGET_DIR="${LINGTU_LIVOX_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build livox_sdk2_stream." >&2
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
(
  cd "${ROOT}"
  if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${CARGO_ARGS[@]}" -p lingtu_livox_lidar --bin livox_sdk2_stream
  fi
  case "${RUN_TESTS}" in
    1|on|ON|true|TRUE|yes|YES)
      CARGO_TARGET_DIR="${TARGET_DIR}" \
        cargo test "${CARGO_ARGS[@]}" -p lingtu_livox_lidar
      ;;
  esac
)

BUILT_BIN="${TARGET_DIR}/${PROFILE_DIR}/livox_sdk2_stream"
BIN="${OUT_DIR}/livox_sdk2_stream"
[[ -x "${BUILT_BIN}" ]] || { echo "ERROR: cargo finished but binary is missing: ${BUILT_BIN}" >&2; exit 1; }
install -m 0755 "${BUILT_BIN}" "${BIN}"
[[ -x "${BIN}" ]] || { echo "ERROR: binary is missing: ${BIN}" >&2; exit 1; }
echo "${BIN}"
