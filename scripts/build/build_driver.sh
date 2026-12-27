#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${ROOT}/build/driver"
BACKEND="${LINGTU_DRIVER_BACKEND:?set LINGTU_DRIVER_BACKEND to doso or go2}"
case "${BACKEND}" in
  doso|go2) ;;
  *)
    echo "ERROR: LINGTU_DRIVER_BACKEND must be doso or go2; got '${BACKEND}'" >&2
    exit 2
    ;;
esac

RUN_TESTS="${LINGTU_DRIVER_RUN_TESTS:-1}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  RUN_TESTS="0"
fi
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
TARGET_DIR="${LINGTU_DRIVER_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build lingtu_driver." >&2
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
if [[ "${BACKEND}" == "go2" ]]; then
  export LINGTU_UNITREE_SDK2_PREFIX="${LINGTU_UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}"
  export LD_LIBRARY_PATH="${LINGTU_UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  CARGO_ARGS+=(--features go2)
fi

TARGET_TRIPLE="${CARGO_BUILD_TARGET:-}"
IS_CROSS="0"
HAS_RUNNER="0"
RUNNER_VAR=""
if [[ -n "${TARGET_TRIPLE}" ]]; then
  HOST_TRIPLE="$(rustc -vV 2>/dev/null | sed -n 's/^host: //p' || true)"
  if [[ -z "${HOST_TRIPLE}" || "${TARGET_TRIPLE}" != "${HOST_TRIPLE}" ]]; then
    IS_CROSS="1"
    RUNNER_VAR="CARGO_TARGET_$(printf '%s' "${TARGET_TRIPLE}" | tr 'a-z-' 'A-Z_')_RUNNER"
    if [[ -n "${!RUNNER_VAR:-}" ]]; then
      HAS_RUNNER="1"
    fi
  fi
fi

mkdir -p "${OUT_DIR}"
(
  cd "${ROOT}"
  if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${CARGO_ARGS[@]}" -p lingtu_motion_core_rs --bin lingtu_driver
  fi
  case "${RUN_TESTS}" in
    1|on|ON|true|TRUE|yes|YES)
      if [[ "${IS_CROSS}" == "1" && "${HAS_RUNNER}" == "0" ]]; then
        echo "NOTE: skipping host cargo test for cross-target ${TARGET_TRIPLE} (set ${RUNNER_VAR} to enable)" >&2
      else
        CARGO_TARGET_DIR="${TARGET_DIR}" \
          cargo test "${CARGO_ARGS[@]}" -p lingtu_motion_core_rs
      fi
      ;;
  esac
)

if [[ -n "${TARGET_TRIPLE}" ]]; then
  BUILT_BIN="${TARGET_DIR}/${TARGET_TRIPLE}/${PROFILE_DIR}/lingtu_driver"
else
  BUILT_BIN="${TARGET_DIR}/${PROFILE_DIR}/lingtu_driver"
fi
BIN="${OUT_DIR}/lingtu_driver"
[[ -x "${BUILT_BIN}" ]] || { echo "ERROR: cargo finished but driver binary is missing: ${BUILT_BIN}" >&2; exit 1; }
install -m 0755 "${BUILT_BIN}" "${BIN}"
[[ -x "${BIN}" ]] || { echo "ERROR: driver binary is missing: ${BIN}" >&2; exit 1; }
echo "${BIN} (${BACKEND})"
