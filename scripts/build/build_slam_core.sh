#!/usr/bin/env bash
# Build the pure-Rust Zenoh SLAM runtime (slamd, slamctl) via Cargo.
# Zero PCL / GTSAM / Eigen / yaml-cpp / CycloneDDS runtime dependencies.

set -euo pipefail

for deprecated_var in \
  LINGTU_SLAM_BUILD_CPP_DDS_RUNTIME \
  LINGTU_SLAM_BUILD_CYCLONE_DDS_RUNTIME \
  LINGTU_SLAM_WITH_FASTLIO2 \
  LINGTU_SLAM_FASTLIO2; do
  if [[ -v "$deprecated_var" ]]; then
    if [[ "$deprecated_var" == "LINGTU_SLAM_WITH_FASTLIO2" || "$deprecated_var" == "LINGTU_SLAM_FASTLIO2" ]]; then
      replacement_var="LINGTU_SLAM_LTLIO"
    else
      replacement_var="LINGTU_SLAM_BUILD_DDS_RUNTIME"
    fi
    echo "ERROR: $deprecated_var was removed; use $replacement_var instead." >&2
    exit 2
  fi
done

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${LINGTU_SLAM_OUT_DIR:-${ROOT}/build/slam_core}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
BUILD_DDS_RUNTIME="${LINGTU_SLAM_BUILD_DDS_RUNTIME:-ON}"
SLAM_BUILD_TESTS="${LINGTU_SLAM_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  SLAM_BUILD_TESTS="OFF"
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
  echo "ERROR: cargo is required to build slamd and slamctl." >&2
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

if bool_on "${BUILD_DDS_RUNTIME}"; then
  BIN="${OUT_DIR}/slamd${EXT}"
  CONTROL_BIN="${OUT_DIR}/slamctl${EXT}"
  if [[ -z "${EXT}" ]]; then
    if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
      (
        cd "${ROOT}"
        CARGO_TARGET_DIR="${TARGET_DIR}" \
          cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_slam_rt --bin slamd
      )
    fi
    install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/slamd" "${BIN}"
    ln -f "${BIN}" "${CONTROL_BIN}"
  else
    if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}" 1; then
      (
        cd "${ROOT}"
        CARGO_TARGET_DIR="${TARGET_DIR}" \
          cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_slam_rt --bin slamd --bin slamctl
      )
    fi
    install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/slamd${EXT}" "${BIN}"
    install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/slamctl${EXT}" "${CONTROL_BIN}"
  fi

  if [[ ! -x "${BIN}" ]]; then
    echo "ERROR: build finished but native SLAM DDS runtime is missing: ${BIN}" >&2
    echo "Rebuild with: LINGTU_SLAM_BUILD_DDS_RUNTIME=ON bash scripts/build/build_slam_core.sh" >&2
    exit 1
  fi
  if [[ ! -x "${CONTROL_BIN}" ]]; then
    echo "ERROR: build finished but native SLAM control tool is missing: ${CONTROL_BIN}" >&2
    exit 1
  fi

  if [[ -z "${EXT}" ]] && command -v ldd >/dev/null 2>&1; then
    if ldd "${BIN}" | grep -Eq 'libddsc|libpcl_|libgtsam|libstdc\+\+'; then
      echo "ERROR: pure-Rust SLAM binary must not link CycloneDDS/PCL/GTSAM/libstdc++: ${BIN}" >&2
      ldd "${BIN}" >&2
      exit 1
    fi
  fi
fi

if bool_on "${SLAM_BUILD_TESTS}"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" -p lingtu_slam_rt
  )
fi

if bool_on "${BUILD_DDS_RUNTIME}"; then
  echo "${OUT_DIR}/slamd${EXT}"
  echo "${OUT_DIR}/slamctl${EXT}"
fi
