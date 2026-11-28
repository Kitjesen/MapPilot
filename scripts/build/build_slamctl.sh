#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

BUILD_DIR="${LINGTU_SLAMCTL_BUILD_DIR:-${REPO_ROOT}/build/slam_core}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
TARGET_DIR="${CARGO_TARGET_DIR:-${REPO_ROOT}/build/cargo-target}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build slamctl." >&2
  exit 2
fi

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

mkdir -p "${BUILD_DIR}"
CARGO_TARGET_DIR="${TARGET_DIR}" \
  cargo build "${PROFILE_ARGS[@]}" \
    --manifest-path "${REPO_ROOT}/Cargo.toml" \
    -p lingtu_slam_rt \
    --bin slamctl

EXT=""
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*|Windows_NT) EXT=".exe" ;;
esac

SRC_BIN="${TARGET_DIR}/${PROFILE_DIR}/slamctl${EXT}"
if [[ ! -f "${SRC_BIN}" ]]; then
  echo "ERROR: build finished but slamctl binary is missing: ${SRC_BIN}" >&2
  exit 1
fi

install -m 0755 "${SRC_BIN}" "${BUILD_DIR}/slamctl${EXT}"
echo "${BUILD_DIR}/slamctl${EXT}"
