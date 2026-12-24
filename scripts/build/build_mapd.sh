#!/usr/bin/env bash
# Build the pure-Rust Zenoh maps runtime (mapd, lingtu-mapctl) and prune tool.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_MAPD_BUILD_DIR:-${ROOT}/build/maps}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"
BUILD_TESTS="${LINGTU_MAPS_BUILD_TESTS:-ON}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  BUILD_TESTS="OFF"
fi
MAPD="${BUILD_DIR}/mapd"
MAPCTL="${BUILD_DIR}/lingtu-mapctl"
PRUNE_BUILD_DIR="${LINGTU_PRUNE_BUILD_DIR:-${ROOT}/build/prune}"
PRUNE="${PRUNE_BUILD_DIR}/prune"

if ! command -v cargo >/dev/null 2>&1 && [[ -x "${HOME:-}/.cargo/bin/cargo" ]]; then
  PATH="${HOME}/.cargo/bin:${PATH}"
  export PATH
fi
command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo is required to build mapd and lingtu-mapctl." >&2
  exit 2
}

LINGTU_PRUNE_BUILD_DIR="${PRUNE_BUILD_DIR}" \
LINGTU_BUILD_JOBS="${JOBS}" \
CMAKE_BUILD_TYPE="${BUILD_TYPE}" \
  bash "${ROOT}/scripts/build/build_prune.sh"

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
if [[ -z "${EXT}" ]]; then
  if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}"; then
    (
      cd "${ROOT}"
      CARGO_TARGET_DIR="${TARGET_DIR}" \
        cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_maps_rt --bin mapd
    )
  fi
  install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/mapd" "${MAPD}"
  ln -f "${MAPD}" "${MAPCTL}"
else
  if ! lingtu_cargo_can_skip "${TARGET_DIR}" "${PROFILE_DIR}" 1; then
    (
      cd "${ROOT}"
      CARGO_TARGET_DIR="${TARGET_DIR}" \
        cargo build "${PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_maps_rt --bins
    )
  fi
  install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/mapd${EXT}" "${MAPD}${EXT}"
  install -m 0755 "${TARGET_DIR}/${PROFILE_DIR}/lingtu-mapctl${EXT}" "${MAPCTL}${EXT}"
fi

if [[ ! -x "${MAPD}${EXT}" ]]; then
  echo "ERROR: native maps runtime is missing after build: ${MAPD}${EXT}" >&2
  exit 1
fi
if [[ ! -x "${MAPCTL}${EXT}" ]]; then
  echo "ERROR: native map control CLI is missing after build: ${MAPCTL}${EXT}" >&2
  exit 1
fi
if [[ ! -x "${PRUNE}${EXT}" ]]; then
  echo "ERROR: native map prune runtime is missing after build: ${PRUNE}${EXT}" >&2
  exit 1
fi

if [[ -z "${EXT}" ]] && command -v ldd >/dev/null 2>&1; then
  for bin in "${MAPD}" "${PRUNE}"; do
    if ldd "${bin}" | grep -Eq 'libddsc|libpcl_|libvtk'; then
      echo "ERROR: pure-Rust maps binary must not link CycloneDDS/PCL/VTK: ${bin}" >&2
      exit 1
    fi
  done
fi

case "${BUILD_TESTS,,}" in
  1|on|true|yes)
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" \
        --manifest-path "${ROOT}/src/kernels/maps/maps_rt/Cargo.toml"
    ;;
esac

echo "${MAPD}${EXT}"
echo "${MAPCTL}${EXT}"
echo "${PRUNE}${EXT}"
