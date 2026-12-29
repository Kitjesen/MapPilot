#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${LINGTU_CAMERA_VIDEO_BUILD_DIR:-${ROOT}/build/camera_video}"
TARGET_DIR="${LINGTU_CAMERA_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build native camera video binaries." >&2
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
  if [[ "$(uname -s)" == "Linux" ]] && [[ "${LINGTU_SKIP_X264_CHECK:-0}" != "1" ]]; then
    if ! command -v pkg-config >/dev/null 2>&1 || ! pkg-config --exists x264 2>/dev/null; then
      echo "WARNING: libx264-dev not detected via pkg-config; install with 'sudo apt-get install -y libx264-dev' if building CPU x264 WebRTC encoding." >&2
    fi
  fi
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo build "${CARGO_ARGS[@]}" \
        -p lingtu_camera_rt --bin lingtu_camera_webrtc --bin lingtu_video_enc \
        -p lingtu_whep --bin lingtu_whep \
        --manifest-path "${ROOT}/Cargo.toml"
  )
fi

for bin in lingtu_camera_webrtc lingtu_video_enc lingtu_whep; do
  BUILT_BIN="${TARGET_DIR}/${PROFILE_DIR}/${bin}"
  if [[ ! -x "${BUILT_BIN}" ]]; then
    echo "ERROR: built ${bin} binary missing: ${BUILT_BIN}" >&2
    exit 1
  fi
  install -m 0755 "${BUILT_BIN}" "${OUT_DIR}/${bin}"
done

echo "${OUT_DIR}/lingtu_camera_webrtc"
echo "${OUT_DIR}/lingtu_video_enc"
echo "${OUT_DIR}/lingtu_whep"
