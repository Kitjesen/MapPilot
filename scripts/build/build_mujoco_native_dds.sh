#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="${LINGTU_MUJOCO_ADAPTER_BUILD_DIR:-${ROOT}/build/mujoco_native_dds}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
MANIFEST="${ROOT}/src/kernels/sim/sim_adapters/Cargo.toml"
TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build lingtu_sim_adapters." >&2
  exit 2
fi
if [[ ! -f "${MANIFEST}" ]]; then
  echo "ERROR: pure-Rust MuJoCo adapter manifest is missing: ${MANIFEST}" >&2
  exit 1
fi

PROFILE_ARGS=(--release)
PROFILE_DIR="release"
if [[ "${BUILD_TYPE}" == "Debug" || "${BUILD_TYPE}" == "debug" ]]; then
  PROFILE_ARGS=()
  PROFILE_DIR="debug"
fi

BINARIES=(
  lingtu_mujoco_driver_bridge
  lingtu_mujoco_sensor_publisher
  lingtu_truth_odom_publisher
  lingtu_imu_publisher
  lingtu_gnss_publisher
  lingtu_mujoco_cmd_vel_tap
  sensor_topic_rate_probe
)

mkdir -p "${BUILD_DIR}"

(
  cd "${ROOT}"
  CARGO_TARGET_DIR="${TARGET_DIR}" \
    cargo build "${PROFILE_ARGS[@]}" --locked \
      --manifest-path "${MANIFEST}" \
      --bins
)

OUT_DIR="${TARGET_DIR}/${PROFILE_DIR}"
BIN_EXT=""
if [[ -f "${OUT_DIR}/lingtu_mujoco_driver_bridge.exe" && ! -f "${OUT_DIR}/lingtu_mujoco_driver_bridge" ]]; then
  BIN_EXT=".exe"
fi

for bin_name in "${BINARIES[@]}"; do
  SRC_BIN="${OUT_DIR}/${bin_name}${BIN_EXT}"
  if [[ ! -f "${SRC_BIN}" ]]; then
    echo "ERROR: pure-Rust MuJoCo adapter binary missing: ${SRC_BIN}" >&2
    exit 1
  fi
  install -m 0755 "${SRC_BIN}" "${BUILD_DIR}/${bin_name}${BIN_EXT}"
done

if [[ "${LINGTU_SKIP_TESTS:-0}" != "1" ]]; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${TARGET_DIR}" \
      cargo test "${PROFILE_ARGS[@]}" -p lingtu_sim_adapters --locked
  )
fi

printf 'Built 7 pure-Rust lingtu_sim_adapters binaries in %s\n' "${BUILD_DIR}"
