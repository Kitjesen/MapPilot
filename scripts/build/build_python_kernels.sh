#!/usr/bin/env bash
# Build portable Rust cdylib kernels consumed by the Python Host/Gateway runtime.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
OUT_DIR="${LINGTU_PYTHON_KERNELS_OUT_DIR:-${ROOT}/build/kernels}"
CARGO_TARGET_BASE="${CARGO_TARGET_DIR:-${ROOT}/build/cargo-target}"

if ! command -v cargo >/dev/null 2>&1; then
  echo "WARN: cargo not found; skipping optional Python Rust kernel acceleration build." >&2
  exit 0
fi

mkdir -p "${OUT_DIR}"

target_dir="${CARGO_TARGET_BASE}"
if ! lingtu_cargo_can_skip "${target_dir}" "release"; then
  (
    cd "${ROOT}"
    CARGO_TARGET_DIR="${target_dir}" \
      cargo build --release "${LINGTU_CARGO_COMMON_ARGS[@]}" --lib \
        -p lingtu_pointcloud_codec \
        -p lingtu_vision_core \
        -p lingtu_zenoh_bus
  )
fi

for crate_name in pointcloud_codec vision_core zenoh_bus; do
  for lib_file in \
    "${target_dir}/release/"*"${crate_name}"*.so \
    "${target_dir}/release/"*"${crate_name}"*.dylib \
    "${target_dir}/release/"*"${crate_name}"*.dll; do
    if [[ -f "${lib_file}" ]]; then
      install -m 0755 "${lib_file}" "${OUT_DIR}/$(basename "${lib_file}")"
    fi
  done
done

if [[ -f "${OUT_DIR}/liblingtu_vision_core.so" ]]; then
  ln -f "${OUT_DIR}/liblingtu_vision_core.so" "${OUT_DIR}/lingtu_vision_core.so"
fi

echo "${OUT_DIR}"
