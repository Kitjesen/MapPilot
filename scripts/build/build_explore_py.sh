#!/usr/bin/env bash
# Build and install the lingtu_explore_kernel Python extension.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cmake_fast.sh"
SOURCE_DIR="${ROOT}/src/explore/cpp"
BUILD_DIR="${LINGTU_EXPLORE_PY_BUILD_DIR:-$(lingtu_wsl_ext4_build_dir explore_py "${SOURCE_DIR}/build_nb")}"
PYTHON="${PYTHON:-python3}"
JOBS="${LINGTU_BUILD_JOBS:-$(nproc 2>/dev/null || echo 4)}"

case "${1:-}" in
  "") ;;
  --clean) rm -rf -- "${BUILD_DIR}" ;;
  -h|--help)
    echo "Usage: bash scripts/build/build_explore_py.sh [--clean]"
    exit 0
    ;;
  *)
    echo "Unknown option: $1" >&2
    exit 2
    ;;
esac

command -v cmake >/dev/null 2>&1 || { echo "ERROR: cmake is required." >&2; exit 2; }
command -v "${PYTHON}" >/dev/null 2>&1 || { echo "ERROR: ${PYTHON} is required." >&2; exit 2; }
"${PYTHON}" - <<'PY'
import sysconfig
from pathlib import Path

header = Path(sysconfig.get_path("include") or "") / "Python.h"
if not header.is_file():
    raise SystemExit("ERROR: Python development headers are required.")
PY

lingtu_cmake_fast_args "${BUILD_DIR}"
if lingtu_cmake_needs_configure "${BUILD_DIR}" \
  "CMAKE_BUILD_TYPE=Release" \
  "LINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS=ON" \
  "LINGTU_EXPLORE_CPP_WITH_DDS=ON"; then
  cmake -S "${SOURCE_DIR}" -B "${BUILD_DIR}" \
    "${LINGTU_CMAKE_FAST_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DLINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS=ON \
    -DLINGTU_EXPLORE_CPP_WITH_DDS=ON \
    ${LINGTU_ZENOH_BUS_TARGET_DIR:+-DLINGTU_ZENOH_BUS_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR}"}
fi
cmake --build "${BUILD_DIR}" --target lingtu_explore_kernel --parallel "${JOBS}"

MODULE="$(find "${BUILD_DIR}" -type f -name 'lingtu_explore_kernel*.so' -print -quit)"
if [[ -z "${MODULE}" ]]; then
  echo "ERROR: lingtu_explore_kernel shared library was not produced." >&2
  exit 1
fi
find "${ROOT}/src" -maxdepth 1 \( -type f -o -type l \) \
  -name 'lingtu_explore_kernel*.so' -delete
cp -f -- "${MODULE}" "${ROOT}/src/$(basename "${MODULE}")"

PYTHONPATH="${ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}" "${PYTHON}" - <<'PY'
import lingtu_explore_kernel as kernel

assert kernel.TarePolicy
assert kernel.TarePolicyConfig
assert kernel.Grid2D
print(f"lingtu_explore_kernel ready (DDS={kernel.HAS_DDS})")
PY
