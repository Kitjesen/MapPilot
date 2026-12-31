#!/usr/bin/env bash
# Build native TensorRT C++ shared library for GlassRecon .engine inference on Jetson/Linux.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SRC="${ROOT}/src/perception/glass_trt.cpp"
OUT="${1:-${ROOT}/build/liblingtu_glass_trt.so}"
mkdir -p "$(dirname "${OUT}")"

CXX="${CXX:-g++}"
ARCH="$(uname -m)"
TRT_INC="${TRT_INCLUDE_DIR:-/usr/include/${ARCH}-linux-gnu}"
CUDA_INC="${CUDA_INCLUDE_DIR:-/usr/local/cuda/include}"
TRT_LIB="${TRT_LIB_DIR:-/usr/lib/${ARCH}-linux-gnu}"
CUDA_LIB="${CUDA_LIB_DIR:-/usr/local/cuda/lib64}"

"${CXX}" -O3 -std=c++17 -shared -fPIC \
  -I"${TRT_INC}" -I"${CUDA_INC}" \
  "${SRC}" \
  -L"${TRT_LIB}" -L"${CUDA_LIB}" \
  -lnvinfer -lcudart \
  -o "${OUT}"

echo "${OUT}"
