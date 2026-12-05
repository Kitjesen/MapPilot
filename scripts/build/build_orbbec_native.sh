#!/usr/bin/env bash
set -euo pipefail

SDK_ROOT="${LINGTU_ORBBEC_SDK_ROOT:-build/deps/orbbec-sdk}"
if [[ ! -d "$SDK_ROOT/include/libobsensor" ]]; then
  echo "missing pure Orbbec SDK at $SDK_ROOT; run scripts/build/fetch_orbbec_sdk.sh" >&2
  exit 1
fi

SRC_DIR="${LINGTU_ORBBEC_NATIVE_SOURCE_DIR:-src/drivers/real/camera/native}"
IMPL_DIR="${LINGTU_ORBBEC_IMPL_SOURCE_DIR:-src/drivers/real/camera/impl/orbbec}"
CAPTURE_SRC="${LINGTU_ORBBEC_NATIVE_CAPTURE_SOURCE:-$SRC_DIR/capture_process.cpp}"
CAMERA_SRC="${LINGTU_ORBBEC_NATIVE_CAMERA_SOURCE:-$IMPL_DIR/camera.cpp}"
SDK_SRC="${LINGTU_ORBBEC_NATIVE_SDK_SOURCE:-$SRC_DIR/sdk.cpp}"
OUT_DIR="${LINGTU_ORBBEC_NATIVE_BUILD_DIR:-build/orbbec_native}"

case "$(uname -m)" in
  aarch64|arm64) SDK_ARCH="arm64" ;;
  x86_64|amd64) SDK_ARCH="x64" ;;
  *) echo "unsupported architecture: $(uname -m)" >&2; exit 1 ;;
esac

mkdir -p "$OUT_DIR"
if [[ -d "$SDK_ROOT/lib/$SDK_ARCH" ]]; then
  SDK_LIB="$SDK_ROOT/lib/$SDK_ARCH"
elif [[ -d "$SDK_ROOT/lib" ]]; then
  SDK_LIB="$SDK_ROOT/lib"
elif [[ -d "$SDK_ROOT/lib64" ]]; then
  SDK_LIB="$SDK_ROOT/lib64"
else
  echo "missing Orbbec SDK library directory under: $SDK_ROOT" >&2
  exit 1
fi
RUNTIME_LIB="$OUT_DIR/lib"
mkdir -p "$RUNTIME_LIB"

install_orbbec_runtime_lib() {
  local libs=("$SDK_LIB"/libOrbbecSDK.so*)
  if [[ ! -e "${libs[0]}" ]]; then
    echo "missing Orbbec SDK runtime library under: $SDK_LIB" >&2
    exit 1
  fi

  if command -v rsync >/dev/null 2>&1; then
    rsync -a --update "${libs[@]}" "$RUNTIME_LIB/"
    if [[ -d "$SDK_LIB/extensions" ]]; then
      rsync -a --update "$SDK_LIB/extensions" "$RUNTIME_LIB/"
    fi
  else
    cp -au "${libs[@]}" "$RUNTIME_LIB/"
    if [[ -d "$SDK_LIB/extensions" ]]; then
      cp -au "$SDK_LIB/extensions" "$RUNTIME_LIB/"
    fi
  fi

  if [[ ! -e "$RUNTIME_LIB/libOrbbecSDK.so" ]]; then
    local primary
    primary="$(find "$RUNTIME_LIB" -maxdepth 1 -type f -name 'libOrbbecSDK.so*' | sort -V | tail -n 1)"
    if [[ -z "$primary" ]]; then
      echo "failed to install Orbbec SDK runtime library" >&2
      exit 1
    fi
    if ! ln -sfn "$(basename "$primary")" "$RUNTIME_LIB/libOrbbecSDK.so" 2>/dev/null; then
      cp -f "$primary" "$RUNTIME_LIB/libOrbbecSDK.so"
    fi
  fi
}

install_orbbec_runtime_lib

if [[ -z "${LINGTU_PYTHON:-}" && -x .venv/bin/python ]]; then
  LINGTU_PYTHON=.venv/bin/python
fi
"${LINGTU_PYTHON:-python3}" scripts/build/settings.py config/system/settings \
  "$OUT_DIR/generated/lingtu/settings.hpp"

CXX_CMD=(c++)
if [[ "${LINGTU_USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
  CXX_CMD=(ccache c++)
fi
LD_FLAGS=()
if [[ "${LINGTU_FAST_LINKER:-1}" != "0" ]] && [[ "$(uname -s 2>/dev/null || echo)" == "Linux" ]]; then
  if command -v mold >/dev/null 2>&1; then
    LD_FLAGS+=(-fuse-ld=mold)
  elif command -v ld.lld >/dev/null 2>&1; then
    LD_FLAGS+=(-fuse-ld=lld)
  fi
fi

needs_compile=0
if [[ "${LINGTU_FORCE_REBUILD:-0}" == "1" || ! -x "$OUT_DIR/orbbec_capture" ]]; then
  needs_compile=1
else
  for dep in "$CAPTURE_SRC" "$SDK_SRC" "$CAMERA_SRC" "$OUT_DIR/generated/lingtu/settings.hpp"; do
    if [[ -f "$dep" && "$dep" -nt "$OUT_DIR/orbbec_capture" ]]; then
      needs_compile=1
      break
    fi
  done
  if [[ "$needs_compile" == "0" ]]; then
    for hdr_dir in "$SRC_DIR" "$IMPL_DIR"; do
      if find "$hdr_dir" -maxdepth 2 -type f \( -name '*.h' -o -name '*.hpp' \) -newer "$OUT_DIR/orbbec_capture" -print -quit | grep -q .; then
        needs_compile=1
        break
      fi
    done
  fi
fi

if [[ "$needs_compile" == "1" ]]; then
  "${CXX_CMD[@]}" -std=c++17 -O2 \
    -I"$OUT_DIR/generated" \
    -I"$SDK_ROOT/include" \
    -I"$SRC_DIR" \
    -I"$IMPL_DIR" \
    "$CAPTURE_SRC" \
    "$SDK_SRC" \
    "$CAMERA_SRC" \
    -L"$RUNTIME_LIB" \
    "${LD_FLAGS[@]}" \
    -Wl,-rpath,'$ORIGIN/lib:$ORIGIN/../lib' \
    -lOrbbecSDK \
    -o "$OUT_DIR/orbbec_capture"
  LD_LIBRARY_PATH="$PWD/$RUNTIME_LIB:${LD_LIBRARY_PATH:-}" "$OUT_DIR/orbbec_capture" --self-test >/dev/null
fi
echo "$OUT_DIR/orbbec_capture"
