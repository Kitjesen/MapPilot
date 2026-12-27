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

LIBS_CHANGED=0
install_orbbec_runtime_lib() {
  local libs=("$SDK_LIB"/libOrbbecSDK.so*)
  if [[ ! -e "${libs[0]}" ]]; then
    echo "missing Orbbec SDK runtime library under: $SDK_LIB" >&2
    exit 1
  fi

  # Remove stale versioned libraries left by a different SDK version so upgrades
  # and downgrades mirror the selected SDK authoritatively.
  local existing base
  for existing in "$RUNTIME_LIB"/libOrbbecSDK.so*; do
    [[ -e "$existing" || -L "$existing" ]] || continue
    base="$(basename "$existing")"
    if [[ ! -e "$SDK_LIB/$base" && ! -L "$SDK_LIB/$base" ]]; then
      if [[ "$base" == "libOrbbecSDK.so" && -L "$existing" ]]; then
        continue
      fi
      rm -f -- "$existing"
      LIBS_CHANGED=1
    fi
  done

  if command -v rsync >/dev/null 2>&1; then
    local diff_out
    diff_out="$(rsync -a --itemize-changes "${libs[@]}" "$RUNTIME_LIB/")"
    [[ -n "$diff_out" ]] && LIBS_CHANGED=1
    if [[ -d "$SDK_LIB/extensions" ]]; then
      mkdir -p "$RUNTIME_LIB/extensions"
      diff_out="$(rsync -a --delete --itemize-changes "$SDK_LIB/extensions/" "$RUNTIME_LIB/extensions/")"
      [[ -n "$diff_out" ]] && LIBS_CHANGED=1
    elif [[ -d "$RUNTIME_LIB/extensions" ]]; then
      rm -rf -- "$RUNTIME_LIB/extensions"
      LIBS_CHANGED=1
    fi
  else
    rm -rf -- "$RUNTIME_LIB/extensions"
    cp -a "${libs[@]}" "$RUNTIME_LIB/"
    if [[ -d "$SDK_LIB/extensions" ]]; then
      cp -a "$SDK_LIB/extensions" "$RUNTIME_LIB/"
    fi
    LIBS_CHANGED=1
  fi

  if [[ ! -e "$SDK_LIB/libOrbbecSDK.so" && ! -L "$SDK_LIB/libOrbbecSDK.so" ]]; then
    local primary
    primary="$(find "$RUNTIME_LIB" -maxdepth 1 -type f -name 'libOrbbecSDK.so*' | sort -V | tail -n 1)"
    if [[ -z "$primary" ]]; then
      echo "failed to install Orbbec SDK runtime library" >&2
      exit 1
    fi
    local primary_base target_now=""
    primary_base="$(basename "$primary")"
    if [[ -L "$RUNTIME_LIB/libOrbbecSDK.so" ]]; then
      target_now="$(readlink "$RUNTIME_LIB/libOrbbecSDK.so" || true)"
    fi
    if [[ "$target_now" != "$primary_base" ]]; then
      if ! ln -sfn "$primary_base" "$RUNTIME_LIB/libOrbbecSDK.so" 2>/dev/null; then
        cp -f "$primary" "$RUNTIME_LIB/libOrbbecSDK.so"
      fi
      LIBS_CHANGED=1
    fi
  fi
}

install_orbbec_runtime_lib

if [[ -z "${LINGTU_PYTHON:-}" && -x .venv/bin/python ]]; then
  LINGTU_PYTHON=.venv/bin/python
fi
PY_BIN="${LINGTU_PYTHON:-python3}"
"$PY_BIN" scripts/build/settings.py config/system/settings \
  "$OUT_DIR/generated/lingtu/settings.hpp"

CXX_BIN="${CXX:-c++}"
CXX_CMD=("$CXX_BIN")
if [[ "${LINGTU_USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
  CXX_CMD=(ccache "$CXX_BIN")
fi
LD_FLAGS=()
if [[ "${LINGTU_FAST_LINKER:-1}" != "0" ]] && [[ "$(uname -s 2>/dev/null || echo)" == "Linux" ]]; then
  _cc_major="$("$CXX_BIN" -dumpversion 2>/dev/null | cut -d. -f1 || true)"
  if command -v mold >/dev/null 2>&1 && [[ "$_cc_major" =~ ^[0-9]+$ ]] && (( _cc_major >= 12 )); then
    LD_FLAGS+=(-fuse-ld=mold)
  elif command -v mold >/dev/null 2>&1 && [[ -x /usr/libexec/mold/ld ]]; then
    LD_FLAGS+=(-B/usr/libexec/mold)
  elif command -v ld.lld >/dev/null 2>&1; then
    LD_FLAGS+=(-fuse-ld=lld)
  fi
fi

OBJ_DIR="$OUT_DIR/obj"
mkdir -p "$OBJ_DIR"

SDK_STAMP_FILE="$OBJ_DIR/.sdk_stamp"
SDK_STAMP_VALUE="$SDK_ROOT"
if [[ -f "$SDK_ROOT/.lingtu-orbbec-sdk" ]]; then
  SDK_STAMP_VALUE+=$'\n'"$(cat "$SDK_ROOT/.lingtu-orbbec-sdk")"
fi
if [[ ! -f "$SDK_STAMP_FILE" ]] || [[ "$(cat "$SDK_STAMP_FILE")" != "$SDK_STAMP_VALUE" ]]; then
  LINGTU_FORCE_REBUILD=1
  printf '%s' "$SDK_STAMP_VALUE" > "$SDK_STAMP_FILE"
fi

tu_needs_compile() {
  local src="$1"
  local obj="$2"
  local dep="$3"
  if [[ "${LINGTU_FORCE_REBUILD:-0}" == "1" || ! -f "$obj" || ! -f "$dep" ]]; then
    return 0
  fi
  "$PY_BIN" - "$src" "$obj" "$dep" <<'PY'
from pathlib import Path
import re
import sys

src, obj, dep = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
obj_mtime = obj.stat().st_mtime_ns
if not src.exists() or src.stat().st_mtime_ns > obj_mtime:
    raise SystemExit(0)

text = dep.read_text(encoding="utf-8", errors="replace").replace("\\\r\n", " ").replace("\\\n", " ")
_, _, rhs = text.partition(":")
tokens = re.findall(r"(?:\\.|[^\s])+", rhs)
for raw in tokens:
    prereq = Path(raw.replace("\\ ", " "))
    if not prereq.exists() or prereq.stat().st_mtime_ns > obj_mtime:
        raise SystemExit(0)
raise SystemExit(1)
PY
}

# Compile per translation unit with depfiles so ccache hits cleanly and every
# SDK/project header change (including $SDK_ROOT/include) triggers a rebuild.
ANY_OBJ_REBUILT=0
compile_tu() {
  local name="$1"
  local src="$2"
  local obj="$OBJ_DIR/${name}.o"
  local dep="$OBJ_DIR/${name}.d"
  if tu_needs_compile "$src" "$obj" "$dep"; then
    "${CXX_CMD[@]}" -std=c++17 -O2 \
      -I"$OUT_DIR/generated" \
      -I"$SDK_ROOT/include" \
      -I"$SRC_DIR" \
      -I"$IMPL_DIR" \
      -MMD -MF "$dep" \
      -c "$src" \
      -o "$obj"
    ANY_OBJ_REBUILT=1
  fi
}

compile_tu capture_process "$CAPTURE_SRC"
compile_tu sdk "$SDK_SRC"
compile_tu camera "$CAMERA_SRC"

NEED_LINK=0
if [[ "$ANY_OBJ_REBUILT" == "1" || "$LIBS_CHANGED" == "1" || "${LINGTU_FORCE_REBUILD:-0}" == "1" || ! -x "$OUT_DIR/orbbec_capture" ]]; then
  NEED_LINK=1
fi

if [[ "$NEED_LINK" == "1" ]]; then
  "$CXX_BIN" -std=c++17 -O2 \
    "$OBJ_DIR/capture_process.o" \
    "$OBJ_DIR/sdk.o" \
    "$OBJ_DIR/camera.o" \
    -L"$RUNTIME_LIB" \
    "${LD_FLAGS[@]}" \
    -Wl,-rpath,'$ORIGIN/lib:$ORIGIN/../lib' \
    -lOrbbecSDK \
    -o "$OUT_DIR/orbbec_capture"
  LD_LIBRARY_PATH="$PWD/$RUNTIME_LIB:${LD_LIBRARY_PATH:-}" "$OUT_DIR/orbbec_capture" --self-test >/dev/null
fi
echo "$OUT_DIR/orbbec_capture"
