#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_DDS_PROBE_BUILD_DIR:-$ROOT/build/dds_probe}"
ZENOH_CRATE_DIR="$ROOT/src/kernels/transport/zenoh_bus"
ZENOH_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR:-${CARGO_TARGET_DIR:-$ROOT/build/cargo-target}}"

if [ -x "$HOME/.cargo/bin/cargo" ]; then
  export PATH="$HOME/.cargo/bin:$PATH"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build lingtu_dds_probe." >&2
  exit 2
fi

mkdir -p "$BUILD_DIR"

if ! lingtu_cargo_can_skip "$ZENOH_TARGET_DIR" "release"; then
  (
    cd "$ROOT"
    CARGO_TARGET_DIR="$ZENOH_TARGET_DIR" \
      cargo build --release "${LINGTU_CARGO_COMMON_ARGS[@]}" -p lingtu_zenoh_bus --bin lingtu_dds_probe
  )
fi

BIN="$ZENOH_TARGET_DIR/release/lingtu_dds_probe"
if [ ! -x "$BIN" ]; then
  echo "ERROR: build finished but lingtu_dds_probe binary is missing: $BIN" >&2
  exit 1
fi

install -m 0755 "$BIN" "$BUILD_DIR/lingtu_dds_probe"
echo "$BUILD_DIR/lingtu_dds_probe"
