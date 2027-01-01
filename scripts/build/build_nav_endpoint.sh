#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "${ROOT}/scripts/build/cargo_fast.sh"
lingtu_cargo_fast_env
BUILD_DIR="${LINGTU_NAV_ENDPOINT_BUILD_DIR:-$ROOT/build/nav_endpoint}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
RUN_TESTS="${LINGTU_NAV_ENDPOINT_RUN_TESTS:-${LINGTU_NAV_CPP_BUILD_TESTS:-ON}}"
if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
  RUN_TESTS="OFF"
fi

ROOT="$(realpath -m -- "$ROOT")"
BUILD_DIR="$(realpath -m -- "$BUILD_DIR")"

if ! command -v cargo >/dev/null 2>&1 && [[ -x "${HOME:-}/.cargo/bin/cargo" ]]; then
  PATH="${HOME}/.cargo/bin:${PATH}"
  export PATH
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo is required to build the pure-Rust navigation endpoint" >&2
  exit 1
fi

CARGO_PROFILE_ARGS=(--release)
CARGO_OUT_SUBDIR="release"
if [[ "${BUILD_TYPE,,}" == "debug" ]]; then
  CARGO_PROFILE_ARGS=()
  CARGO_OUT_SUBDIR="debug"
fi

CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/build/cargo-target}"
mkdir -p "$BUILD_DIR/inspection"

OUT_DIR="$CARGO_TARGET_DIR/$CARGO_OUT_SUBDIR"
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*)
    BIN_EXT=".exe"
    LIB_PREFIX=""
    LIB_EXT=".dll"
    LIB_MODE="0755"
    ;;
  Darwin*)
    BIN_EXT=""
    LIB_PREFIX="lib"
    LIB_EXT=".dylib"
    LIB_MODE="0644"
    ;;
  *)
    BIN_EXT=""
    LIB_PREFIX="lib"
    LIB_EXT=".so"
    LIB_MODE="0644"
    ;;
esac

if [[ -f "$ROOT/scripts/build/rust_env.sh" ]]; then
  # shellcheck source=scripts/build/rust_env.sh
  source "$ROOT/scripts/build/rust_env.sh"
fi

SKIPPED_CARGO_BUILD=0
if lingtu_cargo_can_skip "$CARGO_TARGET_DIR" "$CARGO_OUT_SUBDIR"; then
  SKIPPED_CARGO_BUILD=1
else
  (
    cd "$ROOT"
    CARGO_TARGET_DIR="$CARGO_TARGET_DIR" \
      cargo build -p lingtu_nav_rt -p lingtu_nav_client -p lingtu_inspection_core_rs \
        -p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_sim_adapters \
        "${CARGO_PROFILE_ARGS[@]}" "${LINGTU_CARGO_COMMON_ARGS[@]}" \
        --bin navd --bin lingtu_traversability_dds --bin lingtu_explore_dds \
        --bin lingtu_nav_control --bin lingtu_motion_mock_dds --lib
  )
fi
for bin_name in \
  navd \
  lingtu_traversability_dds \
  lingtu_explore_dds \
  lingtu_nav_control; do
  SRC_BIN="$OUT_DIR/${bin_name}${BIN_EXT}"
  if [[ ! -f "$SRC_BIN" ]]; then
    echo "ERROR: pure-Rust navigation binary missing: $SRC_BIN" >&2
    exit 1
  fi
  install -m 0755 "$SRC_BIN" "$BUILD_DIR/${bin_name}${BIN_EXT}"
done
MOCK_BIN="$OUT_DIR/lingtu_motion_mock_dds${BIN_EXT}"
if [[ -f "$MOCK_BIN" ]]; then
  install -m 0755 "$MOCK_BIN" "$BUILD_DIR/lingtu_motion_mock_dds${BIN_EXT}"
elif [[ "$SKIPPED_CARGO_BUILD" == "0" ]]; then
  echo "ERROR: pure-Rust navigation binary missing: $MOCK_BIN" >&2
  exit 1
fi

NAV_CLIENT_LIB="$OUT_DIR/${LIB_PREFIX}lingtu_nav_client${LIB_EXT}"
INSP_LIB="$OUT_DIR/${LIB_PREFIX}lingtu_inspection_core_rs${LIB_EXT}"
if [[ ! -f "$NAV_CLIENT_LIB" ]]; then
  echo "ERROR: pure-Rust navigation cdylib missing: $NAV_CLIENT_LIB" >&2
  exit 1
fi
if [[ ! -f "$INSP_LIB" ]]; then
  echo "ERROR: pure-Rust inspection cdylib missing: $INSP_LIB" >&2
  exit 1
fi
install -m "$LIB_MODE" "$NAV_CLIENT_LIB" "$BUILD_DIR/${LIB_PREFIX}lingtu_nav_client${LIB_EXT}"
if [[ -z "$BIN_EXT" ]]; then
  ln -f "$BUILD_DIR/${LIB_PREFIX}lingtu_nav_client${LIB_EXT}" \
    "$BUILD_DIR/${LIB_PREFIX}lingtu_inspection_evidence_bridge${LIB_EXT}"
else
  install -m "$LIB_MODE" "$NAV_CLIENT_LIB" "$BUILD_DIR/${LIB_PREFIX}lingtu_inspection_evidence_bridge${LIB_EXT}"
fi
install -m "$LIB_MODE" "$INSP_LIB" "$BUILD_DIR/inspection/${LIB_PREFIX}lingtu_inspection${LIB_EXT}"

if [[ -z "$BIN_EXT" ]] && command -v ldd >/dev/null 2>&1; then
  # Hardlink alias liblingtu_inspection_evidence_bridge.so shares liblingtu_nav_client.so's verified inode.
  for artifact in \
    "$BUILD_DIR/navd" \
    "$BUILD_DIR/lingtu_traversability_dds" \
    "$BUILD_DIR/lingtu_explore_dds" \
    "$BUILD_DIR/lingtu_nav_control" \
    "$BUILD_DIR/lingtu_motion_mock_dds" \
    "$BUILD_DIR/liblingtu_nav_client.so" \
    "$BUILD_DIR/inspection/liblingtu_inspection.so"; do
    if [[ ! -f "$artifact" ]]; then
      continue
    fi
    if ldd "$artifact" | grep -Eq 'libddsc|libpcl_|libvtk'; then
      echo "ERROR: pure-Rust navigation artifact must not link CycloneDDS/PCL/VTK: $artifact" >&2
      exit 1
    fi
  done
fi

case "${RUN_TESTS,,}" in
  1|on|true|yes)
    (
      cd "$ROOT"
      CARGO_TARGET_DIR="$CARGO_TARGET_DIR" \
        cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs \
          -p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_nav_sensors \
          -p lingtu_nav_mission "${CARGO_PROFILE_ARGS[@]}"
    )
    ;;
esac

echo "$BUILD_DIR/navd${BIN_EXT}"
