#!/usr/bin/env bash
# Shared Cargo acceleration helpers (fast Linux linkers, optional sccache, common flags).
# Pure-Rust build scripts source this directly without depending on CMake helpers.

lingtu_cargo_fast_env() {
  LINGTU_CARGO_COMMON_ARGS=()
  if [[ "${LINGTU_CARGO_OFFLINE:-0}" == "1" ]]; then
    LINGTU_CARGO_COMMON_ARGS+=(--offline)
  fi
  if [[ -n "${LINGTU_BUILD_JOBS:-}" ]]; then
    LINGTU_CARGO_COMMON_ARGS+=(--jobs "${LINGTU_BUILD_JOBS}")
  fi

  if [[ -z "${RUSTC_WRAPPER:-}" ]] && [[ "${LINGTU_USE_SCCACHE:-1}" != "0" ]] \
    && command -v sccache >/dev/null 2>&1; then
    export RUSTC_WRAPPER="sccache"
  fi

  if [[ "${LINGTU_FAST_LINKER:-1}" != "0" ]] && [[ "$(uname -s 2>/dev/null || echo)" == "Linux" ]]; then
    if [[ "${RUSTFLAGS:-}" != *"-fuse-ld="* ]]; then
      local fast_ld=""
      if command -v mold >/dev/null 2>&1; then
        fast_ld="mold"
      elif command -v ld.lld >/dev/null 2>&1; then
        fast_ld="lld"
      elif command -v ld.gold >/dev/null 2>&1; then
        fast_ld="gold"
      fi
      if [[ -n "${fast_ld}" ]]; then
        export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-arg=-fuse-ld=${fast_ld}"
      fi
    fi
  fi
}
