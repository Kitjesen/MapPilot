#!/usr/bin/env bash
# Shared Linux/ARM64 fast-linker (mold -> lld) and sccache setup.
# Source this file from build/deploy entrypoints so every Cargo invocation
# shares identical RUSTFLAGS / RUSTC_WRAPPER and avoids target cache busts.

if [[ "$(uname -s)" == "Linux" \
    && "${LINGTU_FAST_LINKER:-1}" != "0" \
    && "${RUSTFLAGS:-}" != *"-fuse-ld="* \
    && "${RUSTFLAGS:-}" != *"/mold"* ]]; then
  if command -v mold >/dev/null 2>&1; then
    _lingtu_cc_major="$(cc -dumpversion 2>/dev/null | cut -d. -f1 || true)"
    if [[ "${_lingtu_cc_major}" =~ ^[0-9]+$ ]] && (( _lingtu_cc_major >= 12 )); then
      export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-arg=-fuse-ld=mold"
    elif [[ -x /usr/libexec/mold/ld ]]; then
      export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-arg=-B/usr/libexec/mold"
    elif command -v clang >/dev/null 2>&1; then
      export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C linker=clang -C link-arg=-fuse-ld=mold"
    elif command -v ld.lld >/dev/null 2>&1; then
      export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-arg=-fuse-ld=lld"
    fi
    unset _lingtu_cc_major
  elif command -v ld.lld >/dev/null 2>&1; then
    export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-arg=-fuse-ld=lld"
  fi
fi

if [[ "${LINGTU_USE_SCCACHE:-1}" != "0" && -z "${RUSTC_WRAPPER:-}" ]] \
    && command -v sccache >/dev/null 2>&1; then
  export RUSTC_WRAPPER="sccache"
fi

case "${1:-}" in
  --print-rustflags) printf '%s\n' "${RUSTFLAGS:-}" ;;
  --print-wrapper) printf '%s\n' "${RUSTC_WRAPPER:-}" ;;
esac
