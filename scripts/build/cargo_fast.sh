#!/usr/bin/env bash
# Shared Cargo environment, WSL ext4 target defaults, fast Linux linkers, and
# skip-guard validation. Pure-Rust build scripts source this directly without
# depending on CMake helpers.

_lingtu_cargo_root="${ROOT:-${REPO_ROOT:-${WORK:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}}}"
_lingtu_is_wsl=0
if grep -qi microsoft /proc/sys/kernel/osrelease 2>/dev/null; then
  _lingtu_is_wsl=1
fi

# Strip slow Windows /mnt/<drive> entries from WSL PATH/CMAKE_PREFIX_PATH unless opted out.
if [[ "${_lingtu_is_wsl}" == "1" ]] && [[ "${LINGTU_WSL_KEEP_WIN_PATH:-0}" != "1" ]]; then
  _lingtu_filtered_path="$(printf '%s' "${PATH}" | tr ':' '\n' | grep -vE '^/mnt/[A-Za-z]/' | paste -sd: - || true)"
  if [[ -n "${_lingtu_filtered_path}" ]]; then
    export PATH="${_lingtu_filtered_path}"
  fi
  if [[ -n "${CMAKE_PREFIX_PATH:-}" ]]; then
    CMAKE_PREFIX_PATH="$(printf '%s' "${CMAKE_PREFIX_PATH}" | tr ':' '\n' | grep -vE '^/mnt/[A-Za-z]/' | paste -sd: - || true)"
    export CMAKE_PREFIX_PATH
  fi
  unset CONDA_PREFIX CONDA_DEFAULT_ENV _lingtu_filtered_path
fi

if [[ "${_lingtu_is_wsl}" == "1" ]] && [[ "${_lingtu_cargo_root}" == /mnt/* ]]; then
  export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${HOME}/.cache/lingtu-cargo-target}"
  if [[ -z "${LINGTU_ZENOH_BUS_TARGET_DIR:-}" ]] && [[ -d "${HOME}/.cache/lingtu-zenoh-bus" ]]; then
    export LINGTU_ZENOH_BUS_TARGET_DIR="${HOME}/.cache/lingtu-zenoh-bus"
  fi
else
  export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${_lingtu_cargo_root}/build/cargo-target}"
fi
export LINGTU_ZENOH_BUS_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR:-${CARGO_TARGET_DIR}}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  case ":${PATH}:" in
    *":${HOME}/.cargo/bin:"*) ;;
    *) export PATH="${HOME}/.cargo/bin:${PATH}" ;;
  esac
fi

_lingtu_norm_path() {
  if command -v realpath >/dev/null 2>&1; then
    realpath -m -- "$1" 2>/dev/null || printf '%s\n' "${1%/}"
  else
    printf '%s\n' "${1%/}"
  fi
}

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

# Allow skipping a wrapper's Cargo invocation only when the unified pre-build
# produced the exact target directory, profile, and platform binary set expected.
lingtu_cargo_can_skip() {
  local target_dir="$1"
  local profile_dir="$2"
  local needs_all_bins_on_win="${3:-0}"

  [[ "${LINGTU_SKIP_CARGO_BUILD:-0}" == "1" ]] || return 1

  local expected_target="${LINGTU_PREBUILT_CARGO_TARGET_DIR:-${CARGO_TARGET_DIR:-}}"
  if [[ -n "${expected_target}" ]]; then
    if [[ "$(_lingtu_norm_path "${target_dir}")" != "$(_lingtu_norm_path "${expected_target}")" ]]; then
      return 1
    fi
  fi

  if [[ -n "${LINGTU_PREBUILT_CARGO_PROFILE:-}" ]] \
    && [[ "${LINGTU_PREBUILT_CARGO_PROFILE}" != "${profile_dir}" ]]; then
    return 1
  fi

  if [[ "${needs_all_bins_on_win}" == "1" ]] \
    && [[ "${LINGTU_PREBUILT_CARGO_BINS:-}" != "all" ]]; then
    return 1
  fi

  return 0
}
