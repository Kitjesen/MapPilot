#!/usr/bin/env bash
# Shared CMake/Cargo acceleration defaults sourced by scripts/build/build_*.sh.
# Keeps existing build directories compatible while enabling shared Cargo cache,
# Ninja, ccache, and mold/lld/gold whenever available on the host.

_lingtu_fast_root="${ROOT:-${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}}"
_lingtu_is_wsl=0
if grep -qi microsoft /proc/sys/kernel/osrelease 2>/dev/null; then
  _lingtu_is_wsl=1
fi

# Strip slow Windows /mnt/<drive> entries from WSL PATH/CMAKE_PREFIX_PATH unless opted out.
if [[ "${_lingtu_is_wsl}" == "1" ]] && [[ "${LINGTU_WSL_KEEP_WIN_PATH:-0}" != "1" ]]; then
  PATH="$(printf '%s' "${PATH}" | tr ':' '\n' | grep -vE '^/mnt/[A-Za-z]/' | paste -sd: -)"
  export PATH
  if [[ -n "${CMAKE_PREFIX_PATH:-}" ]]; then
    CMAKE_PREFIX_PATH="$(printf '%s' "${CMAKE_PREFIX_PATH}" | tr ':' '\n' | grep -vE '^/mnt/[A-Za-z]/' | paste -sd: -)"
    export CMAKE_PREFIX_PATH
  fi
  unset CONDA_PREFIX CONDA_DEFAULT_ENV
fi

if [[ "${_lingtu_is_wsl}" == "1" ]] && [[ "${_lingtu_fast_root}" == /mnt/* ]]; then
  export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${HOME}/.cache/lingtu-cargo-target}"
  if [[ -z "${LINGTU_ZENOH_BUS_TARGET_DIR:-}" ]] && [[ -d "${HOME}/.cache/lingtu-zenoh-bus" ]]; then
    export LINGTU_ZENOH_BUS_TARGET_DIR="${HOME}/.cache/lingtu-zenoh-bus"
  fi
else
  export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${_lingtu_fast_root}/build/cargo-target}"
fi
export LINGTU_ZENOH_BUS_TARGET_DIR="${LINGTU_ZENOH_BUS_TARGET_DIR:-${CARGO_TARGET_DIR}}"

if [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
  case ":${PATH}:" in
    *":${HOME}/.cargo/bin:"*) ;;
    *) export PATH="${HOME}/.cargo/bin:${PATH}" ;;
  esac
fi

lingtu_wsl_ext4_build_dir() {
  local name="$1"
  local default_dir="$2"
  if [[ "${_lingtu_is_wsl}" == "1" ]] && [[ "${LINGTU_WSL_INPLACE_BUILD:-0}" != "1" ]] && [[ "${default_dir}" == /mnt/* ]]; then
    printf '%s\n' "${HOME}/.cache/lingtu-build/${name}"
  else
    printf '%s\n' "${default_dir}"
  fi
}

lingtu_cmake_needs_configure() {
  local build_dir="$1"
  shift
  if [[ "${LINGTU_RECONFIGURE:-0}" == "1" ]] \
    || [[ ! -f "${build_dir}/build.ninja" ]] \
    || [[ ! -f "${build_dir}/CMakeCache.txt" ]]; then
    return 0
  fi
  local kv key val
  for kv in "$@"; do
    key="${kv%%=*}"
    val="${kv#*=}"
    if ! awk -v k="${key}:" -v v="${val}" '
      BEGIN { found = 0; klen = length(k) }
      substr($0, 1, klen) == k {
        eq = index($0, "=")
        if (eq > 0 && substr($0, eq + 1) == v) found = 1
        exit
      }
      END { exit(found ? 0 : 1) }
    ' "${build_dir}/CMakeCache.txt"; then
      return 0
    fi
  done
  return 1
}

lingtu_sync_build_artifacts() {
  local build_dir="$1"
  local out_dir="$2"
  shift 2
  if [[ "${build_dir}" == "${out_dir}" ]]; then
    return 0
  fi
  mkdir -p "${out_dir}"
  local artifact
  for artifact in "$@"; do
    if [[ -f "${build_dir}/${artifact}" && -x "${build_dir}/${artifact}" ]]; then
      install -m 0755 "${build_dir}/${artifact}" "${out_dir}/${artifact}"
    fi
  done
}

lingtu_discover_gtsam_prefix() {
  local root="$1"
  if [[ ":${CMAKE_PREFIX_PATH:-}:" == *gtsam* ]]; then
    return 0
  fi
  local gtsam_ver
  gtsam_ver="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["version"])' "${root}/scripts/build/locks/gtsam.json" 2>/dev/null || echo "4.3.0")"
  local candidate
  for candidate in \
    "${HOME}/.cache/lingtu-gtsam-${gtsam_ver}/sdk-relocated" \
    "${root}/build/deps/gtsam-${gtsam_ver}"; do
    if [[ -f "${candidate}/lib/cmake/GTSAM/GTSAMConfig.cmake" ]]; then
      export CMAKE_PREFIX_PATH="${candidate}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
      return 0
    fi
  done
}

lingtu_cmake_fast_args() {
  local build_dir="$1"
  local using_ninja=0
  LINGTU_CMAKE_FAST_ARGS=()

  if [[ "${LINGTU_USE_NINJA:-1}" != "0" ]] && command -v ninja >/dev/null 2>&1; then
    if [[ ! -f "${build_dir}/CMakeCache.txt" ]] \
      || grep -q '^CMAKE_GENERATOR:INTERNAL=Ninja$' "${build_dir}/CMakeCache.txt" 2>/dev/null; then
      LINGTU_CMAKE_FAST_ARGS+=(-G Ninja)
      using_ninja=1
    fi
  fi

  if [[ "${using_ninja}" == "1" ]]; then
    local default_link_jobs=4
    if [[ "${_lingtu_is_wsl}" == "1" ]]; then
      default_link_jobs=2
    fi
    local link_jobs="${LINGTU_LINK_JOBS:-${default_link_jobs}}"
    LINGTU_CMAKE_FAST_ARGS+=(
      "-DCMAKE_JOB_POOLS=link=${link_jobs}"
      "-DCMAKE_JOB_POOL_LINK=link"
    )
  fi

  if [[ -n "${LINGTU_CXX_COMPILER_LAUNCHER:-}" ]]; then
    LINGTU_CMAKE_FAST_ARGS+=("-DCMAKE_CXX_COMPILER_LAUNCHER=${LINGTU_CXX_COMPILER_LAUNCHER}")
  elif [[ "${LINGTU_USE_CCACHE:-1}" != "0" ]] && command -v ccache >/dev/null 2>&1; then
    LINGTU_CMAKE_FAST_ARGS+=(
      -DCMAKE_C_COMPILER_LAUNCHER=ccache
      -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
    )
  fi

  if [[ "${LINGTU_FAST_LINKER:-1}" != "0" ]] && [[ "$(uname -s 2>/dev/null || echo)" == "Linux" ]]; then
    if command -v mold >/dev/null 2>&1; then
      LINGTU_CMAKE_FAST_ARGS+=(
        -DCMAKE_EXE_LINKER_FLAGS_INIT=-fuse-ld=mold
        -DCMAKE_SHARED_LINKER_FLAGS_INIT=-fuse-ld=mold
      )
    elif command -v ld.lld >/dev/null 2>&1; then
      LINGTU_CMAKE_FAST_ARGS+=(
        -DCMAKE_EXE_LINKER_FLAGS_INIT=-fuse-ld=lld
        -DCMAKE_SHARED_LINKER_FLAGS_INIT=-fuse-ld=lld
      )
    elif command -v ld.gold >/dev/null 2>&1; then
      LINGTU_CMAKE_FAST_ARGS+=(
        "-DCMAKE_EXE_LINKER_FLAGS_INIT=-fuse-ld=gold -Wl,--threads"
        "-DCMAKE_SHARED_LINKER_FLAGS_INIT=-fuse-ld=gold -Wl,--threads"
      )
    fi
  fi

  if [[ -n "${LINGTU_ENABLE_IPO:-}" ]]; then
    LINGTU_CMAKE_FAST_ARGS+=("-DLINGTU_ENABLE_IPO=${LINGTU_ENABLE_IPO}")
  fi

  if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then
    LINGTU_CMAKE_FAST_ARGS+=(-DBUILD_TESTING=OFF)
  fi
}
