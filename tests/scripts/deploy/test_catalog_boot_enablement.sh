#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
INSTALLER="${ROOT}/scripts/deploy/thunder/install_catalog_service.sh"
TEST_ROOT="$(mktemp -d)"
trap 'rm -rf -- "${TEST_ROOT}"' EXIT

# Persistent-stack catalog installer must never enable or start units directly.
! grep -Eq 'systemctl[[:space:]]+(enable|start)' "${INSTALLER}"

# Exercise the installer's real boot policy without installing system files.
BOOT_POLICY="$(awk '
  capture && /^echo "Installed Thunder runtime environment:/ { exit }
  /^sudo systemctl disable "\$\{SERVICE_NAME\}"$/ { capture = 1 }
  capture { print }
' "${INSTALLER}")"
test -n "${BOOT_POLICY}"

sudo() {
  test "$1" = systemctl
  shift
  printf '%s\n' "$*" >> "${case_root}/calls"
  case "$*" in
    "disable ${SERVICE_NAME}")
      rm -f -- "${case_root}/enabled"
      ;;
    *)
      echo "Unexpected process or service operation: $*" >&2
      return 1
      ;;
  esac
}

run_case() {
  local case_root="${TEST_ROOT}/$1"
  local SERVICE="$2"
  local SERVICE_NAME="$3"
  local LINGTU_ENABLE_SERVICE="$4"
  local LINGTU_ENABLE_SERVICE_DEFAULT="$5"
  local initially_enabled="$6"
  mkdir -p "${case_root}"
  : > "${case_root}/${SERVICE_NAME}"
  : > "${case_root}/calls"
  if [[ "${initially_enabled}" == 1 ]]; then
    ln -s "${case_root}/${SERVICE_NAME}" "${case_root}/enabled"
  fi
  source /dev/stdin <<< "${BOOT_POLICY}" >/dev/null
  test ! -L "${case_root}/enabled"
  test "$(<"${case_root}/calls")" = "disable ${SERVICE_NAME}"
}

# Every catalog service clears old boot enablement even if env vars request enablement.
run_case driver-upgrade driver lt-driver.service '' '' 1
run_case driver-explicit-enable driver lt-driver.service 1 '' 1
run_case driver-default-override driver lt-driver.service '' 1 1
run_case driver-already-disabled driver lt-driver.service '' '' 0
run_case host-explicit-enable lingtu lt-host.service 1 1 1
run_case nav-explicit-enable nav lt-nav.service 1 1 1

# lt-host.service stays static (no boot [Install] section; pulled in via lt-stack.target Wants=).
! grep -Eq '^[[:space:]]*(\[Install\]|WantedBy=)' "${ROOT}/scripts/deploy/thunder/lt-host.service"
grep -Fq 'lt-host.service' "${ROOT}/scripts/deploy/thunder/lt-stack.target"

echo "catalog boot enablement tests passed"
