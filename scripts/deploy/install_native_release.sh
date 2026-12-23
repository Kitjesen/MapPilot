#!/usr/bin/env bash
# Install one verified native release.
# A recorded Product session is switched back onto the new tree. Without that
# record the installer only stages the release and atomically updates current.
# It does not start Host.

set -euo pipefail

PACKAGE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RELEASES_DIR="${LINGTU_RELEASES_DIR:-/opt/lingtu/releases}"
CURRENT_LINK="${LINGTU_CURRENT_LINK:-/opt/lingtu/current}"
STATE_DIR="${LINGTU_SESSION_ROOT:-/run/lingtu}"
TEST_ROOT="${LINGTU_NATIVE_RELEASE_TEST_ROOT:-}"
TEST_CONTROL="${LINGTU_NATIVE_RELEASE_TEST_CONTROL:-}"
TEST_MODE=0
DRY_RUN=0
MOVE_PACKAGE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --package-dir)
      PACKAGE_DIR="$(cd "$2" && pwd)"
      shift 2
      ;;
    --releases-dir)
      RELEASES_DIR="$2"
      shift 2
      ;;
    --current-link)
      CURRENT_LINK="$2"
      shift 2
      ;;
    --state-dir)
      STATE_DIR="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --move-package)
      MOVE_PACKAGE=1
      shift
      ;;
    -h|--help)
      cat <<'USAGE'
Usage: install_native_release.sh [--dry-run] [--package-dir DIR]
                                 [--releases-dir DIR] [--current-link PATH]
                                 [--state-dir DIR]

The installer verifies native artifact checksums, stages a versioned release,
and atomically updates the current link. When a Product session record exists
it switches back to that Product and map. Without a session record it does
not start Host.
USAGE
      exit 0
      ;;
    *)
      echo "Unknown installer argument: $1" >&2
      exit 2
      ;;
  esac
done

source "${PACKAGE_DIR}/scripts/deploy/python-runtime.sh"
if [[ -z "${LINGTU_PYTHON:-}" ]]; then
  python_env="${LINGTU_PYTHON_ENV:-${LINGTU_CONFIG_DIR:-/opt/lingtu/config}/python.env}"
  if [[ -r "${python_env}" ]]; then
    source "${python_env}"
  fi
fi
PYTHON_BIN="$(resolve_lingtu_python)"
export LINGTU_PYTHON="${PYTHON_BIN}"

METADATA="${PACKAGE_DIR}/metadata.json"
CHECKSUMS="${PACKAGE_DIR}/config/native-release-sha256.txt"
if [[ ! -s "${METADATA}" || ! -s "${CHECKSUMS}" ]]; then
  echo "Package metadata or native checksum manifest is missing" >&2
  exit 1
fi

VERSION="$("${PYTHON_BIN}" - "${METADATA}" <<'PY'
import json
from pathlib import Path
import sys

value = str(json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))["version"])
print(value)
PY
)"
if [[ ! "${VERSION}" =~ ^v[0-9]+[.][0-9]+[.][0-9]+([+-][0-9A-Za-z.-]+)?$ ]]; then
  echo "Package metadata contains an invalid version: ${VERSION}" >&2
  exit 1
fi

verify_release_checksums() {
  local root_dir="$1"
  local jobs="${LINGTU_HASH_JOBS:-$(nproc 2>/dev/null || echo 4)}"
  (
    cd "${root_dir}"
    "${PYTHON_BIN}" - "${jobs}" config/native-release-sha256.txt <<'PY'
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import sys

jobs = max(1, int(sys.argv[1]))
manifest = Path(sys.argv[2]).read_text(encoding="utf-8").splitlines()
entries = []
for raw in manifest:
    if not raw.strip():
        continue
    if len(raw) > 66 and raw[64] == " " and raw[65] in (" ", "*"):
        digest, rel = raw[:64].lower(), raw[66:]
    else:
        digest, rel = raw.strip().split(maxsplit=1)
        digest, rel = digest.lower(), rel.lstrip("*")
    entries.append((digest, rel))

# Deduplicate hardlinked paths by (st_dev, st_ino) so multi-call/legacy aliases
# hash each underlying inode once while still verifying every manifest line.
failures = []
inode_groups: dict[tuple[int, int], list[tuple[str, str]]] = {}
for expected, rel in entries:
    p = Path(rel)
    if not p.is_file():
        failures.append((rel, f"MISSING: {rel}"))
        continue
    st = p.stat()
    inode_groups.setdefault((st.st_dev, st.st_ino), []).append((expected, rel))

def check_inode(group: list[tuple[str, str]]):
    h = hashlib.sha256()
    with Path(group[0][1]).open("rb") as fh:
        for chunk in iter(lambda: fh.read(262144), b""):
            h.update(chunk)
    actual = h.hexdigest()
    return [(rel, f"FAILED: {rel}") for expected, rel in group if actual != expected]

with ThreadPoolExecutor(max_workers=jobs) as pool:
    for group_errors in pool.map(check_inode, inode_groups.values()):
        failures.extend(group_errors)

if failures:
    for _, msg in failures:
        print(msg, file=sys.stderr)
    raise SystemExit(1)
print(
    f"Verified {len(entries)} release artifact checksums "
    f"({len(inode_groups)} unique inodes, {jobs} workers): OK"
)
PY
  )
}

if [[ "${DRY_RUN}" == "1" ]]; then
  verify_release_checksums "${PACKAGE_DIR}"
fi

for absolute_path in "${RELEASES_DIR}" "${CURRENT_LINK}" "${STATE_DIR}"; do
  if [[ "${absolute_path}" != /* ]]; then
    echo "Installer paths must be absolute: ${absolute_path}" >&2
    exit 1
  fi
done

TARGET_DIR="${RELEASES_DIR}/${VERSION}"
CURRENT_RECORD="${STATE_DIR}/current.json"
RUN_PLAN_PATH=""
if [[ -s "${CURRENT_RECORD}" ]]; then
  RUN_PLAN_PATH="$("${PYTHON_BIN}" - "${CURRENT_RECORD}" <<'PY'
import json
from pathlib import Path
import sys

record = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
run_plan = Path(str(record.get("run_plan_path") or ""))
if not run_plan.is_file():
    raise SystemExit("current RunPlan is missing")
print(run_plan)
PY
)"
fi

ACTIVE_REQUIRES_MAPD=0
ACTIVE_PRODUCT=""
ACTIVE_VARIANT=""
ACTIVE_ENV=""
ACTIVE_ROBOT=""
ACTIVE_MAP=""
if [[ -n "${RUN_PLAN_PATH}" ]]; then
  mapfile -d '' -t ACTIVE_PRODUCT_FACTS < <(
    PYTHONPATH="${PACKAGE_DIR}/src${PYTHONPATH:+:${PYTHONPATH}}" \
      "${PYTHON_BIN}" - "${RUN_PLAN_PATH}" "${CURRENT_RECORD}" <<'PY'
import json
import sys

from lingtu.run_plan import RunPlan

plan = RunPlan.load(sys.argv[1])
current = json.loads(open(sys.argv[2], encoding="utf-8").read())
if current.get("product") != plan.product or current.get("env") != plan.env:
    raise SystemExit("current Product identity does not match its RunPlan")
robot = plan.robot
map_name = current.get("map_name")
if map_name is None:
    map_name = ""
elif not isinstance(map_name, str):
    raise SystemExit("current Product map name is invalid")
requires_mapd = any(
    process.name.lower() in {"maps", "mapd"} or "mapd" in process.target.lower()
    for process in plan.processes
)
values = (plan.product, plan.env, robot, map_name, "1" if requires_mapd else "0", plan.product_variant or "")
sys.stdout.write("\0".join(values) + "\0")
PY
  )
  if [[ "${#ACTIVE_PRODUCT_FACTS[@]}" -ne 6 ]]; then
    echo "Current Product identity could not be loaded" >&2
    exit 1
  fi
  ACTIVE_PRODUCT="${ACTIVE_PRODUCT_FACTS[0]}"
  ACTIVE_ENV="${ACTIVE_PRODUCT_FACTS[1]}"
  ACTIVE_ROBOT="${ACTIVE_PRODUCT_FACTS[2]}"
  ACTIVE_MAP="${ACTIVE_PRODUCT_FACTS[3]}"
  ACTIVE_REQUIRES_MAPD="${ACTIVE_PRODUCT_FACTS[4]}"
  ACTIVE_VARIANT="${ACTIVE_PRODUCT_FACTS[5]}"
fi

if [[ "${ACTIVE_REQUIRES_MAPD}" == "1" ]] \
    && { [[ ! -x "${PACKAGE_DIR}/bin/mapd" ]] \
      || [[ ! -x "${PACKAGE_DIR}/bin/lingtu-mapctl" ]]; }; then
  echo \
    "Active Product requires maps/mapd, but this release lacks mapd artifacts" \
    >&2
  exit 1
fi

if [[ -e "${CURRENT_LINK}" && ! -L "${CURRENT_LINK}" ]]; then
  echo "Current release path exists but is not a symlink: ${CURRENT_LINK}" >&2
  exit 1
fi
if [[ -e "${TARGET_DIR}" || -L "${TARGET_DIR}" ]]; then
  echo "Release target already exists: ${TARGET_DIR}" >&2
  exit 1
fi

if [[ -n "${TEST_ROOT}" || -n "${TEST_CONTROL}" ]]; then
  if [[ -z "${TEST_ROOT}" || -z "${TEST_CONTROL}" || ! -x "${TEST_CONTROL}" ]]; then
    echo "Installer test mode requires a root and executable fake control" >&2
    exit 1
  fi
  "${PYTHON_BIN}" - \
    "${TEST_ROOT}" \
    "${PACKAGE_DIR}" \
    "${RELEASES_DIR}" \
    "${CURRENT_LINK}" \
    "${STATE_DIR}" \
    "${TEST_CONTROL}" \
    "${RUN_PLAN_PATH}" <<'PY'
from pathlib import Path
import sys

root = Path(sys.argv[1]).resolve()
for raw in sys.argv[2:]:
    if not raw:
        continue
    path = Path(raw).resolve()
    try:
        path.relative_to(root)
    except ValueError as exc:
        raise SystemExit(f"installer test path escapes test root: {path}") from exc
PY
  TEST_MODE=1
fi

if [[ "${DRY_RUN}" == "1" ]]; then
  echo "Native release verified: ${VERSION}"
  echo "Target: ${TARGET_DIR}"
  echo "Current RunPlan: ${RUN_PLAN_PATH:-none}"
  if [[ -z "${RUN_PLAN_PATH}" ]]; then
    echo "No Product session record; dry run will not start Host."
  fi
  exit 0
fi
if [[ "${EUID}" -ne 0 && "${TEST_MODE}" != "1" ]]; then
  echo "Native release installation requires root privileges" >&2
  exit 1
fi

if [[ "${TEST_MODE}" == "1" ]]; then
  mkdir -p "${RELEASES_DIR}" "$(dirname "${CURRENT_LINK}")"
else
  install -d -o root -g root -m 0755 "${RELEASES_DIR}"
  install -d -o root -g root -m 0755 "$(dirname "${CURRENT_LINK}")"
fi
STAGE_DIR="$(mktemp -d "${RELEASES_DIR}/.${VERSION}.staging.XXXXXX")"
NEW_LINK="${CURRENT_LINK}.new.$$"
cleanup() {
  rm -f -- "${NEW_LINK}"
  if [[ -n "${STAGE_DIR}" && -d "${STAGE_DIR}" \
      && "$(dirname "${STAGE_DIR}")" == "${RELEASES_DIR}" \
      && "$(basename "${STAGE_DIR}")" == ".${VERSION}.staging."* ]]; then
    rm -rf -- "${STAGE_DIR}"
  fi
}
trap cleanup EXIT

if [[ "${MOVE_PACKAGE}" == "1" ]] \
    && [[ "$(stat -c %d "${PACKAGE_DIR}" 2>/dev/null || echo a)" == "$(stat -c %d "${RELEASES_DIR}" 2>/dev/null || echo b)" ]]; then
  verify_release_checksums "${PACKAGE_DIR}"
  rmdir "${STAGE_DIR}"
  mv -- "${PACKAGE_DIR}" "${STAGE_DIR}"
else
  cp -a "${PACKAGE_DIR}/." "${STAGE_DIR}/"
  verify_release_checksums "${STAGE_DIR}"
fi

install_gateway_sidecar_entrypoints() {
  local stage_root="$1"
  local thunder_dir="${stage_root}/scripts/deploy/thunder"
  local systemd_dir="${LINGTU_SYSTEMD_DIR:-/etc/systemd/system}"
  local launcher
  for launcher in run_gateway_rust.sh run_agent_sidecar.sh; do
    if [[ -f "${thunder_dir}/${launcher}" ]]; then
      chmod 0755 "${thunder_dir}/${launcher}"
    fi
  done
  local script_path
  for script_path in "${thunder_dir}"/*.sh; do
    if [[ -f "${script_path}" ]]; then
      chmod 0755 "${script_path}"
    fi
  done
  if [[ -f "${thunder_dir}/lt-agent.service" ]]; then
    chmod 0644 "${thunder_dir}/lt-agent.service"
    if [[ "${TEST_MODE}" != "1" && -d "${systemd_dir}" && -f "${systemd_dir}/lt-host.service" ]]; then
      install -o root -g root -m 0644 \
        "${thunder_dir}/lt-agent.service" \
        "${systemd_dir}/lt-agent.service"
    fi
  fi
}

install_gateway_sidecar_entrypoints "${STAGE_DIR}"

OLD_TARGET=""
if [[ -L "${CURRENT_LINK}" ]]; then
  OLD_TARGET="$(readlink -f "${CURRENT_LINK}")"
fi

product_control() {
  local repo="$1"
  local profile="${ACTIVE_VARIANT:-standard}"
  local target_mode="${ACTIVE_PRODUCT}"
  local -a up_command
  local -a mode_command
  if [[ "${TEST_MODE}" == "1" ]]; then
    "${TEST_CONTROL}" \
      "${repo}" switch "${CURRENT_LINK}" \
      "${ACTIVE_ROBOT}" "${ACTIVE_PRODUCT}" "${ACTIVE_MAP}"
    return
  fi
  case "${profile}" in
    standard|camera|semantic) ;;
    *) profile="standard" ;;
  esac
  case "${target_mode}" in
    tracking|inspection) target_mode="nav" ;;
  esac
  (
    cd "${repo}"
    up_command=(
      "${PYTHON_BIN}" -m lingtu.control
      up
      --profile "${profile}"
      --robot "${ACTIVE_ROBOT}"
      --env "${ACTIVE_ENV}"
      --state-dir "${STATE_DIR}"
      --json
    )
    PYTHONPATH="${repo}/src${PYTHONPATH:+:${PYTHONPATH}}" \
      "${up_command[@]}"
    if [[ -n "${target_mode}" && ( "${target_mode}" != "teleop_avoid" || -n "${ACTIVE_MAP}" ) ]]; then
      gateway_env="${LINGTU_GATEWAY_ENV_FILE:-/etc/lingtu/gateway.env}"
      if [[ -z "${LINGTU_API_KEY:-}" && -r "${gateway_env}" ]]; then
        set -a
        # shellcheck disable=SC1090
        source "${gateway_env}"
        set +a
      fi
      mode_command=(
        "${PYTHON_BIN}" -m lingtu.control
        mode "${target_mode}"
        --json
      )
      if [[ -n "${ACTIVE_MAP}" ]]; then
        mode_command+=(--map "${ACTIVE_MAP}")
      fi
      PYTHONPATH="${repo}/src${PYTHONPATH:+:${PYTHONPATH}}" \
        "${mode_command[@]}"
    fi
  )
}

restore_previous_release() {
  local rollback_failed=0
  local current_target=""
  local target_real=""

  if [[ -L "${CURRENT_LINK}" ]]; then
    current_target="$(readlink -f "${CURRENT_LINK}" || true)"
  fi
  if [[ -e "${TARGET_DIR}" ]]; then
    target_real="$(readlink -f "${TARGET_DIR}" || true)"
  fi
  if [[ -n "${OLD_TARGET}" ]]; then
    if [[ "${current_target}" != "${OLD_TARGET}" ]]; then
      if ! rm -f -- "${NEW_LINK}"; then
        echo "Rollback could not clear temporary release link" >&2
        rollback_failed=1
      elif [[ -e "${NEW_LINK}" || -L "${NEW_LINK}" ]]; then
        echo "Rollback temporary release link still exists after removal" >&2
        rollback_failed=1
      elif ! ln -s -- "${OLD_TARGET}" "${NEW_LINK}"; then
        echo "Rollback could not create the previous release link" >&2
        rollback_failed=1
      elif [[ "$(readlink -f "${NEW_LINK}" || true)" != "${OLD_TARGET}" ]]; then
        echo "Rollback temporary link does not target the previous release" >&2
        rollback_failed=1
      elif ! mv -Tf -- "${NEW_LINK}" "${CURRENT_LINK}"; then
        echo "Rollback could not restore the previous current link" >&2
        rollback_failed=1
      fi
    fi
    current_target=""
    if [[ -L "${CURRENT_LINK}" ]]; then
      current_target="$(readlink -f "${CURRENT_LINK}" || true)"
    fi
    if [[ "${current_target}" == "${OLD_TARGET}" ]]; then
      if [[ -n "${RUN_PLAN_PATH}" ]]; then
        product_control "${OLD_TARGET}" || rollback_failed=1
      fi
    else
      echo \
        "Rollback did not restore current to the previous release; old Product was not started" \
        >&2
      rollback_failed=1
    fi
  elif [[ -L "${CURRENT_LINK}" ]]; then
    if ! rm -f -- "${CURRENT_LINK}"; then
      echo "Rollback could not remove the failed initial release link" >&2
      rollback_failed=1
    elif [[ -e "${CURRENT_LINK}" || -L "${CURRENT_LINK}" ]]; then
      echo "Failed initial release link still exists after rollback" >&2
      rollback_failed=1
    fi
  elif [[ -e "${CURRENT_LINK}" ]]; then
    echo "Rollback found an unexpected non-link current release path" >&2
    rollback_failed=1
  fi
  return "${rollback_failed}"
}

if ! mv -- "${STAGE_DIR}" "${TARGET_DIR}"; then
  if ! restore_previous_release; then
    echo "Rollback failed; operator intervention is required" >&2
  fi
  exit 1
fi
STAGE_DIR=""

if ! ln -s -- "${TARGET_DIR}" "${NEW_LINK}"; then
  if ! restore_previous_release; then
    echo "Rollback failed; operator intervention is required" >&2
  fi
  exit 1
fi
if [[ "$(readlink -f "${NEW_LINK}" || true)" != \
    "$(readlink -f "${TARGET_DIR}" || true)" ]]; then
  echo "New release link does not target the staged release" >&2
  if ! restore_previous_release; then
    echo "Rollback failed; operator intervention is required" >&2
  fi
  exit 1
fi
if ! mv -Tf -- "${NEW_LINK}" "${CURRENT_LINK}"; then
  if ! restore_previous_release; then
    echo "Rollback failed; operator intervention is required" >&2
  fi
  exit 1
fi
if [[ "$(readlink -f "${CURRENT_LINK}" || true)" != \
    "$(readlink -f "${TARGET_DIR}" || true)" ]]; then
  echo "Current release link verification failed after activation" >&2
  if ! restore_previous_release; then
    echo "Rollback failed; operator intervention is required" >&2
  fi
  exit 1
fi

if [[ -n "${RUN_PLAN_PATH}" ]]; then
  if ! product_control "${TARGET_DIR}"; then
    echo "New release failed to switch the active Product; restoring the previous release" >&2
    if ! restore_previous_release; then
      echo "Rollback failed; operator intervention is required" >&2
    fi
    exit 1
  fi
else
  echo "No Product session record; current link updated. Host was not started."
fi

echo "Installed LingTu native release ${VERSION} at ${TARGET_DIR}"
