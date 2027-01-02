#!/usr/bin/env bash
# Release helper: sync runtime metadata from VERSION and SDK metadata from sdk/VERSION.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VERSION_FILE="${ROOT_DIR}/VERSION"
SDK_VERSION_FILE="${ROOT_DIR}/sdk/VERSION"
CHECK_ONLY=0

case "${1:-}" in
  --check)
    CHECK_ONLY=1
    ;;
  "")
    ;;
  *)
    echo "Usage: $0 [--check]" >&2
    exit 1
    ;;
esac

if [[ ! -f "$VERSION_FILE" ]]; then
  echo "ERROR: VERSION file not found at $VERSION_FILE" >&2
  exit 1
fi
if [[ ! -f "$SDK_VERSION_FILE" ]]; then
  echo "ERROR: sdk/VERSION file not found at $SDK_VERSION_FILE" >&2
  exit 1
fi

VERSION="$(head -n 1 "$VERSION_FILE" | tr -d '[:space:]')"
if [[ ! "$VERSION" =~ ^[0-9]+[.][0-9]+[.][0-9]+(-[0-9A-Za-z.-]+)?([+][0-9A-Za-z.-]+)?$ ]]; then
  echo "ERROR: VERSION must be semver without leading v, got: $VERSION" >&2
  exit 1
fi

SDK_VERSION="$(head -n 1 "$SDK_VERSION_FILE" | tr -d '[:space:]')"
if [[ ! "$SDK_VERSION" =~ ^[0-9]+[.][0-9]+[.][0-9]+(-[0-9A-Za-z.-]+)?([+][0-9A-Za-z.-]+)?$ ]]; then
  echo "ERROR: sdk/VERSION must be semver without leading v, got: $SDK_VERSION" >&2
  exit 1
fi

export LINGTU_ROOT="$ROOT_DIR"
export LINGTU_VERSION="$VERSION"
export LINGTU_SDK_VERSION="$SDK_VERSION"
export LINGTU_SYNC_CHECK="$CHECK_ONLY"

PYTHON_BIN="${PYTHON:-}"
if [[ -z "$PYTHON_BIN" ]]; then
  if command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN=python3
  elif command -v python >/dev/null 2>&1; then
    PYTHON_BIN=python
  else
    echo "ERROR: python3 or python is required" >&2
    exit 1
  fi
fi

"$PYTHON_BIN" <<'PY'
from __future__ import annotations

import json
import os
import re
from pathlib import Path

try:
    import tomllib  # Python 3.11+
except ModuleNotFoundError:
    tomllib = None

root = Path(os.environ["LINGTU_ROOT"])
version = os.environ["LINGTU_VERSION"]
sdk_version = os.environ["LINGTU_SDK_VERSION"]
check_only = os.environ.get("LINGTU_SYNC_CHECK") == "1"
stale: list[Path] = []


def write_if_changed(path: Path, text: str) -> None:
    old = path.read_text(encoding="utf-8")
    if old == text:
        return
    if check_only:
        stale.append(path)
        print(f"  stale: {path.relative_to(root)}")
        return
    path.write_text(text, encoding="utf-8")
    print(f"  {path.relative_to(root)}")


def replace_toml_section_string(path: Path, section: str, key: str, value: str) -> None:
    if not path.exists():
        return
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    in_section = False
    replaced = False
    header = f"[{section}]"
    key_re = re.compile(rf'^(\s*{re.escape(key)}\s*=\s*)"[^"]+"(.*)$')

    for idx, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            in_section = stripped == header
            continue
        if not in_section:
            continue

        newline = ""
        body = line
        if body.endswith("\r\n"):
            body = body[:-2]
            newline = "\r\n"
        elif body.endswith("\n"):
            body = body[:-1]
            newline = "\n"

        match = key_re.match(body)
        if match:
            lines[idx] = f'{match.group(1)}"{value}"{match.group(2)}{newline}'
            replaced = True
            break

    if not replaced:
        raise SystemExit(f"ERROR: expected {key} in [{section}] of {path}")
    write_if_changed(path, "".join(lines))


def sync_cargo_lock_packages(lock_path: Path, pkg_names: set[str], target_version: str) -> None:
    if not lock_path.exists():
        return
    text = lock_path.read_text(encoding="utf-8")
    updated = text
    for name in sorted(pkg_names):
        pattern = rf'(\[\[package\]\]\r?\nname = "{re.escape(name)}"\r?\nversion = )"[^"]+"'
        updated, count = re.subn(pattern, rf'\g<1>"{target_version}"', updated, count=1)
        if count != 1:
            raise SystemExit(f"ERROR: expected one {name!r} package entry in {lock_path.relative_to(root)}")
    write_if_changed(lock_path, updated)


print(f"==> Syncing LingTu runtime version: {version}")

replace_toml_section_string(root / "pyproject.toml", "project", "version", version)

uv_lock = root / "uv.lock"
if uv_lock.exists():
    text = uv_lock.read_text(encoding="utf-8")
    new, count = re.subn(
        r'(\[\[package\]\]\r?\nname = "lingtu"\r?\nversion = )"[^"]+"',
        rf'\g<1>"{version}"',
        text,
        count=1,
    )
    if count != 1:
        raise SystemExit("ERROR: expected one lingtu package entry in uv.lock")
    write_if_changed(uv_lock, new)

def workspace_member_package_names(cargo_toml: Path) -> set[str]:
    text = cargo_toml.read_text(encoding="utf-8")
    if tomllib is not None:
        members = tomllib.loads(text).get("workspace", {}).get("members", [])
    else:
        match = re.search(r"(?ms)^\[workspace\]\s.*?^\s*members\s*=\s*\[(.*?)\]", text)
        members = re.findall(r'"([^"]+)"', match.group(1)) if match else []
    names: set[str] = set()
    for member in members:
        member_toml = root / member / "Cargo.toml"
        if not member_toml.is_file():
            continue
        member_text = member_toml.read_text(encoding="utf-8")
        if tomllib is not None:
            pkg_name = tomllib.loads(member_text).get("package", {}).get("name")
        else:
            pkg_section = re.search(r"(?ms)^\[package\]\s*(.*?)(?:^\[|\Z)", member_text)
            name_match = re.search(r'^\s*name\s*=\s*"([^"]+)"', pkg_section.group(1), re.MULTILINE) if pkg_section else None
            pkg_name = name_match.group(1) if name_match else None
        if pkg_name:
            names.add(str(pkg_name))
    return names


cargo_toml = root / "Cargo.toml"
if cargo_toml.exists():
    replace_toml_section_string(cargo_toml, "workspace.package", "version", version)
    ws_pkg_names = workspace_member_package_names(cargo_toml)
    sync_cargo_lock_packages(root / "Cargo.lock", ws_pkg_names, version)

package_json = root / "web" / "package.json"
if package_json.exists():
    data = json.loads(package_json.read_text(encoding="utf-8"))
    data["version"] = version
    write_if_changed(package_json, json.dumps(data, indent=2, ensure_ascii=False) + "\n")

package_lock = root / "web" / "package-lock.json"
if package_lock.exists():
    data = json.loads(package_lock.read_text(encoding="utf-8"))
    data["version"] = version
    if "" in data.get("packages", {}):
        data["packages"][""]["version"] = version
    write_if_changed(package_lock, json.dumps(data, indent=2, ensure_ascii=False) + "\n")

print(f"==> Syncing LingTu SDK version: {sdk_version}")

sdk_rust_toml = root / "sdk" / "rust" / "Cargo.toml"
if sdk_rust_toml.exists():
    replace_toml_section_string(sdk_rust_toml, "package", "version", sdk_version)
    sync_cargo_lock_packages(root / "sdk" / "rust" / "Cargo.lock", {"lingtu-sdk"}, sdk_version)

sdk_cpp_cmake = root / "sdk" / "cpp" / "CMakeLists.txt"
if sdk_cpp_cmake.exists():
    cmake_sdk_version = sdk_version.split("-", 1)[0].split("+", 1)[0]
    cmake_text = sdk_cpp_cmake.read_text(encoding="utf-8")
    cmake_new, count = re.subn(
        r'(project\(LingTuSDK\s+VERSION\s+)[0-9]+\.[0-9]+\.[0-9]+(\s+LANGUAGES\s+CXX\))',
        rf'\g<1>{cmake_sdk_version}\g<2>',
        cmake_text,
        count=1,
    )
    if count != 1:
        raise SystemExit("ERROR: expected project(LingTuSDK VERSION ... LANGUAGES CXX) in sdk/cpp/CMakeLists.txt")
    write_if_changed(sdk_cpp_cmake, cmake_new)

if stale:
    raise SystemExit("ERROR: version metadata is stale")

print("==> Version metadata is in sync" if check_only else "==> Done")
PY
