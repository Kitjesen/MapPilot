#!/usr/bin/env bash
# Assemble a downloadable LingTu native release from already-built artifacts.
# The default path stages built artifacts under install/ before assembling a
# temporary package. It never installs or activates services.

set -euo pipefail

SCRIPT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROOT="${LINGTU_NATIVE_RELEASE_SOURCE_ROOT:-${SCRIPT_ROOT}}"
INSTALLER_SOURCE="${SCRIPT_ROOT}/scripts/deploy/install_native_release.sh"

NATIVE_EXECUTABLES=(
  build/livox_sdk2_stream/livox_sdk2_stream
  build/slam_core/slamd
  build/slam_core/slamctl
  build/dds_probe/lingtu_dds_probe
  build/driver/lingtu_driver
  build/camera_dds/lingtu_camera_dds
  build/gnss_dds/lingtu_gnss_dds
)
if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
  NATIVE_EXECUTABLES+=(build/camera_video/lingtu_camera_webrtc)
fi

NAV_EXECUTABLES=(
  navd
  lingtu_traversability_dds
  lingtu_explore_dds
  lingtu_nav_control
)
NAV_LIBRARIES=(
  liblingtu_nav_client.so
  liblingtu_inspection_evidence_bridge.so
  liblingtu_inspection.so
)
RECORDING_EXECUTABLES=(
  lingtu_recorder
  lingtu_dds_recorder
  lingtu_dds_player
  ltplay
  lingtu_dds_observer
  lingtu_camera_recorder
  lingtu_camera_player
)

# mapd is being integrated independently. A checkout that contains its build
# entrypoint declares the component available, so the release must then carry
# the complete maps runtime bundle. Clean checkouts without that entrypoint
# remain valid.
MAPD_EXECUTABLES=(
  build/maps/mapd
  build/maps/lingtu-mapctl
  build/prune/prune
)
MAP_OPT_EXECUTABLES=(
  build/map_optimization/lt_pgo
)
SURFACE_EXECUTABLES=(
  build/surface/surfaced
)

write_run_fixture() {
  local kind="$1"
  local current_path="$2"

  python3 - "${kind}" "${current_path}" <<'PY'
import json
from pathlib import Path
import sys

from lingtu.assembly.graph import ProcessSpec, load_runtime_graph
from lingtu.assembly.graph.loader import product_requirements, resolve_product_variant_spec
from lingtu.run_plan import CURRENT_RUN_SCHEMA, RunPlan

kind, current_value = sys.argv[1:]
if kind == "map":
    product = "map"
    processes = (ProcessSpec("maps", "systemd", "lt-maps.service", 10, 5, "mode"),)
elif kind == "transaction":
    product = "nav"
    processes = (
        ProcessSpec("driver", "systemd", "lt-driver.service", 10, 5, "mode"),
        ProcessSpec("nav", "systemd", "navd.service", 20, 5, "mode"),
    )
else:
    raise SystemExit(f"unknown RunPlan fixture: {kind}")

spec = resolve_product_variant_spec(product, load_runtime_graph().products[product])
required_topics, required_capabilities = product_requirements(product, spec)

plan = RunPlan.create(
    product=product,
    env="real",
    robot="unitree/go2",
    process_control="systemd",
    modules=(),
    processes=processes,
    available_processes=processes,
    stop_before_start=tuple(process.target for process in processes),
    required_topics=required_topics,
    required_capabilities=required_capabilities,
    critical_modules=(),
    route_contract=None,
    host_config={},
    lifecycle={},
    native_nav={
        "control_mode": "test",
        "global_planner": "octoplanner3d",
        "publish_cmd_vel": False,
        "check_obstacle": False,
        "use_traversability_cost": False,
        "allow_teleop_takeover": False,
        "teleop_local_planner": False,
    },
)
product_session_id = "product-package-test"
plan_path = plan.write(Path(current_value).parent / f"plan-{product_session_id}.json")
Path(current_value).write_text(
    json.dumps(
        {
            "schema_version": CURRENT_RUN_SCHEMA,
            "product": plan.product,
            "product_variant": plan.product_variant,
            "env": plan.env,
            "run_plan_path": str(plan_path),
            "committed_at": 0.0,
            "product_session_id": product_session_id,
            "map_name": "plant-a" if kind == "transaction" else None,
        }
    )
    + "\n",
    encoding="utf-8",
)
PY
}

list_checkout_files() {
  local source_root="$1"
  local relative

  {
    git -C "${source_root}" ls-files --cached -z
    git -C "${source_root}" ls-files \
      --others --exclude-standard -z -- \
      src config scripts tools web \
      docs/customer-deployment.md docs/operations.md docs/getting-started.md \
      pyproject.toml uv.lock VERSION Makefile README.md
  } \
    | LC_ALL=C sort -zu \
    | while IFS= read -r -d '' relative; do
        if [[ -e "${source_root}/${relative}" || -L "${source_root}/${relative}" ]]; then
          printf '%s\0' "${relative}"
        fi
      done
}

run_self_test() {
  local PYTHONPATH="${SCRIPT_ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}"
  local LINGTU_CAMERA_DRIVER=orbbec_native
  local test_root
  local output_dir
  local install_prefix
  local relative
  local tarball
  local manifest
  local system_manifest
  local key_file
  local unsigned_output
  local extracted_package
  local mapd_tarball
  local tar_listing
  local mapd_tar_listing
  local mapd_missing_output
  local map_optimization_missing_output
  local surface_missing_output
  local preflight_output
  local unexpected_root_output
  local fake_control
  local success_root
  local stopped_root
  local first_root
  local first_output
  local plain_root
  local plain_output
  local stopped_failure_root
  local failure_root
  local link_failure_root
  local fake_ln_dir
  local fake_mv_dir
  local real_mv
  local link_failure_output
  local header_output
  local realsense_missing_output
  local realsense_tarball
  local realsense_listing

  export PYTHONPATH LINGTU_CAMERA_DRIVER

  test_root="$(mktemp -d "${TMPDIR:-/tmp}/lingtu-native-release-test.XXXXXX")"
  output_dir="${test_root}/output"
  install_prefix="${test_root}/install/linux-aarch64/Release"
  cleanup_self_test() {
    if [[ -d "${test_root}" \
        && "$(basename "${test_root}")" == lingtu-native-release-test.* ]]; then
      rm -rf -- "${test_root}"
    fi
  }
  trap cleanup_self_test RETURN

  mkdir -p \
    "${test_root}/source/config/system/settings" \
    "${test_root}/source/docs" \
    "${test_root}/source/sim/runtime/qualification" \
    "${test_root}/source/src/diagnostics/field" \
    "${test_root}/source/src/nav/cpp" \
    "${test_root}/source/src/nav/inspection" \
    "${test_root}/source/scripts/deploy" \
    "${test_root}/source/web/dist/assets" \
    "${install_prefix}/bin" \
    "${install_prefix}/etc/lingtu" \
    "${install_prefix}/lib/extensions/depthengine" \
    "${install_prefix}/lib/lingtu/video/bin" \
    "${install_prefix}/lib/lingtu/video/lib/aarch64-linux-gnu/gstreamer-1.0" \
    "${install_prefix}/lib/lingtu/video/libexec/gstreamer-1.0" \
    "${install_prefix}/share/lingtu/schemas"
  printf '0.0.0\n' > "${test_root}/source/VERSION"
  printf 'native release self-test\n' > "${test_root}/source/config/self-test.txt"
  printf 'native: true\n' \
    > "${test_root}/source/config/system/settings/self-test.yaml"
  printf 'runtime_evidence = True\n' \
    > "${test_root}/source/src/diagnostics/field/runtime_evidence.py"
  : > "${test_root}/source/sim/__init__.py"
  : > "${test_root}/source/sim/runtime/qualification/__init__.py"
  install -m 0644 \
    "${SCRIPT_ROOT}/sim/runtime/qualification/visual_acceptance.py" \
    "${test_root}/source/sim/runtime/qualification/visual_acceptance.py"
  install -m 0644 \
    "${SCRIPT_ROOT}/scripts/deploy/python-runtime.sh" \
    "${test_root}/source/scripts/deploy/python-runtime.sh"
  install -m 0644 "${SCRIPT_ROOT}/scripts/deploy/prepare_runtime.py" \
    "${test_root}/source/scripts/deploy/prepare_runtime.py"
  install -m 0644 "${SCRIPT_ROOT}/docs/operations.md" \
    "${test_root}/source/docs/operations.md"
  printf 'internal only\n' > "${test_root}/source/src/nav/cpp/internal.hpp"
  : > "${test_root}/source/src/nav/inspection/__init__.py"
  printf 'runtime = True\n' > "${test_root}/source/src/nav/inspection/service.py"
  printf 'internal only\n' > "${test_root}/source/src/nav/inspection/internal.hpp"
  printf 'removed before packaging\n' > "${test_root}/source/config/deleted.txt"
  mkdir -p \
    "${test_root}/source/paper" \
    "${test_root}/source/tools/bench" \
    "${test_root}/source/tests/unit" \
    "${test_root}/source/web/src"
  printf 'paper artifact\n' > "${test_root}/source/paper/leak.pdf"
  printf 'bench script\n' > "${test_root}/source/tools/bench/leak.py"
  printf 'unit test\n' > "${test_root}/source/tests/unit/test_leak.py"
  printf 'export default null;\n' > "${test_root}/source/web/src/App.tsx"
  printf '/web/dist/\n' > "${test_root}/source/.gitignore"
  printf '<html>Dashboard self-test</html>\n' \
    > "${test_root}/source/web/dist/index.html"
  printf 'console.log("dashboard self-test");\n' \
    > "${test_root}/source/web/dist/assets/self-test.js"
  git -C "${test_root}/source" init -q
  git -C "${test_root}/source" add VERSION config sim src scripts .gitignore paper tools tests web/src
  rm "${test_root}/source/config/deleted.txt"
  mkdir -p "${test_root}/source/src/message"
  printf 'CURRENT_CONTRACT = True\n' \
    > "${test_root}/source/src/message/current_contract.py"

  for relative in "${NATIVE_EXECUTABLES[@]}"; do
    mkdir -p "$(dirname "${test_root}/source/${relative}")"
    install -m 0755 /dev/null "${test_root}/source/${relative}"
    install -m 0755 /dev/null "${install_prefix}/bin/$(basename "${relative}")"
  done
  mkdir -p "${test_root}/source/build/orbbec_native/lib/extensions/depthengine"
  install -m 0755 /dev/null "${test_root}/source/build/orbbec_native/orbbec_capture"
  install -m 0755 /dev/null "${install_prefix}/bin/orbbec_capture"
  install -m 0644 /dev/null \
    "${test_root}/source/build/orbbec_native/lib/libOrbbecSDK.so.2"
  ln -s libOrbbecSDK.so.2 \
    "${test_root}/source/build/orbbec_native/lib/libOrbbecSDK.so"
  install -m 0644 /dev/null \
    "${test_root}/source/build/orbbec_native/lib/extensions/depthengine/libdepthengine.so"
  install -m 0644 /dev/null "${install_prefix}/lib/libOrbbecSDK.so"
  install -m 0644 /dev/null \
    "${install_prefix}/lib/extensions/depthengine/libdepthengine.so"
  for relative in "${NAV_EXECUTABLES[@]}"; do
    install -m 0755 /dev/null "${install_prefix}/bin/${relative}"
  done
  for relative in "${NAV_LIBRARIES[@]}"; do
    install -m 0644 /dev/null "${install_prefix}/lib/${relative}"
  done
  printf '%s\n' aarch64 > "${install_prefix}/lib/lingtu/video/runtime-arch"
  cat > "${install_prefix}/lib/lingtu/video/env.sh" <<'EOF'
_lingtu_video_prefix="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PATH="${_lingtu_video_prefix}/bin:${PATH}"
export GST_PLUGIN_PATH="${_lingtu_video_prefix}/lib/aarch64-linux-gnu/gstreamer-1.0"
export GST_PLUGIN_SCANNER="${_lingtu_video_prefix}/libexec/gstreamer-1.0/gst-plugin-scanner"
unset _lingtu_video_prefix
EOF
  install -m 0644 /dev/null \
    "${install_prefix}/lib/lingtu/video/lib/aarch64-linux-gnu/gstreamer-1.0/libgstwebrtcsink.so"
  install -m 0755 /dev/null \
    "${install_prefix}/lib/lingtu/video/libexec/gstreamer-1.0/gst-plugin-scanner"
  install -m 0755 /dev/null \
    "${install_prefix}/lib/lingtu/video/bin/gst-inspect-1.0"
  for relative in "${RECORDING_EXECUTABLES[@]}"; do
    install -m 0755 /dev/null "${install_prefix}/bin/${relative}"
  done
  printf 'native release config\n' > "${install_prefix}/etc/lingtu/self-test.txt"
  printf 'module lingtu {}\n' > "${install_prefix}/share/lingtu/schemas/messages.idl"

  if ! python3 -c 'import cryptography' >/dev/null 2>&1; then
    echo "package self-test requires cryptography to sign a release" >&2
    return 1
  fi
  key_file="${test_root}/test-signing-key.pem"
  python3 - "${key_file}" <<'PY'
from pathlib import Path
import sys

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding, NoEncryption, PrivateFormat

key = Ed25519PrivateKey.generate()
Path(sys.argv[1]).write_bytes(
    key.private_bytes(Encoding.PEM, PrivateFormat.PKCS8, NoEncryption())
)
PY
  export LINGTU_NATIVE_RELEASE_SIGNING_KEY="${key_file}"

  if unsigned_output="$(
    env -u LINGTU_NATIVE_RELEASE_SIGNING_KEY \
      LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.0 "${test_root}/output-unsigned" 2>&1
  )"; then
    echo "packager accepted a release without a signing key" >&2
    return 1
  fi
  grep -Fq 'refusing to write an empty signature' <<<"${unsigned_output}"
  if [[ -e "${test_root}/output-unsigned" ]] \
      && grep -R -F '"signature": ""' "${test_root}/output-unsigned" >/dev/null 2>&1; then
    echo "packager wrote an empty signature" >&2
    return 1
  fi
  test ! -e "${test_root}/output-unsigned"

  # A map-optimizer build entrypoint makes lt_pgo a required release artifact.
  # Prove that omission fails before supplying the fixture binary.
  mkdir -p "${test_root}/source/scripts/build"
  install -m 0755 "${SCRIPT_ROOT}/scripts/build/build_map_opt.sh" \
    "${test_root}/source/scripts/build/build_map_opt.sh"
  if map_optimization_missing_output="$(
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.0 "${test_root}/output-map-opt-missing" 2>&1
  )"; then
    echo "packager accepted a map optimizer without lt_pgo" >&2
    return 1
  fi
  grep -Fq \
    "Standard install prefix is missing executable: ${install_prefix}/bin/lt_pgo" \
    <<<"${map_optimization_missing_output}"
  printf '#!/usr/bin/env bash\nprintf "map optimizer fixture\\n"\n' \
    > "${install_prefix}/bin/lt_pgo"
  chmod 0755 "${install_prefix}/bin/lt_pgo"

  install -m 0755 "${SCRIPT_ROOT}/scripts/build/build_surfaced.sh" \
    "${test_root}/source/scripts/build/build_surfaced.sh"
  if surface_missing_output="$(
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.0 "${test_root}/output-surface-missing" 2>&1
  )"; then
    echo "packager accepted a surface release without surfaced" >&2
    return 1
  fi
  grep -Fq \
    "Standard install prefix is missing executable: ${install_prefix}/bin/surfaced" \
    <<<"${surface_missing_output}"
  printf '#!/usr/bin/env bash\nprintf "surface fixture\\n"\n' \
    > "${install_prefix}/bin/surfaced"
  chmod 0755 "${install_prefix}/bin/surfaced"

  mkdir -p "${install_prefix}/include"
  : > "${install_prefix}/include/internal.hpp"
  if header_output="$(
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.0 "${test_root}/output-header" 2>&1
  )"; then
    echo "packager accepted a navigation install containing a header" >&2
    return 1
  fi
  grep -Fq 'Native navigation runtime install must not contain C/C++ headers' \
    <<<"${header_output}"
  rm -f "${install_prefix}/include/internal.hpp"
  rmdir "${install_prefix}/include"

  mkdir "${install_prefix}/debug"
  if unexpected_root_output="$(
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.0 "${test_root}/output-unexpected-root" 2>&1
  )"; then
    echo "packager accepted an unexpected install-prefix root" >&2
    return 1
  fi
  grep -Fq 'Standard install prefix has an unexpected top-level entry' \
    <<<"${unexpected_root_output}"
  rmdir "${install_prefix}/debug"

  # A robot release must work without any Web build; later packaging also
  # checks that an existing Web build is not silently bundled.
  mv "${test_root}/source/web" "${test_root}/web"

  LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
    LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
    LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
    LINGTU_NATIVE_RELEASE_SIGNING_KEY="${key_file}" \
    LINGTU_PACKAGE_DOSO_OTA=1 \
    SOURCE_DATE_EPOCH=1704067200 \
    bash "${BASH_SOURCE[0]}" v0.0.0 "${output_dir}"

  tarball="${output_dir}/lingtu-0.0.0-aarch64-native-release.tar.gz"
  manifest="${output_dir}/lingtu-0.0.0-aarch64-native-release-manifest.json"
  system_manifest="${output_dir}/lingtu-0.0.0-aarch64-native-release-system-manifest.json"
  test -s "${tarball}"
  test -s "${manifest}"
  test -s "${system_manifest}"
  (
    cd "${output_dir}"
    sha256sum -c lingtu-0.0.0-aarch64-native-release.sha256
  )
  python3 -m json.tool "${manifest}" >/dev/null
  python3 - "${manifest}" "${key_file}" "${tarball}" "${system_manifest}" <<'PY'
import json
import tarfile
from pathlib import Path
import sys

from cryptography.hazmat.primitives.serialization import load_pem_private_key

manifest_path, key_path, archive_path, system_path = sys.argv[1:]
payload = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
system = json.loads(Path(system_path).read_text(encoding="utf-8"))
assert payload["release_format"] == "lingtu.native-release.v1"
assert payload["artifacts"][0]["filename"].endswith("-native-release.tar.gz")
assert payload["artifacts"][0]["apply_action"] == "install_script"
assert payload["artifacts"][0]["install_script"] == "install_nav.sh"
assert payload["architecture"] == "aarch64"
assert payload["requiredLibraries"]
assert system["architecture"] == payload["architecture"]
assert system["requiredLibraries"] == payload["requiredLibraries"]
assert "signature" not in system
assert '"signature": ""' not in Path(manifest_path).read_text(encoding="utf-8")

def verify(document: dict) -> None:
    unsigned = dict(document)
    signature = unsigned.pop("signature")
    assert isinstance(signature, str) and signature
    canonical = json.dumps(
        unsigned,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
    )
    private = load_pem_private_key(Path(key_path).read_bytes(), password=None)
    private.public_key().verify(bytes.fromhex(signature), canonical.encode("utf-8"))

verify(payload)
prefix = "lingtu-0.0.0-aarch64-native-release/"
with tarfile.open(archive_path) as archive:
    metadata = json.loads(archive.extractfile(prefix + "metadata.json").read())
    found = []
    for member in archive.getmembers():
        if not (member.isfile() or member.issym() or member.islnk()) or not member.name.startswith(prefix + "lib/"):
            continue
        relative = member.name.removeprefix(prefix + "lib/")
        filename = relative.rsplit("/", 1)[-1]
        if filename.endswith(".so") or ".so." in filename:
            found.append(relative)
assert metadata["architecture"] == "aarch64"
assert metadata["requiredLibraries"] == payload["requiredLibraries"] == sorted(found)
verify(metadata)
assert "liblingtu_nav_client.so" in found
assert "lingtu/video/runtime-arch" not in found
assert "lingtu/video/env.sh" not in found
PY
  tar_listing="$(tar -tzf "${tarball}")"
  grep -Fq 'lingtu-0.0.0-aarch64-native-release/metadata.json' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/config/system/settings/self-test.yaml' \
    <<<"${tar_listing}"
  grep -Fq 'lingtu-0.0.0-aarch64-native-release/install_nav.sh' \
    <<<"${tar_listing}"
  grep -Fq 'lingtu-0.0.0-aarch64-native-release/scripts/deploy/prepare_runtime.py' \
    <<<"${tar_listing}" || { echo "Package is missing Python runtime preparation" >&2; return 1; }
  grep -Fq 'lingtu-0.0.0-aarch64-native-release/docs/operations.md' \
    <<<"${tar_listing}" || { echo "Package is missing customer deployment instructions" >&2; return 1; }
  if grep -Fq 'lingtu-0.0.0-aarch64-native-release/web/' <<<"${tar_listing}"; then
    echo "native release unexpectedly contains the Web application" >&2
    return 1
  fi
  for forbidden_dir in paper tools/bench tests; do
    if grep -Fq "lingtu-0.0.0-aarch64-native-release/${forbidden_dir}/" <<<"${tar_listing}"; then
      echo "native release unexpectedly contains ${forbidden_dir}/" >&2
      return 1
    fi
  done
  local doso_ota_tarball="${output_dir}/lingtu-0.0.0-doso-ota-component.tar.gz"
  test -s "${doso_ota_tarball}"
  (cd "${output_dir}" && sha256sum -c lingtu-0.0.0-doso-ota-component.sha256)
  local doso_ota_verbose
  doso_ota_verbose="$(tar -tzvf "${doso_ota_tarball}")"
  if grep -Eq '^h' <<<"${doso_ota_verbose}"; then
    echo "doso-ota component archive unexpectedly contains hardlinks" >&2
    return 1
  fi
  if grep -Eq '(^| )build/' <<<"${doso_ota_verbose}"; then
    echo "doso-ota component archive unexpectedly contains legacy build/ tree" >&2
    return 1
  fi
  local doso_ota_verify_dir="${test_root}/doso-ota-verify"
  mkdir -p "${doso_ota_verify_dir}"
  tar -xzf "${doso_ota_tarball}" -C "${doso_ota_verify_dir}"
  (cd "${doso_ota_verify_dir}" && sha256sum -c SHA256SUMS >/dev/null)
  mv "${test_root}/web" "${test_root}/source/web"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/src/nav/inspection/service.py' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/src/message/current_contract.py' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/src/diagnostics/field/runtime_evidence.py' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/sim/runtime/qualification/visual_acceptance.py' \
    <<<"${tar_listing}"
  if grep -Fq 'lingtu-0.0.0-aarch64-native-release/config/deleted.txt' \
      <<<"${tar_listing}"; then
    echo "native release contains a deleted tracked source file" >&2
    return 1
  fi
  if grep -Eq 'lingtu-0.0.0-aarch64-native-release/src/nav/cpp/' \
      <<<"${tar_listing}"; then
    echo "native release contains the internal navigation C++ tree" >&2
    return 1
  fi
  if grep -Eq 'lingtu-0.0.0-aarch64-native-release/src/nav/inspection/.*\.(c|cc|cpp|cxx|h|hpp)$' \
      <<<"${tar_listing}"; then
    echo "native release contains inspection C/C++ sources" >&2
    return 1
  fi
  for relative in "${RECORDING_EXECUTABLES[@]}"; do
    grep -Fq \
      "lingtu-0.0.0-aarch64-native-release/build/native-recording/${relative}" \
      <<<"${tar_listing}"
  done
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/camera_dds/lingtu_camera_dds' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/lib/lingtu/video/env.sh' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/lib/lingtu/video/runtime-arch' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/lib/lingtu/video/lib/aarch64-linux-gnu/gstreamer-1.0/libgstwebrtcsink.so' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/lib/lingtu/video/libexec/gstreamer-1.0/gst-plugin-scanner' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/lib/lingtu/video/bin/gst-inspect-1.0' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/orbbec_native/orbbec_capture' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/orbbec_native/lib/libOrbbecSDK.so' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/orbbec_native/lib/extensions/depthengine/libdepthengine.so' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/map_optimization/lt_pgo' \
    <<<"${tar_listing}"
  grep -Fq \
    'lingtu-0.0.0-aarch64-native-release/build/surface/surfaced' \
    <<<"${tar_listing}"
  if grep -Fq 'lingtu-0.0.0-aarch64-native-release/build/maps/mapd' \
      <<<"${tar_listing}"; then
    echo "mapd must not be inferred when its build entrypoint is absent" >&2
    return 1
  fi
  if grep -Fq 'lingtu-0.0.0-aarch64-native-release/build/maps/lingtu-mapctl' \
      <<<"${tar_listing}"; then
    echo "lingtu-mapctl must not be inferred when its build entrypoint is absent" >&2
    return 1
  fi
  mkdir -p "${test_root}/extracted"
  tar -xzf "${tarball}" -C "${test_root}/extracted"
  extracted_package="${test_root}/extracted/lingtu-0.0.0-aarch64-native-release"
  (
    cd "${extracted_package}"
    PYTHONPATH="${extracted_package}:${extracted_package}/src" \
      python3 -m sim.runtime.qualification.visual_acceptance --help >/dev/null
  )
  for relative in "${RECORDING_EXECUTABLES[@]}"; do
    test -x "${extracted_package}/build/native-recording/${relative}"
    grep -Fq \
      "build/native-recording/${relative}" \
      "${extracted_package}/config/native-release-sha256.txt"
  done
  test -x "${extracted_package}/build/camera_dds/lingtu_camera_dds"
  test -x "${extracted_package}/build/orbbec_native/orbbec_capture"
  test -f "${extracted_package}/build/orbbec_native/lib/libOrbbecSDK.so"
  test -f \
    "${extracted_package}/build/orbbec_native/lib/extensions/depthengine/libdepthengine.so"
  test -x "${extracted_package}/build/map_optimization/lt_pgo"
  test -x "${extracted_package}/bin/lt_pgo"
  cmp "${install_prefix}/bin/lt_pgo" "${extracted_package}/bin/lt_pgo"
  cmp "${install_prefix}/bin/lt_pgo" \
    "${extracted_package}/build/map_optimization/lt_pgo"
  test -x "${extracted_package}/build/surface/surfaced"
  test -x "${extracted_package}/bin/surfaced"
  cmp "${install_prefix}/bin/surfaced" "${extracted_package}/bin/surfaced"
  cmp "${install_prefix}/bin/surfaced" \
    "${extracted_package}/build/surface/surfaced"
  bash "${extracted_package}/install_nav.sh" \
    --dry-run \
    --package-dir "${extracted_package}" \
    --releases-dir "${test_root}/releases" \
    --current-link "${test_root}/current" \
    --state-dir "${test_root}/state"

  # An active Product that owns maps must be rejected before its old release
  # is stopped or the current symlink changes when mapd is absent.
  mkdir -p \
    "${test_root}/old-release/src/lingtu" \
    "${test_root}/state"
  : > "${test_root}/old-release/src/lingtu/__init__.py"
  cat > "${test_root}/old-release/src/lingtu/control.py" <<'PY'
import os
from pathlib import Path

Path(os.environ["LINGTU_NATIVE_RELEASE_STOP_SENTINEL"]).write_text("called\n")
PY
  write_run_fixture \
    map \
    "${test_root}/state/current.json"
  ln -s "${test_root}/old-release" "${test_root}/current"
  if preflight_output="$(
    LINGTU_NATIVE_RELEASE_STOP_SENTINEL="${test_root}/stop-called" \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${test_root}/releases" \
      --current-link "${test_root}/current" \
      --state-dir "${test_root}/state" 2>&1
  )"; then
    echo "installer accepted a maps Product without mapd artifacts" >&2
    return 1
  fi
  grep -Fq \
    'Active Product requires maps/mapd, but this release lacks mapd artifacts' \
    <<<"${preflight_output}"
  test ! -e "${test_root}/stop-called"
  test "$(readlink -f "${test_root}/current")" = \
    "$(readlink -f "${test_root}/old-release")"
  test ! -e "${test_root}/releases/v0.0.0"

  # A checkout that exposes the mapd build entrypoint must produce a complete
  # maps runtime bundle; missing artifacts are fatal in the normal copy path.
  mkdir -p "${test_root}/source/scripts/build"
  install -m 0755 /dev/null "${test_root}/source/scripts/build/build_mapd.sh"
  git -C "${test_root}/source" add scripts/build/build_mapd.sh
  install -m 0755 /dev/null "${install_prefix}/bin/mapd"
  install -m 0755 /dev/null "${install_prefix}/bin/lingtu-mapctl"
  if mapd_missing_output="$(
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.1 "${test_root}/output-mapd-missing" 2>&1
  )"; then
    echo "packager accepted a mapd bundle without prune" >&2
    return 1
  fi
  grep -Fq \
    "Standard install prefix is missing executable: ${install_prefix}/bin/prune" \
    <<<"${mapd_missing_output}"
  install -m 0755 /dev/null "${install_prefix}/bin/prune"
  LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
    LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
    LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
    SOURCE_DATE_EPOCH=1704067200 \
    bash "${BASH_SOURCE[0]}" v0.0.1 "${test_root}/output-mapd"
  mapd_tarball="${test_root}/output-mapd/lingtu-0.0.1-aarch64-native-release.tar.gz"
  mapd_tar_listing="$(tar -tzf "${mapd_tarball}")"
  grep -Fq 'lingtu-0.0.1-aarch64-native-release/build/maps/mapd' \
    <<<"${mapd_tar_listing}"
  grep -Fq 'lingtu-0.0.1-aarch64-native-release/build/maps/lingtu-mapctl' \
    <<<"${mapd_tar_listing}"
  grep -Fq 'lingtu-0.0.1-aarch64-native-release/build/prune/prune' \
    <<<"${mapd_tar_listing}"
  if grep -Fq 'lingtu-0.0.1-aarch64-native-release/web/' <<<"${mapd_tar_listing}"; then
    echo "native release unexpectedly bundles a separately built Web application" >&2
    return 1
  fi

  # Exercise the real installer transaction with a fake ProductControl. The
  # active Product and map must switch from the new tree, or from the restored
  # old tree after a failed activation.
  fake_control="${test_root}/fake-product-control"
  cat > "${fake_control}" <<'FAKE_CONTROL'
#!/usr/bin/env bash
set -euo pipefail

repo="$1"
action="$2"
current_link="$3"
robot="$4"
product="$5"
map_name="$6"
printf '%s|%s|%s|%s|%s|%s\n' \
  "$(basename "${repo}")" \
  "$(basename "$(readlink -f "${current_link}")")" \
  "${action}" "${robot}" "${product}" "${map_name}" \
  >> "${LINGTU_FAKE_CONTROL_LOG}"
if [[ "$(basename "${repo}")" != "old-release" \
    && "${LINGTU_FAKE_CONTROL_FAIL_NEW:-0}" == "1" ]]; then
  exit 1
fi
FAKE_CONTROL
  chmod 0755 "${fake_control}"

  # A stopped Product has no current record but can retain a release link.
  # Upgrading that tree must not start a Product or create runtime state.
  stopped_root="${test_root}/transaction-stopped"
  mkdir -p "${stopped_root}/old-release" "${stopped_root}/state"
  ln -s "${stopped_root}/old-release" "${stopped_root}/current"
  LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
    LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
    LINGTU_FAKE_CONTROL_LOG="${stopped_root}/control.log" \
    bash "${extracted_package}/install_nav.sh" \
    --dry-run \
    --package-dir "${extracted_package}" \
    --releases-dir "${stopped_root}/releases" \
    --current-link "${stopped_root}/current" \
    --state-dir "${stopped_root}/state"
  test "$(readlink -f "${stopped_root}/current")" = \
    "$(readlink -f "${stopped_root}/old-release")"
  test ! -e "${stopped_root}/releases"
  test ! -e "${stopped_root}/control.log"
  test ! -e "${stopped_root}/state/current.json"
  LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
    LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
    LINGTU_FAKE_CONTROL_LOG="${stopped_root}/control.log" \
    bash "${extracted_package}/install_nav.sh" \
    --package-dir "${extracted_package}" \
    --releases-dir "${stopped_root}/releases" \
    --current-link "${stopped_root}/current" \
    --state-dir "${stopped_root}/state"
  test "$(readlink -f "${stopped_root}/current")" = \
    "$(readlink -f "${stopped_root}/releases/v0.0.0")"
  test ! -e "${stopped_root}/control.log"
  test ! -e "${stopped_root}/state/current.json"

  # First install: no current link and no Product session. Stage the release
  # and point current at it. Do not call ProductControl or create a session.
  first_root="${test_root}/transaction-first"
  mkdir -p "${first_root}/state"
  first_output="$(
    LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
      LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
      LINGTU_FAKE_CONTROL_LOG="${first_root}/control.log" \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${first_root}/releases" \
      --current-link "${first_root}/current" \
      --state-dir "${first_root}/state"
  )"
  grep -Fq 'Host was not started' <<<"${first_output}"
  test "$(readlink -f "${first_root}/current")" = \
    "$(readlink -f "${first_root}/releases/v0.0.0")"
  test ! -e "${first_root}/control.log"
  test ! -e "${first_root}/state/current.json"
  test ! -e "${first_root}/state/session.env"

  # A directory at current is not a previous release. Leave it in place.
  plain_root="${test_root}/transaction-plain-current"
  mkdir -p "${plain_root}/current/bin" "${plain_root}/state"
  if plain_output="$(
    LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
      LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
      LINGTU_FAKE_CONTROL_LOG="${plain_root}/control.log" \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${plain_root}/releases" \
      --current-link "${plain_root}/current" \
      --state-dir "${plain_root}/state" 2>&1
  )"; then
    echo "installer replaced a non-symlink current path" >&2
    return 1
  fi
  grep -Fq 'not a symlink' <<<"${plain_output}"
  test -d "${plain_root}/current/bin"
  test ! -L "${plain_root}/current"
  test ! -e "${plain_root}/releases"
  test ! -e "${plain_root}/control.log"

  success_root="${test_root}/transaction-success"
  mkdir -p "${success_root}/old-release" "${success_root}/state"
  ln -s "${success_root}/old-release" "${success_root}/current"
  write_run_fixture \
    transaction "${success_root}/state/current.json"
  LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
    LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
    LINGTU_FAKE_CONTROL_LOG="${success_root}/control.log" \
    bash "${extracted_package}/install_nav.sh" \
    --package-dir "${extracted_package}" \
    --releases-dir "${success_root}/releases" \
    --current-link "${success_root}/current" \
    --state-dir "${success_root}/state"
  python3 - "${success_root}/control.log" <<'PY'
from pathlib import Path
import sys

assert Path(sys.argv[1]).read_text(encoding="utf-8").splitlines() == [
    "v0.0.0|v0.0.0|switch|unitree/go2|nav|plant-a",
]
PY
  test "$(readlink -f "${success_root}/current")" = \
    "$(readlink -f "${success_root}/releases/v0.0.0")"

  failure_root="${test_root}/transaction-failure"
  mkdir -p "${failure_root}/old-release" "${failure_root}/state"
  ln -s "${failure_root}/old-release" "${failure_root}/current"
  write_run_fixture \
    transaction "${failure_root}/state/current.json"
  if LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
      LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
      LINGTU_FAKE_CONTROL_LOG="${failure_root}/control.log" \
      LINGTU_FAKE_CONTROL_FAIL_NEW=1 \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${failure_root}/releases" \
      --current-link "${failure_root}/current" \
      --state-dir "${failure_root}/state"; then
    echo "installer accepted a failed Product switch" >&2
    return 1
  fi
  python3 - "${failure_root}/control.log" <<'PY'
from pathlib import Path
import sys

assert Path(sys.argv[1]).read_text(encoding="utf-8").splitlines() == [
    "v0.0.0|v0.0.0|switch|unitree/go2|nav|plant-a",
    "old-release|old-release|switch|unitree/go2|nav|plant-a",
]
PY
  test "$(readlink -f "${failure_root}/current")" = \
    "$(readlink -f "${failure_root}/old-release")"

  link_failure_root="${test_root}/transaction-link-failure"
  fake_ln_dir="${test_root}/fake-bin"
  mkdir -p \
    "${link_failure_root}/old-release" \
    "${link_failure_root}/state" \
    "${fake_ln_dir}"
  ln -s "${link_failure_root}/old-release" "${link_failure_root}/current"
  write_run_fixture \
    transaction \
    "${link_failure_root}/state/current.json"
  cat > "${fake_ln_dir}/ln" <<'FAKE_LN'
#!/usr/bin/env bash
set -euo pipefail

count=0
if [[ -s "${LINGTU_FAKE_LN_COUNT}" ]]; then
  count="$(<"${LINGTU_FAKE_LN_COUNT}")"
fi
count=$((count + 1))
printf '%s\n' "${count}" > "${LINGTU_FAKE_LN_COUNT}"
if [[ "${count}" -ge 2 ]]; then
  exit 1
fi
exec "${LINGTU_REAL_LN}" "$@"
FAKE_LN
  chmod 0755 "${fake_ln_dir}/ln"
  if link_failure_output="$(
    PATH="${fake_ln_dir}:${PATH}" \
      LINGTU_REAL_LN="$(command -v ln)" \
      LINGTU_FAKE_LN_COUNT="${link_failure_root}/ln-count" \
      LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
      LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
      LINGTU_FAKE_CONTROL_LOG="${link_failure_root}/control.log" \
      LINGTU_FAKE_CONTROL_FAIL_NEW=1 \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${link_failure_root}/releases" \
      --current-link "${link_failure_root}/current" \
      --state-dir "${link_failure_root}/state" 2>&1
  )"; then
    echo "installer accepted a failed rollback link replacement" >&2
    return 1
  fi
  grep -Fq 'Rollback failed; operator intervention is required' \
    <<<"${link_failure_output}"
  python3 - "${link_failure_root}/control.log" <<'PY'
from pathlib import Path
import sys

assert Path(sys.argv[1]).read_text(encoding="utf-8").splitlines() == [
    "v0.0.0|v0.0.0|switch|unitree/go2|nav|plant-a",
]
PY
  test "$(readlink -f "${link_failure_root}/current")" = \
    "$(readlink -f "${link_failure_root}/releases/v0.0.0")"

  # Link activation failure must also keep a stopped Product stopped.
  stopped_failure_root="${test_root}/transaction-stopped-link-failure"
  fake_mv_dir="${test_root}/fake-mv-bin"
  mkdir -p "${stopped_failure_root}/old-release" "${stopped_failure_root}/state"
  ln -s "${stopped_failure_root}/old-release" "${stopped_failure_root}/current"
  mkdir -p "${fake_mv_dir}"
  cat > "${fake_mv_dir}/mv" <<'FAKE_MV'
#!/usr/bin/env bash
set -euo pipefail

if [[ "$1" == "-Tf" && ! -e "${LINGTU_FAKE_MV_FAILED}" ]]; then
  "${LINGTU_REAL_MV}" "$@"
  : > "${LINGTU_FAKE_MV_FAILED}"
  exit 1
fi
exec "${LINGTU_REAL_MV}" "$@"
FAKE_MV
  chmod 0755 "${fake_mv_dir}/mv"
  real_mv="$(command -v mv)"
  if PATH="${fake_mv_dir}:${PATH}" \
      LINGTU_REAL_MV="${real_mv}" \
      LINGTU_FAKE_MV_FAILED="${stopped_failure_root}/mv-failed" \
      LINGTU_NATIVE_RELEASE_TEST_ROOT="${test_root}" \
      LINGTU_NATIVE_RELEASE_TEST_CONTROL="${fake_control}" \
      LINGTU_FAKE_CONTROL_LOG="${stopped_failure_root}/control.log" \
      bash "${extracted_package}/install_nav.sh" \
      --package-dir "${extracted_package}" \
      --releases-dir "${stopped_failure_root}/releases" \
      --current-link "${stopped_failure_root}/current" \
      --state-dir "${stopped_failure_root}/state"; then
    echo "installer accepted a failed stopped-release link activation" >&2
    return 1
  fi
  test "$(readlink -f "${stopped_failure_root}/current")" = \
    "$(readlink -f "${stopped_failure_root}/old-release")"
  test -d "${stopped_failure_root}/releases/v0.0.0"
  test -e "${stopped_failure_root}/mv-failed"
  test ! -e "${stopped_failure_root}/control.log"
  test ! -e "${stopped_failure_root}/state/current.json"

  # RealSense packages require their selected capture executable, not Orbbec.
  rm -f "${install_prefix}/bin/orbbec_capture" \
    "${install_prefix}/lib/libOrbbecSDK.so" \
    "${install_prefix}/lib/extensions/depthengine/libdepthengine.so"
  rmdir "${install_prefix}/lib/extensions/depthengine" \
    "${install_prefix}/lib/extensions"
  if realsense_missing_output="$(
    LINGTU_CAMERA_DRIVER=realsense_native \
      LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.2 "${test_root}/output-realsense-missing" 2>&1
  )"; then
    echo "packager accepted a RealSense release without realsense_capture" >&2
    return 1
  fi
  grep -Fq \
    "Standard install prefix is missing executable: ${install_prefix}/bin/realsense_capture" \
    <<<"${realsense_missing_output}"
  install -m 0755 /dev/null "${install_prefix}/bin/realsense_capture"
  if realsense_missing_output="$(
    LINGTU_CAMERA_DRIVER=realsense_native \
      LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
      LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
      LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
      SOURCE_DATE_EPOCH=1704067200 \
      bash "${BASH_SOURCE[0]}" v0.0.2 "${test_root}/output-realsense-missing-sdk" 2>&1
  )"; then
    echo "packager accepted a RealSense release without librealsense2" >&2
    return 1
  fi
  grep -Fq "Standard install prefix is missing the RealSense SDK runtime" \
    <<<"${realsense_missing_output}"
  install -m 0644 /dev/null "${test_root}/realsense-sdk-runtime"
  ln -s "${test_root}/realsense-sdk-runtime" "${install_prefix}/lib/librealsense2.so.2.55"
  LINGTU_CAMERA_DRIVER=realsense_native \
    LINGTU_NATIVE_RELEASE_SOURCE_ROOT="${test_root}/source" \
    LINGTU_NATIVE_RELEASE_INSTALL_SOURCE="${install_prefix}" \
    LINGTU_NATIVE_RELEASE_ARCH=aarch64 \
    SOURCE_DATE_EPOCH=1704067200 \
    bash "${BASH_SOURCE[0]}" v0.0.2 "${test_root}/output-realsense"
  realsense_tarball="${test_root}/output-realsense/lingtu-0.0.2-aarch64-native-release.tar.gz"
  realsense_listing="$(tar -tzf "${realsense_tarball}")"
  grep -Fq 'lingtu-0.0.2-aarch64-native-release/bin/realsense_capture' <<<"${realsense_listing}"
  grep -Fq 'lingtu-0.0.2-aarch64-native-release/build/realsense_native/realsense_capture' \
    <<<"${realsense_listing}"
  grep -Fq 'lingtu-0.0.2-aarch64-native-release/lib/librealsense2.so.2.55' \
    <<<"${realsense_listing}"
  if grep -Eq '(orbbec_capture|libOrbbecSDK|depthengine)' <<<"${realsense_listing}"; then
    echo "RealSense release unexpectedly requires Orbbec runtime artifacts" >&2
    return 1
  fi
  echo "RealSense capture selection and missing-capture/SDK checks passed"
  echo "package_native_release self-test passed"
}

if [[ "${1:-}" == "--self-test" ]]; then
  run_self_test
  exit 0
fi

CAMERA_DRIVER="${LINGTU_CAMERA_DRIVER:-orbbec_native}"
case "${CAMERA_DRIVER}" in
  orbbec_native) CAMERA_CAPTURE=build/orbbec_native/orbbec_capture ;;
  realsense_native) CAMERA_CAPTURE=build/realsense_native/realsense_capture ;;
  *) echo "Unsupported camera driver: ${CAMERA_DRIVER}" >&2; exit 2 ;;
esac
NATIVE_EXECUTABLES+=("${CAMERA_CAPTURE}")

VERSION="${1:-}"
OUTPUT_DIR="${2:-${ROOT}/dist}"

if [[ ! "${VERSION}" =~ ^v[0-9]+[.][0-9]+[.][0-9]+([+-][0-9A-Za-z.-]+)?$ ]]; then
  echo "Usage: $0 <vMAJOR.MINOR.PATCH> [output-directory]" >&2
  exit 2
fi

ARCH_RAW="${LINGTU_NATIVE_RELEASE_ARCH:-$(dpkg --print-architecture 2>/dev/null || uname -m)}"
case "${ARCH_RAW}" in
  arm64|aarch64)
    ARCH="aarch64"
    ;;
  amd64|x86_64)
    ARCH="x86_64"
    ;;
  *)
    echo "Unsupported native release architecture: ${ARCH_RAW}" >&2
    exit 2
    ;;
esac

PLATFORM="${LINGTU_NATIVE_RELEASE_PLATFORM:-linux}"
if [[ "${PLATFORM}" != linux ]]; then
  echo "Native OTA packaging supports Linux only; use CMake install for ${PLATFORM}." >&2
  exit 2
fi
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
INSTALL_PREFIX="${LINGTU_NATIVE_RELEASE_INSTALL_SOURCE:-${ROOT}/install/${PLATFORM}-${ARCH}/${BUILD_TYPE}}"

for command_name in cmake git install python3 rsync sha256sum tar gzip; do
  if ! command -v "${command_name}" >/dev/null 2>&1; then
    echo "Required packaging command is missing: ${command_name}" >&2
    exit 2
  fi
done

# An empty signature cannot pass the gateway preflight. Fail before any
# manifest or archive is written.
if [[ -z "${LINGTU_NATIVE_RELEASE_SIGNING_KEY:-}" || ! -f "${LINGTU_NATIVE_RELEASE_SIGNING_KEY}" ]]; then
  echo "Native release packaging requires LINGTU_NATIVE_RELEASE_SIGNING_KEY; refusing to write an empty signature" >&2
  exit 1
fi
python3 - "${LINGTU_NATIVE_RELEASE_SIGNING_KEY}" <<'PY'
from pathlib import Path
import sys

try:
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
    from cryptography.hazmat.primitives.serialization import load_pem_private_key
except ImportError as exc:
    raise SystemExit("cryptography is required to sign a native release") from exc

key = load_pem_private_key(Path(sys.argv[1]).read_bytes(), password=None)
if not isinstance(key, Ed25519PrivateKey):
    raise SystemExit("native release signing key must be Ed25519")
PY

VERSION_CLEAN="${VERSION#v}"
PACKAGE_NAME="lingtu-${VERSION_CLEAN}-${ARCH}-native-release"
mkdir -p "${OUTPUT_DIR}"
OUTPUT_DIR="$(cd "${OUTPUT_DIR}" && pwd)"

STAGING_DIR="$(mktemp -d "${TMPDIR:-/tmp}/lingtu-native-release.XXXXXX")"
cleanup() {
  if [[ -d "${STAGING_DIR}" \
      && "$(basename "${STAGING_DIR}")" == lingtu-native-release.* ]]; then
    rm -rf -- "${STAGING_DIR}"
  fi
}
trap cleanup EXIT

PACKAGE_ROOT="${STAGING_DIR}/${PACKAGE_NAME}"
mkdir -p "${PACKAGE_ROOT}"

ROBOT_MESH_SOURCE_EXCLUDES=()
ROBOT_MESH_ETC_EXCLUDES=()
if [[ -n "${LINGTU_PACKAGE_ROBOT:-}" && -d "${ROOT}/config/robots" ]]; then
  TARGET_ROBOT_VENDOR="${LINGTU_PACKAGE_ROBOT%%/*}"
  for vendor_dir in "${ROOT}/config/robots/"*; do
    [[ -d "${vendor_dir}" ]] || continue
    vendor_name="$(basename "${vendor_dir}")"
    if [[ "${vendor_name}" != "${TARGET_ROBOT_VENDOR}" ]]; then
      ROBOT_MESH_SOURCE_EXCLUDES+=("--exclude=/config/robots/${vendor_name}/*/description/meshes/***")
      ROBOT_MESH_ETC_EXCLUDES+=("--exclude=/robots/${vendor_name}/*/description/meshes/***")
    fi
  done
fi

# Mirror the deployable Host tree while omitting development-only and explicit
# compatibility surfaces. Native LTLIO only needs its runtime config here;
# the algorithm implementation is already linked into the packaged binary.
list_checkout_files "${ROOT}" \
  | rsync -a \
  --from0 \
  --files-from=- \
  --prune-empty-dirs \
  --exclude='/.git/***' \
  --exclude='/.github/***' \
  --exclude='/build/***' \
  --exclude='/dist/***' \
  --exclude='/web/***' \
  --exclude='/log/***' \
  --exclude='/logs/***' \
  --exclude='/.lingtu/***' \
  --exclude='/.pytest_cache/***' \
  --exclude='/.mypy_cache/***' \
  --exclude='/.ruff_cache/***' \
  --exclude='/**/__pycache__/***' \
  --exclude='*.pyc' \
  --exclude='/tools/calibration/***' \
  --exclude='/tools/simstudio/***' \
  --exclude='/tools/bench/***' \
  --exclude='/tools/datasets/***' \
  --exclude='/tools/robot/***' \
  --exclude='/paper/***' \
  --exclude='/result/***' \
  --exclude='/designs/***' \
  --exclude='/datasets/***' \
  "${ROBOT_MESH_SOURCE_EXCLUDES[@]}" \
  --include='/docs/' \
  --include='/docs/customer-deployment.md' \
  --include='/docs/operations.md' \
  --include='/docs/getting-started.md' \
  --exclude='/docs/***' \
  --exclude='/integrations/***' \
  --exclude='/launch/***' \
  --exclude='/research/***' \
  --include='/sim/' \
  --include='/sim/__init__.py' \
  --include='/sim/runtime/' \
  --include='/sim/runtime/qualification/***' \
  --include='/sim/packages/' \
  --include='/sim/packages/robots/' \
  --include='/sim/packages/robots/doso/' \
  --include='/sim/packages/robots/doso/thunder_v4/' \
  --include='/sim/packages/robots/doso/thunder_v4/meshes/***' \
  --exclude='/sim/***' \
  --exclude='/tests/***' \
  --exclude='/third_party/***' \
  --exclude='/docker/***' \
  --exclude='/docker-compose.yml' \
  --exclude='/docker-compose.dev.yml' \
  --include='/src/' \
  --include='/src/localization/' \
  --exclude='/src/nav/cpp/***' \
  --exclude='/src/kernels/**/*.rs' \
  --exclude='/src/kernels/**/Cargo.toml' \
  --exclude='/src/kernels/**/Cargo.lock' \
  --exclude='/src/kernels/**/*.c' \
  --exclude='/src/kernels/**/*.cpp' \
  --exclude='/src/kernels/**/*.h' \
  --exclude='/src/kernels/**/*.hpp' \
  --exclude='/src/kernels/**/CMakeLists.txt' \
  --exclude='/src/nav/inspection/*.c' \
  --exclude='/src/nav/inspection/*.cc' \
  --exclude='/src/nav/inspection/*.cpp' \
  --exclude='/src/nav/inspection/*.cxx' \
  --exclude='/src/nav/inspection/*.h' \
  --exclude='/src/nav/inspection/*.hpp' \
  --exclude='/src/nav/inspection/README.md' \
  --exclude='/scripts/deploy/s100p/***' \
  "${ROOT}/" "${PACKAGE_ROOT}/"

if [[ -e "${PACKAGE_ROOT}/src/nav/cpp" ]]; then
  echo "Native release must not contain internal source: src/nav/cpp" >&2
  exit 1
fi
if find "${PACKAGE_ROOT}/src/nav/inspection" -type f \
    \( -name '*.c' -o -name '*.cc' -o -name '*.cpp' -o -name '*.cxx' \
       -o -name '*.h' -o -name '*.hpp' -o -name CMakeLists.txt \) \
    -print -quit | grep -q .; then
  echo "Native release must not contain inspection C/C++ sources" >&2
  exit 1
fi

reset_install_directory() {
  local directory="$1"
  mkdir -p "${directory}"
  find "${directory}" -mindepth 1 -delete
}

install_cmake_tree() {
  local build_directory="$1"
  if [[ ! -f "${build_directory}/cmake_install.cmake" ]]; then
    echo "Native CMake build tree is not installable: ${build_directory}" >&2
    exit 1
  fi
  cmake --install "${build_directory}" \
    --prefix "${INSTALL_PREFIX}" \
    --component lingtu_runtime
}

install_pure_rust_nav_endpoint() {
  local build_directory="$1"
  local sources=()
  local item
  for item in "${NAV_EXECUTABLES[@]}"; do
    sources+=("${build_directory}/${item}")
  done
  cp -a -- "${sources[@]}" "${INSTALL_PREFIX}/bin/"
  for item in "${NAV_EXECUTABLES[@]}"; do
    chmod 0755 "${INSTALL_PREFIX}/bin/${item}"
  done
  install -m 0644 "${build_directory}/liblingtu_nav_client.so" \
    "${INSTALL_PREFIX}/lib/liblingtu_nav_client.so"
  if cmp -s \
      "${build_directory}/liblingtu_nav_client.so" \
      "${build_directory}/liblingtu_inspection_evidence_bridge.so"; then
    ln -f \
      "${INSTALL_PREFIX}/lib/liblingtu_nav_client.so" \
      "${INSTALL_PREFIX}/lib/liblingtu_inspection_evidence_bridge.so"
  else
    install -m 0644 "${build_directory}/liblingtu_inspection_evidence_bridge.so" \
      "${INSTALL_PREFIX}/lib/liblingtu_inspection_evidence_bridge.so"
  fi
  install -m 0644 "${build_directory}/inspection/liblingtu_inspection.so" \
    "${INSTALL_PREFIX}/lib/liblingtu_inspection.so"
}

install_pure_rust_bin_list() {
  local build_directory="$1"
  shift
  local sources=()
  local item
  for item in "$@"; do
    sources+=("${build_directory}/${item}")
  done
  if [[ "${#sources[@]}" -gt 0 ]]; then
    cp -a -- "${sources[@]}" "${INSTALL_PREFIX}/bin/"
    for item in "$@"; do
      chmod 0755 "${INSTALL_PREFIX}/bin/${item}"
    done
  fi
}

prepare_default_install_prefix() {
  if [[ "${INSTALL_PREFIX}" != "${ROOT}/install/"* ]]; then
    echo "Default native install prefix must stay under ${ROOT}/install" >&2
    exit 1
  fi
  for directory in bin lib etc share; do
    reset_install_directory "${INSTALL_PREFIX}/${directory}"
  done

  local cmake_components=(livox_sdk2_stream camera_dds driver)
  if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
    cmake_components+=(camera_video)
  fi
  for component in "${cmake_components[@]}"; do
    install_cmake_tree "${ROOT}/build/${component}"
  done

  install_pure_rust_bin_list "${ROOT}/build/slam_core" slamd slamctl
  install_pure_rust_nav_endpoint "${ROOT}/build/nav_endpoint"
  install_pure_rust_bin_list "${ROOT}/build/native-recording" "${RECORDING_EXECUTABLES[@]}"
  if git -C "${ROOT}" ls-files --error-unmatch -- \
      scripts/build/build_mapd.sh >/dev/null 2>&1; then
    install_pure_rust_bin_list "${ROOT}/build/maps" mapd lingtu-mapctl
    install_pure_rust_bin_list "${ROOT}/build/prune" prune
    mkdir -p "${INSTALL_PREFIX}/share/licenses/lingtu-prune"
    for license_file in NOTICE DUFOMap-BSD-3-Clause.txt UFOMap-BSD-3-Clause.txt; do
      install -m 0644 \
        "${ROOT}/src/kernels/maps/map_core/licenses/${license_file}" \
        "${INSTALL_PREFIX}/share/licenses/lingtu-prune/${license_file}"
    done
  fi
  if [[ -f "${ROOT}/scripts/build/build_map_opt.sh" ]]; then
    install_pure_rust_bin_list "${ROOT}/build/map_optimization" lt_pgo lt_loop_verify
  fi
  if [[ -f "${ROOT}/scripts/build/build_surfaced.sh" ]]; then
    install_pure_rust_bin_list "${ROOT}/build/surface" surfaced
  fi

  install -m 0755 \
    "${ROOT}/build/dds_probe/lingtu_dds_probe" \
    "${INSTALL_PREFIX}/bin/lingtu_dds_probe"
  install -m 0755 \
    "${ROOT}/build/gnss_dds/lingtu_gnss_dds" \
    "${INSTALL_PREFIX}/bin/lingtu_gnss_dds"
  if [[ "${CAMERA_DRIVER}" == realsense_native ]]; then
    install_cmake_tree "${ROOT}/build/realsense_native"
  else
    install -m 0755 "${ROOT}/${CAMERA_CAPTURE}" \
      "${INSTALL_PREFIX}/bin/$(basename "${CAMERA_CAPTURE}")"
  fi
  if [[ "${CAMERA_DRIVER}" == orbbec_native ]]; then
    rsync -aH --copy-unsafe-links \
      "${ROOT}/build/orbbec_native/lib/" \
      "${INSTALL_PREFIX}/lib/"
  fi
  if [[ -d "${ROOT}/build/kernels" ]]; then
    for kernel_lib in "${ROOT}/build/kernels/"*.so; do
      if [[ -f "${kernel_lib}" ]]; then
        install -m 0755 "${kernel_lib}" "${INSTALL_PREFIX}/lib/$(basename "${kernel_lib}")"
      fi
    done
    if [[ -f "${INSTALL_PREFIX}/lib/liblingtu_vision_core.so" ]] \
        && [[ -f "${INSTALL_PREFIX}/lib/lingtu_vision_core.so" ]] \
        && cmp -s \
          "${INSTALL_PREFIX}/lib/liblingtu_vision_core.so" \
          "${INSTALL_PREFIX}/lib/lingtu_vision_core.so"; then
      ln -f \
        "${INSTALL_PREFIX}/lib/liblingtu_vision_core.so" \
        "${INSTALL_PREFIX}/lib/lingtu_vision_core.so"
    fi
  fi
  rsync -a --delete "${ROBOT_MESH_ETC_EXCLUDES[@]}" "${ROOT}/config/" "${INSTALL_PREFIX}/etc/lingtu/"
  mkdir -p "${INSTALL_PREFIX}/share/lingtu/schemas"
  rsync -a \
    "${ROOT}/src/message/idl/" \
    "${INSTALL_PREFIX}/share/lingtu/schemas/"
}

if [[ -z "${LINGTU_NATIVE_RELEASE_INSTALL_SOURCE:-}" ]]; then
  prepare_default_install_prefix
fi

if find "${INSTALL_PREFIX}" -type f \( -name '*.h' -o -name '*.hpp' \) \
    -print -quit | grep -q .; then
  echo "Native navigation runtime install must not contain C/C++ headers" >&2
  exit 1
fi
unexpected_install_root="$(
  find "${INSTALL_PREFIX}" -mindepth 1 -maxdepth 1 \
    ! -name bin ! -name lib ! -name etc ! -name share -print -quit
)"
if [[ -n "${unexpected_install_root}" ]]; then
  echo "Standard install prefix has an unexpected top-level entry: ${unexpected_install_root}" >&2
  exit 1
fi

require_install_executable() {
  local name="$1"
  if [[ ! -x "${INSTALL_PREFIX}/bin/${name}" ]]; then
    echo "Standard install prefix is missing executable: ${INSTALL_PREFIX}/bin/${name}" >&2
    exit 1
  fi
}

require_install_library() {
  local name="$1"
  if [[ ! -f "${INSTALL_PREFIX}/lib/${name}" ]]; then
    echo "Standard install prefix is missing library: ${INSTALL_PREFIX}/lib/${name}" >&2
    exit 1
  fi
}

if [[ "${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]]; then
VIDEO_RUNTIME_DIR="${INSTALL_PREFIX}/lib/lingtu/video"
if [[ ! -r "${VIDEO_RUNTIME_DIR}/env.sh" || ! -r "${VIDEO_RUNTIME_DIR}/runtime-arch" ]]; then
  echo "Standard install prefix is missing the prepared camera-video runtime: ${VIDEO_RUNTIME_DIR}" >&2
  exit 1
fi
VIDEO_RUNTIME_ARCH="$(tr -d '[:space:]' < "${VIDEO_RUNTIME_DIR}/runtime-arch")"
if [[ "${VIDEO_RUNTIME_ARCH}" != "${ARCH}" ]]; then
  echo "Camera-video runtime architecture ${VIDEO_RUNTIME_ARCH} does not match release ${ARCH}" >&2
  exit 1
fi
if [[ ! -d "${VIDEO_RUNTIME_DIR}/lib" ]] \
    || [[ -z "$(find "${VIDEO_RUNTIME_DIR}/lib" -type f -name 'libgst*.so' -print -quit)" ]]; then
  echo "Standard install prefix is missing camera-video GStreamer plugins: ${VIDEO_RUNTIME_DIR}/lib" >&2
  exit 1
fi
if [[ ! -x "${VIDEO_RUNTIME_DIR}/libexec/gstreamer-1.0/gst-plugin-scanner" ]]; then
  echo "Standard install prefix is missing the camera-video plugin scanner" >&2
  exit 1
fi
if [[ ! -x "${VIDEO_RUNTIME_DIR}/bin/gst-inspect-1.0" ]]; then
  echo "Standard install prefix is missing camera-video runtime tools" >&2
  exit 1
fi
fi

for relative in "${NATIVE_EXECUTABLES[@]}"; do
  require_install_executable "$(basename "${relative}")"
done
for relative in "${NAV_EXECUTABLES[@]}"; do
  require_install_executable "${relative}"
done
for relative in "${NAV_LIBRARIES[@]}"; do
  require_install_library "${relative}"
done
if [[ ! -s "${INSTALL_PREFIX}/share/lingtu/schemas/messages.idl" ]]; then
  echo "Standard install prefix is missing the native DDS schema" >&2
  exit 1
fi
if [[ "${CAMERA_DRIVER}" == orbbec_native ]]; then
  require_install_library libOrbbecSDK.so
  if [[ ! -d "${INSTALL_PREFIX}/lib/extensions/depthengine" ]] \
      || [[ -z "$(find "${INSTALL_PREFIX}/lib/extensions/depthengine" -type f -print -quit)" ]]; then
    echo "Standard install prefix is missing Orbbec depthengine" >&2
    exit 1
  fi
elif [[ -z "$(find -L "${INSTALL_PREFIX}/lib" -maxdepth 1 -type f -name 'librealsense2.so*' -print -quit)" ]]; then
  echo "Standard install prefix is missing the RealSense SDK runtime: ${INSTALL_PREFIX}/lib/librealsense2.so*" >&2
  exit 1
fi
for relative in "${RECORDING_EXECUTABLES[@]}"; do
  require_install_executable "${relative}"
done

if git -C "${ROOT}" ls-files --error-unmatch -- \
    scripts/build/build_mapd.sh >/dev/null 2>&1; then
  for relative in "${MAPD_EXECUTABLES[@]}"; do
    require_install_executable "$(basename "${relative}")"
  done
fi
if [[ -f "${ROOT}/scripts/build/build_map_opt.sh" ]]; then
  for relative in "${MAP_OPT_EXECUTABLES[@]}"; do
    require_install_executable "$(basename "${relative}")"
  done
fi
if [[ -f "${ROOT}/scripts/build/build_surfaced.sh" ]]; then
  for relative in "${SURFACE_EXECUTABLES[@]}"; do
    require_install_executable "$(basename "${relative}")"
  done
fi

for directory in bin lib etc share; do
  if [[ -d "${INSTALL_PREFIX}/${directory}" ]]; then
    rsync -aH --copy-unsafe-links "${INSTALL_PREFIX}/${directory}/" "${PACKAGE_ROOT}/${directory}/"
  fi
done
if [[ -d "${PACKAGE_ROOT}/config" && -d "${PACKAGE_ROOT}/etc/lingtu" && -d "${INSTALL_PREFIX}/etc/lingtu" ]]; then
  rsync -aH --delete --copy-unsafe-links \
    --link-dest="${PACKAGE_ROOT}/config/" \
    "${INSTALL_PREFIX}/etc/lingtu/" "${PACKAGE_ROOT}/etc/lingtu/"
fi

copy_legacy_file() {
  local source="$1"
  local relative="$2"
  local mode="$3"
  local dest="${PACKAGE_ROOT}/${relative}"
  mkdir -p "$(dirname "${dest}")"
  if [[ -f "${source}" && ! -L "${source}" ]] && ln -f "${source}" "${dest}" 2>/dev/null; then
    return 0
  fi
  install -m "${mode}" "${source}" "${dest}"
}

stage_legacy_build_layout() {
  local relative
  for relative in "${NATIVE_EXECUTABLES[@]}"; do
    copy_legacy_file \
      "${PACKAGE_ROOT}/bin/$(basename "${relative}")" \
      "${relative}" 0755
  done
  for relative in "${NAV_EXECUTABLES[@]}"; do
    copy_legacy_file \
      "${PACKAGE_ROOT}/bin/${relative}" \
      "build/nav_endpoint/${relative}" 0755
  done
  copy_legacy_file \
    "${PACKAGE_ROOT}/lib/liblingtu_nav_client.so" \
    "build/nav_endpoint/liblingtu_nav_client.so" 0644
  copy_legacy_file \
    "${PACKAGE_ROOT}/lib/liblingtu_inspection_evidence_bridge.so" \
    "build/nav_endpoint/liblingtu_inspection_evidence_bridge.so" 0644
  copy_legacy_file \
    "${PACKAGE_ROOT}/lib/liblingtu_inspection.so" \
    "build/nav_endpoint/inspection/liblingtu_inspection.so" 0644
  for relative in "${RECORDING_EXECUTABLES[@]}"; do
    copy_legacy_file \
      "${PACKAGE_ROOT}/bin/${relative}" \
      "build/native-recording/${relative}" 0755
  done
  if git -C "${ROOT}" ls-files --error-unmatch -- \
      scripts/build/build_mapd.sh >/dev/null 2>&1; then
    for relative in "${MAPD_EXECUTABLES[@]}"; do
      copy_legacy_file \
        "${PACKAGE_ROOT}/bin/$(basename "${relative}")" \
        "${relative}" 0755
    done
  fi
  if [[ -f "${ROOT}/scripts/build/build_map_opt.sh" ]]; then
    for relative in "${MAP_OPT_EXECUTABLES[@]}"; do
      copy_legacy_file \
        "${PACKAGE_ROOT}/bin/$(basename "${relative}")" \
        "${relative}" 0755
    done
  fi
  if [[ -f "${ROOT}/scripts/build/build_surfaced.sh" ]]; then
    for relative in "${SURFACE_EXECUTABLES[@]}"; do
      copy_legacy_file \
        "${PACKAGE_ROOT}/bin/$(basename "${relative}")" \
        "${relative}" 0755
    done
  fi
  if [[ "${CAMERA_DRIVER}" == orbbec_native ]]; then
    mkdir -p "${PACKAGE_ROOT}/build/orbbec_native/lib"
    cp -a "${INSTALL_PREFIX}/lib"/libOrbbecSDK.so* \
      "${PACKAGE_ROOT}/build/orbbec_native/lib/"
    rsync -aH --copy-unsafe-links \
      "${INSTALL_PREFIX}/lib/extensions/" \
      "${PACKAGE_ROOT}/build/orbbec_native/lib/extensions/"
  fi
}

# Phase 1 rollback compatibility. Remove this legacy copy after the rollback
# horizon once every installed unit resolves release-owned bin/lib paths.
stage_legacy_build_layout

if [[ ! -f "${INSTALLER_SOURCE}" ]]; then
  echo "Native release installer source is missing: ${INSTALLER_SOURCE}" >&2
  exit 1
fi
install -m 0755 "${INSTALLER_SOURCE}" "${PACKAGE_ROOT}/install_nav.sh"

mkdir -p "${PACKAGE_ROOT}/config"
HASH_JOBS="${LINGTU_HASH_JOBS:-$(nproc 2>/dev/null || echo 4)}"
(
  cd "${PACKAGE_ROOT}"
  find bin lib etc share build -type f -print0 \
    | xargs -0 -n 8 -P "${HASH_JOBS}" sha256sum \
    | LC_ALL=C sort -k2
) > "${PACKAGE_ROOT}/config/native-release-sha256.txt"

GIT_COMMIT="$(git -C "${ROOT}" rev-parse HEAD 2>/dev/null || echo unknown)"
BUILD_EPOCH="${SOURCE_DATE_EPOCH:-$(git -C "${ROOT}" show -s --format=%ct HEAD 2>/dev/null || date +%s)}"
BUILD_TIME="$(python3 - "${BUILD_EPOCH}" <<'PY'
from datetime import datetime, timezone
import sys

print(datetime.fromtimestamp(int(sys.argv[1]), timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"))
PY
)"

python3 - \
  "${PACKAGE_ROOT}/metadata.json" \
  "${VERSION}" \
  "${ARCH}" \
  "${GIT_COMMIT}" \
  "${BUILD_TIME}" \
  "${PACKAGE_ROOT}/config/native-release-sha256.txt" \
  "${PACKAGE_ROOT}" \
  "${LINGTU_NATIVE_RELEASE_SIGNING_KEY}" <<'PY'
import json
from pathlib import Path
import sys

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import load_pem_private_key

(
    output,
    version,
    arch,
    commit,
    build_time,
    checksum_path,
    package_root,
    signing_key,
) = sys.argv[1:]
package_root = Path(package_root)
lib = package_root / "lib"

def is_shared_library(path: Path) -> bool:
    name = path.name
    return name.endswith(".so") or ".so." in name

libraries = sorted(
    path.relative_to(lib).as_posix()
    for path in lib.rglob("*")
    if path.is_file() and is_shared_library(path)
)
if not libraries:
    raise SystemExit(f"Native release lib/ contains no shared libraries: {lib}")

artifacts = []
for line in Path(checksum_path).read_text(encoding="utf-8").splitlines():
    digest, relative = line.split(maxsplit=1)
    artifacts.append({"path": relative, "sha256": digest})

payload = {
    "schema_version": "lingtu.native-release.v1",
    "version": version,
    "architecture": arch,
    "git_commit": commit,
    "build_time": build_time,
    "data_plane": "native_typed_dds",
    "requiredLibraries": libraries,
    "artifacts": artifacts,
}
key = load_pem_private_key(Path(signing_key).read_bytes(), password=None)
if not isinstance(key, Ed25519PrivateKey):
    raise SystemExit("native release signing key must be Ed25519")
canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
payload["signature"] = key.sign(canonical.encode("utf-8")).hex()
if not payload["signature"]:
    raise SystemExit("native release signature is empty")
Path(output).write_text(
    json.dumps(payload, indent=2, sort_keys=True) + "\n",
    encoding="utf-8",
)
PY

if [[ -n "${LINGTU_STAGE_DIR:-}" ]]; then
  STAGE_TARGET="${LINGTU_STAGE_DIR}/${PACKAGE_NAME}"
  mkdir -p "${LINGTU_STAGE_DIR}"
  rm -rf -- "${STAGE_TARGET}"
  mv -- "${PACKAGE_ROOT}" "${STAGE_TARGET}"
  echo "Native release staged directory: ${STAGE_TARGET}"
  exit 0
fi

TARBALL="${OUTPUT_DIR}/${PACKAGE_NAME}.tar.gz"
SHA_FILE="${OUTPUT_DIR}/${PACKAGE_NAME}.sha256"
MANIFEST="${OUTPUT_DIR}/${PACKAGE_NAME}-manifest.json"
SYSTEM_MANIFEST="${OUTPUT_DIR}/${PACKAGE_NAME}-system-manifest.json"

GZIP_LEVEL="${LINGTU_GZIP_LEVEL:-6}"
if command -v pigz >/dev/null 2>&1; then
  GZIP_CMD=(pigz -n "-${GZIP_LEVEL}")
else
  GZIP_CMD=(gzip -n "-${GZIP_LEVEL}")
fi

tar \
  --sort=name \
  --mtime="@${BUILD_EPOCH}" \
  --owner=0 \
  --group=0 \
  --numeric-owner \
  -C "${STAGING_DIR}" \
  -cf - "${PACKAGE_NAME}" \
  | "${GZIP_CMD[@]}" > "${TARBALL}"

TARBALL_SHA="$(sha256sum "${TARBALL}" | awk '{print $1}')"
printf '%s  %s\n' "${TARBALL_SHA}" "$(basename "${TARBALL}")" > "${SHA_FILE}"

python3 - \
  "${MANIFEST}" \
  "${SYSTEM_MANIFEST}" \
  "${TARBALL}" \
  "${TARBALL_SHA}" \
  "${VERSION}" \
  "${ARCH}" \
  "${GIT_COMMIT}" \
  "${BUILD_TIME}" \
  "${LINGTU_NATIVE_RELEASE_SIGNING_KEY}" \
  "${LINGTU_NATIVE_RELEASE_KEY_ID:-ota-signing-key-01}" \
  "${PACKAGE_ROOT}/metadata.json" <<'PY'
import json
from pathlib import Path
import sys

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import load_pem_private_key

(
    manifest_path,
    system_manifest_path,
    tarball_path,
    tarball_sha,
    version,
    arch,
    commit,
    build_time,
    signing_key,
    key_id,
    metadata_path,
) = sys.argv[1:]

metadata = json.loads(Path(metadata_path).read_text(encoding="utf-8"))
libraries = metadata.get("requiredLibraries")
if metadata.get("architecture") != arch:
    raise SystemExit("inner metadata architecture does not match the release architecture")
if not metadata.get("signature"):
    raise SystemExit("inner metadata signature is empty")
if not isinstance(libraries, list) or not libraries or not all(
    isinstance(item, str) and item for item in libraries
):
    raise SystemExit("inner metadata requiredLibraries is empty")

tarball = Path(tarball_path)
artifact = {
    "name": "lingtu-native-release",
    "category": "package",
    "version": version[1:],
    "filename": tarball.name,
    "sha256": tarball_sha,
    "size_bytes": tarball.stat().st_size,
    "target_path": f"/opt/lingtu/releases/{version}",
    "target_board": "nav",
    "hw_compat": ["s100p", arch],
    "apply_action": "install_script",
    "install_script": "install_nav.sh",
    "requires_reboot": False,
    "min_battery_percent": 30,
    "changelog": "LingTu native typed-DDS runtime release",
    "rollback_safe": True,
    "safety_level": "cold",
    "owner_module": "system",
    "dependencies": [],
}
manifest = {
    "schema_version": "2",
    "release_version": version,
    "release_date": build_time,
    "channel": "stable",
    "min_system_version": "1.0.0",
    "public_key_id": key_id,
    "release_format": "lingtu.native-release.v1",
    "git_commit": commit,
    "architecture": arch,
    "requiredLibraries": libraries,
    "artifacts": [artifact],
}

if not signing_key:
    raise SystemExit(
        "Native release packaging requires LINGTU_NATIVE_RELEASE_SIGNING_KEY; refusing to write an empty signature"
    )
key = load_pem_private_key(Path(signing_key).read_bytes(), password=None)
if not isinstance(key, Ed25519PrivateKey):
    raise SystemExit("native release signing key must be Ed25519")
canonical = json.dumps(
    manifest,
    sort_keys=True,
    separators=(",", ":"),
    ensure_ascii=False,
)
manifest["signature"] = key.sign(canonical.encode("utf-8")).hex()
if not manifest["signature"]:
    raise SystemExit("native release signature is empty")

Path(manifest_path).write_text(
    json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
    encoding="utf-8",
)

system_manifest = {
    "system_version": version[1:],
    "build_time": build_time,
    "release_format": "lingtu.native-release.v1",
    "architecture": arch,
    "requiredLibraries": libraries,
    "components": {
        "lingtu-native-release": {
            "version": version[1:],
            "git_commit": commit,
            "sha256": tarball_sha,
        }
    },
}
Path(system_manifest_path).write_text(
    json.dumps(system_manifest, indent=2, ensure_ascii=False) + "\n",
    encoding="utf-8",
)
PY

if [[ "${LINGTU_PACKAGE_DOSO_OTA:-0}" == "1" ]]; then
  DOSO_OTA_TARBALL="${OUTPUT_DIR}/lingtu-${VERSION_CLEAN}-doso-ota-component.tar.gz"
  DOSO_OTA_SHA="${OUTPUT_DIR}/lingtu-${VERSION_CLEAN}-doso-ota-component.sha256"
  # doso-ota rejects tar hardlinks and verifies root SHA256SUMS; omit legacy build/ copies.
  (
    cd "${PACKAGE_ROOT}"
    find . -mindepth 1 -maxdepth 1 ! -name build ! -name SHA256SUMS -printf '%P\0' \
      | xargs -0 -I{} find {} -type f -print0 \
      | xargs -0 -n 8 -P "${HASH_JOBS}" sha256sum \
      | LC_ALL=C sort -k2
  ) > "${PACKAGE_ROOT}/SHA256SUMS"
  mapfile -d '' -t DOSO_OTA_ROOTS < <(
    cd "${PACKAGE_ROOT}"
    find . -mindepth 1 -maxdepth 1 ! -name build -printf '%P\0' | LC_ALL=C sort -z
  )
  tar \
    --sort=name \
    --mtime="@${BUILD_EPOCH}" \
    --owner=0 \
    --group=0 \
    --numeric-owner \
    --hard-dereference \
    -C "${PACKAGE_ROOT}" \
    -cf - "${DOSO_OTA_ROOTS[@]}" \
    | "${GZIP_CMD[@]}" > "${DOSO_OTA_TARBALL}"
  DOSO_OTA_DIGEST="$(sha256sum "${DOSO_OTA_TARBALL}" | awk '{print $1}')"
  printf '%s  %s\n' "${DOSO_OTA_DIGEST}" "$(basename "${DOSO_OTA_TARBALL}")" > "${DOSO_OTA_SHA}"
  echo "DOSO OTA component package: ${DOSO_OTA_TARBALL}"
fi

echo "Native release package: ${TARBALL}"
echo "Native release manifest: ${MANIFEST}"
echo "Native release system manifest: ${SYSTEM_MANIFEST}"
