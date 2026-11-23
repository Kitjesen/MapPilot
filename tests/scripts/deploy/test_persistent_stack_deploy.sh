#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TEST_ROOT="$(mktemp -d)"
trap 'rm -rf -- "${TEST_ROOT}"' EXIT

# 1. Shared runtime-env.sh sets single-thread BLAS/OpenMP defaults and honors overrides.
env_defaults="$(
  env -u OMP_NUM_THREADS -u OPENBLAS_NUM_THREADS -u MKL_NUM_THREADS \
    LINGTU_CONFIG_DIR="${TEST_ROOT}/empty-config" \
    bash -c 'source "$1" && printf "%s:%s:%s\n" "$OMP_NUM_THREADS" "$OPENBLAS_NUM_THREADS" "$MKL_NUM_THREADS"' \
    _ "${ROOT}/scripts/deploy/thunder/runtime-env.sh"
)"
test "${env_defaults}" = "1:1:1"

env_override="$(
  OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=3 MKL_NUM_THREADS=4 \
    LINGTU_CONFIG_DIR="${TEST_ROOT}/empty-config" \
    bash -c 'source "$1" && printf "%s:%s:%s\n" "$OMP_NUM_THREADS" "$OPENBLAS_NUM_THREADS" "$MKL_NUM_THREADS"' \
    _ "${ROOT}/scripts/deploy/thunder/runtime-env.sh"
)"
test "${env_override}" = "2:3:4"

# 2. run_slam_dds.sh exports the same thread defaults without sourcing thunder-runtime-env.sh.
FAKE_SLAMD="${TEST_ROOT}/slamd"
cat >"${FAKE_SLAMD}" <<'EOF'
#!/usr/bin/env bash
printf '%s:%s:%s\n' "${OMP_NUM_THREADS:-}" "${OPENBLAS_NUM_THREADS:-}" "${MKL_NUM_THREADS:-}"
EOF
chmod +x "${FAKE_SLAMD}"
slam_defaults="$(
  env -u OMP_NUM_THREADS -u OPENBLAS_NUM_THREADS -u MKL_NUM_THREADS \
    LINGTU_SLAM_BIN="${FAKE_SLAMD}" \
    LINGTU_SLAM_CONFIG="${TEST_ROOT}/slam.yaml" \
    bash "${ROOT}/scripts/deploy/thunder/run_slam_dds.sh"
)"
test "${slam_defaults}" = "1:1:1"

# 3. install_services.sh enforces full persistent-stack C++ binaries in field-cpp mode
#    while keeping require_dual_release_layout compatible with minimal dual-layout fixtures.
source "${ROOT}/scripts/deploy/thunder/install_services.sh"

FULL_RELEASE="${TEST_ROOT}/release"
mkdir -p "${FULL_RELEASE}/bin" "${FULL_RELEASE}/lib" "${FULL_RELEASE}/etc/lingtu" \
  "${FULL_RELEASE}/share/lingtu" "${FULL_RELEASE}/build/nav_endpoint"
for rel in \
  bin/navd \
  bin/slamd \
  bin/mapd \
  bin/lingtu-mapctl \
  bin/lingtu_explore_dds \
  bin/lingtu_traversability_dds \
  lib/liblingtu_nav_client.so \
  build/nav_endpoint/navd \
  build/nav_endpoint/liblingtu_nav_client.so; do
  : > "${FULL_RELEASE}/${rel}"
done

CURRENT_RELEASE="${FULL_RELEASE}"
require_dual_release_layout
require_persistent_stack_binaries

for required_bin in \
  bin/navd \
  bin/slamd \
  bin/mapd \
  bin/lingtu-mapctl \
  bin/lingtu_explore_dds \
  bin/lingtu_traversability_dds \
  lib/liblingtu_nav_client.so; do
  mv "${FULL_RELEASE}/${required_bin}" "${FULL_RELEASE}/${required_bin}.bak"
  if require_persistent_stack_binaries >/dev/null 2>&1; then
    echo "require_persistent_stack_binaries unexpectedly accepted missing ${required_bin}" >&2
    exit 1
  fi
  mv "${FULL_RELEASE}/${required_bin}.bak" "${FULL_RELEASE}/${required_bin}"
done

# 4. Real lt-host.service satisfies verify_gateway_grpc_preflight.py boot-enablement safety.
PREFLIGHT_ROOT="${TEST_ROOT}/preflight"
mkdir -p "${PREFLIGHT_ROOT}/current/lib"
: > "${PREFLIGHT_ROOT}/current/lib/libfrom-manifest.so"
printf 'certificate\n' > "${PREFLIGHT_ROOT}/server.crt"
printf 'private-key\n' > "${PREFLIGHT_ROOT}/server.key"
chmod 0600 "${PREFLIGHT_ROOT}/server.key"
cat > "${PREFLIGHT_ROOT}/gateway.env" <<EOF
LINGTU_GRPC_REQUIRE_API_KEY=true
LINGTU_GRPC_API_KEY=aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
LINGTU_GRPC_TLS_CERT_FILE=${PREFLIGHT_ROOT}/server.crt
LINGTU_GRPC_TLS_KEY_FILE=${PREFLIGHT_ROOT}/server.key
EOF
chmod 0600 "${PREFLIGHT_ROOT}/gateway.env"
cat > "${PREFLIGHT_ROOT}/manifest.json" <<'EOF'
{
  "architecture": "aarch64",
  "requiredLibraries": ["libfrom-manifest.so"],
  "signature": "signed-manifest"
}
EOF

"${LINGTU_PYTHON}" - "${ROOT}/scripts/deploy/thunder/verify_gateway_grpc_preflight.py" \
  "${PREFLIGHT_ROOT}" "${ROOT}/scripts/deploy/thunder/lt-host.service" <<'PY'
import importlib.util
import sys
from pathlib import Path

script_path, root_arg, service_arg = sys.argv[1:4]
spec = importlib.util.spec_from_file_location("preflight", script_path)
assert spec and spec.loader
mod = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = mod
spec.loader.exec_module(mod)

root = Path(root_arg)
checks = mod.inspect(
    current_root=root / "current",
    service_file=Path(service_arg),
    gateway_env=root / "gateway.env",
    manifest=root / "manifest.json",
    expect_listening=False,
    unit_state={"LoadState": "loaded", "UnitFileState": "static"},
)
failed = [f"{c.name}: {c.detail}" for c in checks if not c.ok]
if failed:
    raise SystemExit("lt-host.service failed preflight: " + "; ".join(failed))
PY

echo "persistent stack deploy tests passed"
