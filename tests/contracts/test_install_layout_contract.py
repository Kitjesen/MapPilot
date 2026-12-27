
import os
import re
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def _read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8")


def test_repository_axes_and_generated_roots_have_one_meaning() -> None:
    readme = _read("README.md")
    layout = _read("docs/architecture.md")
    gitignore = _read(".gitignore")

    for path in ("src/", "sim/", "build/", "install/", "dist/"):
        assert path in layout
    for ignored in ("build/", "install/", "dist/"):
        assert ignored in gitignore

    assert "docs/architecture.md" in readme
    assert "simulation workspace" in layout
    assert "env=sim" in layout
    for forbidden_root in ("real", "environments", "bin"):
        directory = ROOT / forbidden_root
        # Empty local directories are not part of the repository layout.
        assert not directory.exists() or not any(directory.iterdir())


def test_native_release_uses_canonical_install_tree_with_phase_one_compat() -> None:
    package = _read("scripts/deploy/package_native_release.sh")
    installer = _read("scripts/deploy/install_native_release.sh")
    service_installer = _read("scripts/deploy/thunder/install_services.sh")

    assert "LINGTU_NATIVE_RELEASE_INSTALL_SOURCE" in package
    assert "install/${PLATFORM}-${ARCH}/${BUILD_TYPE}" in package
    assert "for directory in bin lib etc share" in package
    assert '"${PACKAGE_ROOT}/${directory}/"' in package
    for directory in ("etc/lingtu", "share/lingtu"):
        assert directory in package
    assert "stage_legacy_build_layout" in package

    assert 'NAV_INSTALL_DIR="${PACKAGE_ROOT}/build/nav_endpoint"' not in package
    assert 'RECORDING_INSTALL_DIR="${PACKAGE_ROOT}/build/native-recording"' not in package
    assert '"${PACKAGE_DIR}/bin/mapd"' in installer
    assert '"${PACKAGE_DIR}/bin/lingtu-mapctl"' in installer

    assert 'CURRENT_RELEASE="${LINGTU_CURRENT_LINK:-/opt/lingtu/current}"' in (
        service_installer
    )
    assert "Install and activate a dual-layout release before switching systemd" in (
        service_installer
    )
    for sentinel in (
        "bin/navd",
        "lib/liblingtu_nav_client.so",
        "etc/lingtu",
        "share/lingtu",
        "build/nav_endpoint/navd",
        "build/nav_endpoint/liblingtu_nav_client.so",
    ):
        assert sentinel in service_installer


def test_service_installer_accepts_only_a_dual_layout_release() -> None:
    command = r"""
source scripts/deploy/thunder/install_services.sh
test_root="$(mktemp -d)"
trap 'rm -rf -- "${test_root}"' EXIT

make_canonical() {
    mkdir -p "$1/bin" "$1/lib" "$1/etc/lingtu" "$1/share/lingtu"
    : > "$1/bin/navd"
    : > "$1/lib/liblingtu_nav_client.so"
}
make_legacy() {
    mkdir -p "$1/build/nav_endpoint"
    : > "$1/build/nav_endpoint/navd"
    : > "$1/build/nav_endpoint/liblingtu_nav_client.so"
}
expect_rejected() {
    CURRENT_RELEASE="$1"
    if require_dual_release_layout >/dev/null 2>&1; then
        return 1
    fi
}

expect_rejected "${test_root}/missing"
make_canonical "${test_root}/canonical"
expect_rejected "${test_root}/canonical"
make_legacy "${test_root}/legacy"
expect_rejected "${test_root}/legacy"
make_canonical "${test_root}/dual"
make_legacy "${test_root}/dual"
CURRENT_RELEASE="${test_root}/dual"
    require_dual_release_layout
    """
    completed = subprocess.run(
        ["bash"],
        cwd=ROOT,
        input=command.encode(),
        capture_output=True,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr.decode(errors="replace")


def test_native_release_owners_install_only_published_executables() -> None:
    camera_cargo = _read("src/kernels/media/camera_rt/Cargo.toml")
    assert not (ROOT / "src/drivers/real/camera/native/CMakeLists.txt").exists()
    assert not (ROOT / "src/drivers/real/camera/native/video/CMakeLists.txt").exists()
    assert 'name = "lingtu_camera_dds"' in camera_cargo
    assert 'name = "lingtu_video_enc"' in camera_cargo
    assert 'name = "lingtu_camera_webrtc"' in camera_cargo

    motion_cargo = _read("src/kernels/drivers/motion_core/Cargo.toml")
    livox_cargo = _read("src/kernels/drivers/livox_lidar/Cargo.toml")
    assert not (ROOT / "src/drivers/real/motion").exists()
    assert not (ROOT / "src/drivers/real/lidar/sdk2_stream").exists()
    assert not (ROOT / "src/drivers/real/lidar/deps").exists()
    assert 'name = "lingtu_driver"' in motion_cargo
    assert 'name = "livox_sdk2_stream"' in livox_cargo

    mls_cargo = _read("src/kernels/nav/mls_core/Cargo.toml")
    assert not (ROOT / "src/nav/cpp").exists()
    assert not (ROOT / "src/maps/CMakeLists.txt").exists()
    assert not (ROOT / "src/maps/cpp").exists()
    assert 'name = "octoplanner3d_headless"' in mls_cargo
    assert "octoplanner3d_verify_path" not in mls_cargo
    assert "octoplanner3d_pcd_to_octomap" not in mls_cargo

    map_opt_cargo = _read("src/kernels/slam/map_opt_core/Cargo.toml")
    maps_rt_cargo = _read("src/kernels/maps/maps_rt/Cargo.toml")
    assert 'crate-type = ["rlib"]' in map_opt_cargo
    assert "lt_pgo" not in map_opt_cargo
    assert "lt_loop_verify" not in map_opt_cargo
    assert "lingtu_map_opt_core" in maps_rt_cargo

    package = _read("scripts/deploy/package_native_release.sh")
    assert 'install_pure_rust_bin_list "${ROOT}/build/camera_dds" lingtu_camera_dds' in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/camera_video"' in package
    assert "lingtu_camera_webrtc lingtu_video_enc lingtu_whep" in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/slam_core" slamd slamctl' in package
    assert "lt_pgo" not in package
    assert "lt_loop_verify" not in package
    for retired in (
        "src/localization/slam",
        "src/localization/ltlio",
        "src/localization/relocalization",
        "src/localization/online_mapping",
        "src/localization/map_optimization",
        "src/localization/leg_odometry",
    ):
        assert not (ROOT / retired).exists(), retired


def test_native_release_prune_is_pure_rust_with_preserved_licenses() -> None:
    prune_cargo = _read("src/kernels/maps/map_core/Cargo.toml")
    package = _read("scripts/deploy/package_native_release.sh")
    assert 'name = "prune"' in prune_cargo
    assert not (ROOT / "src/maps/prune/cpp").exists()
    for license_file in ("NOTICE", "DUFOMap-BSD-3-Clause.txt", "UFOMap-BSD-3-Clause.txt"):
        assert (ROOT / "src/kernels/maps/map_core/licenses" / license_file).is_file()
    assert 'install_pure_rust_bin_list "${ROOT}/build/prune" prune' in package
    assert "share/licenses/lingtu-prune" in package
    assert "build/prune/cmake_install.cmake" not in package


def test_direct_orbbec_build_is_relocatable_between_build_and_install() -> None:
    build = _read("scripts/build/build_orbbec_native.sh")
    camera = _read("src/kernels/media/camera_rt/src/camera_dds.rs")

    assert "$ORIGIN/lib:$ORIGIN/../lib" in build
    assert '-Wl,-rpath,"$PWD/$RUNTIME_LIB"' not in build
    assert '-Wl,-rpath,"$PWD/$SDK_LIB"' not in build
    assert 'capture_bin: "orbbec_capture".to_owned()' in camera
    assert "build/orbbec_native/orbbec_capture" not in camera


def test_gateway_rust_opt_in_and_release_staging_contract() -> None:
    host_unit = _read("scripts/deploy/thunder/lt-host.service")
    rust_launcher = _read("scripts/deploy/thunder/run_gateway_rust.sh")
    fast_release = _read("scripts/deploy/fast_robot_release.sh")
    packager = _read("scripts/deploy/package_native_release.sh")

    assert "Environment=LINGTU_GATEWAY_IMPL=rust" in host_unit
    assert "Environment=LINGTU_GATEWAY_BIN=/opt/lingtu/current/bin/lingtu_gateway" in host_unit
    assert "run_gateway_rust.sh" in host_unit
    assert 'exec "$${LINGTU_PYTHON}" -m lingtu.real.host' in host_unit
    assert "LINGTU_GATEWAY_BIN" in rust_launcher
    assert "scripts/build/build_gateway_rt.sh" in rust_launcher
    assert "-p lingtu_gateway" in fast_release
    assert "--bin lingtu_gateway" in fast_release
    assert "scripts/build/build_gateway_rt.sh" in fast_release
    assert "build/gateway_rt/lingtu_gateway" in packager
    assert 'install_pure_rust_bin_list "${ROOT}/build/gateway_rt" lingtu_gateway' in packager


def _bash_path(path: Path) -> str:
    if os.name != "nt":
        return str(path)
    quoted = shlex.quote(str(path))
    script = (
        f"if command -v wslpath >/dev/null 2>&1; then wslpath -a {quoted}; "
        f"elif command -v cygpath >/dev/null 2>&1; then cygpath -u {quoted}; "
        "else exit 127; fi"
    )
    res = subprocess.run(
        ["bash", "-lc", script],
        cwd=ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if res.returncode == 127:
        pytest.skip("bash with wslpath or cygpath is required")
    res.check_returncode()
    return res.stdout.strip()


# Verify lt-agent unit, catalog entry, installer wiring, pure LF, and POSIX ExecStart rules.
def test_agent_sidecar_unit_contract() -> None:
    from lingtu.real.service_catalog import install_services, service_install_unit, service_spec

    thunder = ROOT / "scripts" / "deploy" / "thunder"
    unit_path = thunder / "lt-agent.service"
    launcher_path = thunder / "run_agent_sidecar.sh"
    rust_launcher_path = thunder / "run_gateway_rust.sh"

    for path in (unit_path, launcher_path, rust_launcher_path):
        assert path.is_file(), f"missing {path}"
        assert b"\r" not in path.read_bytes(), f"CRLF detected in {path.name}"

    unit = unit_path.read_text(encoding="utf-8")
    assert "Environment=LINGTU_AGENT_HOST=127.0.0.1" in unit
    assert "Environment=LINGTU_AGENT_PORT=5051" in unit
    assert "Environment=LINGTU_ENABLE_AGENT_SIDECAR=0" in unit
    assert "Environment=LINGTU_YUNZHUO_AVOID_BRIDGE=0" in unit
    assert "Environment=LINGTU_DRIFT_WATCHDOG=0" in unit
    assert "Environment=LINGTU_BLACKBOX_ENABLED=0" in unit
    assert "Environment=LINGTU_MODE_RECONCILER_ENABLED=0" in unit
    assert "EnvironmentFile=-/run/lingtu/session.env" in unit
    assert "ExecStart=/bin/bash /opt/lingtu/current/scripts/deploy/thunder/run_agent_sidecar.sh" in unit
    assert "[Install]" not in unit
    assert "WantedBy=" not in unit

    bash_only = (re.compile(r"(?<!\$)\$\{[^}]*:-"), re.compile(r"\$\{args\[@\]\}"), re.compile(r"args=\("))
    shell_default = re.compile(r"\$\$\{[^}]*:-")
    for service_file in sorted(thunder.glob("*.service")):
        raw = service_file.read_bytes()
        assert b"\r" not in raw, f"CRLF detected in {service_file.name}"
        for line in raw.decode("utf-8").splitlines():
            if line.startswith(("ExecStart=", "ExecStartPre=", "ExecStartPost=")):
                for pattern in bash_only:
                    assert not pattern.search(line), f"{service_file.name}: {line}"
                if shell_default.search(line):
                    assert any(
                        shell in line for shell in ("/bin/bash -lc ", "/bin/sh -c ")
                    ), f"{service_file.name}: {line}"

    spec = service_spec("lt-agent")
    assert spec is not None
    assert spec.role == "semantic_sidecar"
    assert spec.optional is True
    assert spec.start_units == ("lt-agent.service",)
    assert service_install_unit("lt-agent") == "lt-agent.service"
    assert service_install_unit("agent") == "lt-agent.service"
    assert install_services("lt-agent") == ("lt-agent",)

    release_installer = _read("scripts/deploy/install_native_release.sh")
    service_installer = _read("scripts/deploy/thunder/install_services.sh")
    assert "lt-agent.service" in release_installer
    assert 'for launcher in "${thunder_dir}"/*.sh; do' in release_installer
    assert 'chmod 0755 "${launcher}"' in release_installer
    assert "lt-agent.service" in service_installer


# Verify run_gateway_rust.sh passes Wave 6 flags matching lingtu_gateway and profile-gated upstream.
@pytest.mark.skipif(shutil.which("bash") is None, reason="bash is required")
def test_gateway_rust_launcher_wiring(tmp_path: Path) -> None:
    launcher = ROOT / "scripts" / "deploy" / "thunder" / "run_gateway_rust.sh"
    launcher_sh = _bash_path(launcher)
    syntax = subprocess.run(
        ["bash", "-n", launcher_sh],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert syntax.returncode == 0, syntax.stderr

    rust_cli = _read("src/kernels/gateway/gateway_rt/src/lib.rs")
    for flag in (
        "--host",
        "--port",
        "--web-dist",
        "--maps-dir",
        "--modes-dir",
        "--whep-url",
        "--recording-root",
        "--inspection-dir",
        "--brainstem-admin-url",
        "--robot-model",
        "--profile",
        "--domain-id",
        "--agent-upstream",
        "--no-zenoh",
    ):
        assert f'"{flag}"' in rust_cli, f"lingtu_gateway missing {flag}"

    stub = tmp_path / "fake_gateway.sh"
    stub.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n', encoding="utf-8", newline="\n")
    stub_sh = _bash_path(stub)

    def run_with(extra_env: dict[str, str]) -> list[str]:
        base = {
            "LINGTU_GATEWAY_BIN": stub_sh,
            "LINGTU_ROBOT": "doso/thunder_v4",
            "LINGTU_RECORDING_ROOT": "/var/lib/lingtu/recordings",
            "LINGTU_INSPECTION_DIR": "/var/lib/lingtu/inspection",
        }
        base.update(extra_env)
        exports = " ".join(f"{k}={shlex.quote(v)}" for k, v in base.items())
        cmd = f"chmod +x {shlex.quote(stub_sh)} && env -i PATH=/usr/bin:/bin {exports} bash {shlex.quote(launcher_sh)}"
        res = subprocess.run(
            ["bash", "-lc", cmd],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
        assert res.returncode == 0, res.stderr
        return res.stdout.splitlines()

    std_args = run_with({"LINGTU_PROFILE": "standard"})
    assert "--agent-upstream" not in std_args
    assert std_args[std_args.index("--port") + 1] == "5050"
    assert std_args[std_args.index("--brainstem-admin-url") + 1] == "http://127.0.0.1:5054"
    assert std_args[std_args.index("--robot-model") + 1] == "doso/thunder_v4"
    assert std_args[std_args.index("--recording-root") + 1] == "/var/lib/lingtu/recordings"
    assert std_args[std_args.index("--inspection-dir") + 1] == "/var/lib/lingtu/inspection"

    cam_args = run_with({"LINGTU_PROFILE": "camera"})
    assert "--agent-upstream" not in cam_args

    sem_args = run_with({"LINGTU_PROFILE": "semantic"})
    assert sem_args[sem_args.index("--agent-upstream") + 1] == "http://127.0.0.1:5051"

    override_args = run_with({"LINGTU_PROFILE": "standard", "LINGTU_AGENT_UPSTREAM_URL": "http://127.0.0.1:6051"})
    assert override_args[override_args.index("--agent-upstream") + 1] == "http://127.0.0.1:6051"


# Verify run_agent_sidecar.sh skips non-semantic profiles and enforces loopback binding.
@pytest.mark.skipif(shutil.which("bash") is None, reason="bash is required")
def test_agent_sidecar_launcher(tmp_path: Path) -> None:
    launcher = ROOT / "scripts" / "deploy" / "thunder" / "run_agent_sidecar.sh"
    launcher_sh = _bash_path(launcher)
    syntax = subprocess.run(
        ["bash", "-n", launcher_sh],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert syntax.returncode == 0, syntax.stderr

    stub_py = tmp_path / "fake_python.sh"
    stub_py.write_text(
        '#!/usr/bin/env bash\n'
        'printf "ARGS=%s\\n" "$*"\n'
        'printf "SIDECAR=%s\\n" "${LINGTU_AGENT_SIDECAR:-}"\n'
        'printf "HOST=%s\\n" "${LINGTU_GATEWAY_HOST:-}"\n'
        'printf "PORT=%s\\n" "${LINGTU_GATEWAY_PORT:-}"\n'
        'printf "YUNZHUO=%s\\n" "${LINGTU_YUNZHUO_AVOID_BRIDGE:-}"\n'
        'printf "BLACKBOX=%s\\n" "${LINGTU_BLACKBOX_ENABLED:-}"\n'
        'printf "RECONCILER=%s\\n" "${LINGTU_MODE_RECONCILER_ENABLED:-}"\n',
        encoding="utf-8",
        newline="\n",
    )
    stub_sh = _bash_path(stub_py)

    def invoke(extra_env: dict[str, str]) -> subprocess.CompletedProcess[str]:
        env_map = {"LINGTU_PYTHON": stub_sh, "LINGTU_REPO": "/nonexistent"}
        env_map.update(extra_env)
        exports = " ".join(f"{k}={shlex.quote(v)}" for k, v in env_map.items())
        cmd = f"chmod +x {shlex.quote(stub_sh)} && env -i PATH=/usr/bin:/bin {exports} bash {shlex.quote(launcher_sh)}"
        return subprocess.run(
            ["bash", "-lc", cmd],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )

    for profile in ("standard", "camera"):
        skipped = invoke({"LINGTU_PROFILE": profile})
        assert skipped.returncode == 0, skipped.stderr
        assert "ARGS=" not in skipped.stdout
        assert "skipped" in skipped.stdout

    active = invoke({"LINGTU_PROFILE": "semantic"})
    assert active.returncode == 0, active.stderr
    lines = dict(line.split("=", 1) for line in active.stdout.splitlines() if "=" in line)
    assert lines["ARGS"] == "-m lingtu.real.host"
    assert lines["SIDECAR"] == "1"
    assert lines["HOST"] == "127.0.0.1"
    assert lines["PORT"] == "5051"
    assert lines["YUNZHUO"] == "0"
    assert lines["BLACKBOX"] == "0"
    assert lines["RECONCILER"] == "0"

    opt_in = invoke({"LINGTU_PROFILE": "semantic", "LINGTU_MODE_RECONCILER_ENABLED": "1"})
    assert opt_in.returncode == 0, opt_in.stderr
    opt_lines = dict(line.split("=", 1) for line in opt_in.stdout.splitlines() if "=" in line)
    assert opt_lines["RECONCILER"] == "1"

    bad_host = invoke({"LINGTU_PROFILE": "semantic", "LINGTU_AGENT_HOST": "0.0.0.0"})
    assert bad_host.returncode == 2
    assert "loopback" in bad_host.stderr
