
import subprocess
from pathlib import Path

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
    assert 'name = "octoplanner3d_verify_path"' in mls_cargo
    assert "octoplanner3d_pcd_to_octomap" not in mls_cargo

    package = _read("scripts/deploy/package_native_release.sh")
    assert 'install_pure_rust_bin_list "${ROOT}/build/camera_dds" lingtu_camera_dds' in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/camera_video"' in package
    assert "lingtu_camera_webrtc lingtu_video_enc lingtu_whep" in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/slam_core" slamd slamctl' in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/map_optimization" lt_pgo lt_loop_verify' in package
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
