"""Release packaging contracts for the ROS-free native recording tools."""

# ruff: noqa: I001 - pytest contracts use assertions by design.

from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
RECORDING_EXECUTABLES = (
    "lingtu_recorder",
    "lingtu_dds_recorder",
    "lingtu_dds_player",
    "lingtu_camera_recorder",
    "lingtu_camera_player",
)


RUST_RECORDING_EXECUTABLES = (
    "lingtu_recorder",
    "lingtu_dds_recorder",
    "lingtu_dds_player",
    "ltplay",
    "lingtu_dds_observer",
    "lingtu_camera_recorder",
    "lingtu_camera_player",
)


def _read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8")


def test_native_recording_build_stages_pure_rust_recording_tools_as_siblings() -> None:
    cargo = _read("src/kernels/recording/recording_cli/Cargo.toml")
    build = _read("scripts/build/build_native_recording.sh")

    for executable in RUST_RECORDING_EXECUTABLES:
        assert f'name = "{executable}"' in cargo
        assert executable in build

    assert not (ROOT / "src" / "native" / "recording" / "CMakeLists.txt").exists()
    assert not (ROOT / "src" / "native" / "recording" / "src").exists()
    assert not (ROOT / "src" / "native" / "recording" / "vendor").exists()
    assert "cmake -S" not in build
    assert "ctest" not in build


def test_native_release_packager_installs_and_verifies_recording_tools() -> None:
    package = _read("scripts/deploy/package_native_release.sh")

    assert "LINGTU_NATIVE_RELEASE_INSTALL_SOURCE" in package
    assert "native-recording" in package
    assert 'install_pure_rust_bin_list "${ROOT}/build/driver" lingtu_driver' in package
    assert (
        'install_pure_rust_bin_list "${ROOT}/build/native-recording" '
        '"${RECORDING_EXECUTABLES[@]}"'
    ) in package
    assert "build/native-recording/cmake_install.cmake" not in package
    for executable in RECORDING_EXECUTABLES:
        assert executable in package
    assert 'require_install_executable "${relative}"' in package
    assert "Standard install prefix is missing executable" in package
    assert '"${INSTALL_PREFIX}/bin/${name}"' in package
    assert "build/native-recording/${relative}" in package


def test_root_release_build_builds_native_recording() -> None:
    makefile = _read("Makefile")

    assert (
        'LINGTU_RECORDING_BUILD_DDS=ON '
        "bash scripts/build/build_native_recording.sh"
    ) in makefile
