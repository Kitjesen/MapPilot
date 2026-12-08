from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _read_repo_file(path: str) -> str:
    return (REPO_ROOT / path).read_text(encoding="utf-8", errors="ignore")


def test_pure_rust_bbs3d_localizer_owns_global_relocalization():
    bbs = _read_repo_file("src/kernels/slam/lidar_frontend/src/bbs3d.rs")
    reloc = _read_repo_file("src/kernels/slam/slam_rt/src/native_relocalizer.rs")

    assert "pub struct Bbs3dLocalizer" in bbs
    assert "pub struct Bbs3dGlobalLocalizer" in reloc
    assert not (REPO_ROOT / "src/localization/relocalization").exists()


def test_retired_cpp_nav_maps_and_ffi_trees_are_absent():
    for retired in (
        "src/nav/cpp",
        "tests/nav/cpp",
        "src/maps/CMakeLists.txt",
        "src/maps/cpp",
        "src/maps/include",
        "src/kernels/nav/nav_core_ffi",
        "src/kernels/nav/nav_core/include",
        "src/kernels/nav/mls_core/src/ffi",
        "src/kernels/nav/mls_core/include",
        "src/kernels/maps/map_core/src/ffi",
        "src/kernels/maps/map_core/include",
        "src/localization/leg_odometry",
        "src/perception/inspection/native_bridge.cpp",
        "src/perception/inspection/native_bridge.h",
        "src/explore",
        "tests/explore",
        "scripts/build/build_explore_py.sh",
        "src/kernels/explore/explore_core/include",
        "src/drivers/real/motion",
        "tests/drivers/real/motion",
        "src/kernels/drivers/motion_core/src/ffi",
        "src/kernels/drivers/motion_core/include",
        "src/drivers/real/lidar/module.py",
        "src/drivers/real/lidar/sdk2_stream",
        "src/drivers/real/lidar/deps",
        "src/drivers/real/lidar/native/dds_module.cpp",
        "tests/drivers/cpp/lidar/sdk2_stream",
        "src/drivers/sim/lidar",
        "src/diagnostics/field/map_acceptance.py",
        "src/diagnostics/field/ble.py",
        "src/diagnostics/field/system_acceptance.py",
        "src/drivers/sim/mujoco/scene.py",
    ):
        assert not (REPO_ROOT / retired).exists(), retired


def test_pure_rust_nav_and_maps_crates_own_runtime_targets():
    nav_rt = _read_repo_file("src/kernels/nav/nav_rt/Cargo.toml")
    mls_core = _read_repo_file("src/kernels/nav/mls_core/Cargo.toml")
    nav_core = _read_repo_file("src/kernels/nav/nav_core/Cargo.toml")
    map_core = _read_repo_file("src/kernels/maps/map_core/Cargo.toml")
    explore_core = _read_repo_file("src/kernels/explore/explore_core/Cargo.toml")
    motion_core = _read_repo_file("src/kernels/drivers/motion_core/Cargo.toml")
    livox_lidar = _read_repo_file("src/kernels/drivers/livox_lidar/Cargo.toml")

    assert 'name = "navd"' in nav_rt
    assert 'name = "octoplanner3d_headless"' in mls_core
    assert 'name = "octoplanner3d_verify_path"' in mls_core
    assert 'name = "prune"' in map_core
    assert 'name = "lingtu_driver"' in motion_core
    assert 'name = "livox_sdk2_stream"' in livox_lidar
    assert 'crate-type = ["rlib"]' in nav_core
    assert 'crate-type = ["rlib"]' in mls_core
    assert 'crate-type = ["rlib"]' in map_core
    assert 'crate-type = ["rlib"]' in explore_core
    assert 'crate-type = ["rlib"]' in motion_core
    assert 'crate-type = ["rlib"]' in livox_lidar
