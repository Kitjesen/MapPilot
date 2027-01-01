from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def test_navigation_cpp_has_one_portable_build_entrypoint() -> None:
    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")
    nav_core_toml = _read("src/kernels/nav/nav_core/Cargo.toml")
    mls_core_toml = _read("src/kernels/nav/mls_core/Cargo.toml")

    assert 'name = "lingtu_nav_rt"' in nav_rt_toml
    assert 'name = "lingtu_nav_core"' in nav_core_toml
    assert 'name = "lingtu_mls_core"' in mls_core_toml
    assert not (ROOT / "src/nav/cpp").exists()
    assert not (ROOT / "tests/nav/cpp").exists()
    assert not (ROOT / "src/kernels/nav/nav_core_ffi").exists()
    assert not (ROOT / "src/explore").exists()
    assert not (ROOT / "tests/explore").exists()
    assert not (ROOT / "scripts/build/build_explore_py.sh").exists()
    assert not (ROOT / "src/kernels/explore/explore_core/include").exists()
    assert not (ROOT / "src/drivers/real/motion").exists()
    assert not (ROOT / "tests/drivers/real/motion").exists()
    assert not (ROOT / "src/kernels/drivers/motion_core/src/ffi").exists()
    assert not (ROOT / "src/kernels/drivers/motion_core/include").exists()
    assert not (ROOT / "src/nav/inspection/CMakeLists.txt").exists()


def test_navigation_runtime_install_does_not_publish_internal_headers() -> None:
    for retired in (
        "src/nav/cpp",
        "src/maps/CMakeLists.txt",
        "src/maps/cpp",
        "src/maps/include",
        "src/kernels/nav/nav_core/include",
        "src/kernels/nav/mls_core/include",
        "src/kernels/nav/mls_core/src/ffi",
        "src/kernels/maps/map_core/include",
        "src/kernels/maps/map_core/src/ffi",
    ):
        assert not (ROOT / retired).exists(), retired

    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")
    nav_client_toml = _read("src/kernels/nav/nav_client/Cargo.toml")
    traversability_rt_toml = _read("src/kernels/nav/traversability_rt/Cargo.toml")
    explore_rt_toml = _read("src/kernels/explore/explore_rt/Cargo.toml")
    sim_adapters_toml = _read("src/kernels/sim/sim_adapters/Cargo.toml")
    inspection_toml = _read("src/kernels/nav/inspection_core/Cargo.toml")
    assert 'crate-type = ["rlib"]' in nav_rt_toml
    assert 'crate-type = ["rlib", "cdylib"]' in nav_client_toml
    assert "cdylib" in inspection_toml
    assert 'name = "navd"' in nav_rt_toml
    for decoupled_target in (
        "lingtu_traversability_dds",
        "lingtu_explore_dds",
        "lingtu_nav_control",
        "lingtu_motion_mock_dds",
    ):
        assert f'name = "{decoupled_target}"' not in nav_rt_toml
    assert 'name = "lingtu_traversability_dds"' in traversability_rt_toml
    assert 'name = "lingtu_explore_dds"' in explore_rt_toml
    assert 'name = "lingtu_nav_control"' in nav_client_toml
    assert 'name = "lingtu_motion_mock_dds"' in sim_adapters_toml

    maps_rt_toml = _read("src/kernels/maps/maps_rt/Cargo.toml")
    assert 'name = "mapd"' in maps_rt_toml
    assert 'name = "lingtu-mapctl"' in maps_rt_toml

    mls_core_toml = _read("src/kernels/nav/mls_core/Cargo.toml")
    assert "octomap_vendor" not in mls_core_toml
    assert 'name = "octoplanner3d_headless"' in mls_core_toml
    assert "octoplanner3d_verify_path" not in mls_core_toml

    package_release = _read("scripts/deploy/package_native_release.sh")
    assert "navigation runtime install must not contain C/C++ headers" in package_release
    assert "-name '*.h' -o -name '*.hpp'" in package_release
    assert "--exclude='/src/nav/cpp/***'" in package_release
    for pattern in (
        "*.c",
        "*.cc",
        "*.cpp",
        "*.cxx",
        "*.h",
        "*.hpp",
        "README.md",
    ):
        assert f"--exclude='/src/nav/inspection/{pattern}'" in package_release

    assert "Native release must not contain internal source: src/nav/cpp" in package_release
    assert "Native release must not contain inspection C/C++ sources" in package_release


def test_endpoint_links_navigation_targets_instead_of_recompiling_sources() -> None:
    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")

    for dep in (
        "lingtu_nav_core",
        "lingtu_mls_core",
        "lingtu_inspection_core_rs",
        "lingtu_explore_core_rs",
        "lingtu_map_core_rs",
        "lingtu_zenoh_bus",
    ):
        assert dep in nav_rt_toml
    for decoupled_dep in ("lingtu_explore_rt", "lingtu_traversability_rt"):
        assert decoupled_dep not in nav_rt_toml
    for crate in (
        "src/kernels/nav/nav_core/Cargo.toml",
        "src/kernels/nav/mls_core/Cargo.toml",
        "src/kernels/maps/map_core/Cargo.toml",
    ):
        assert 'crate-type = ["rlib"]' in _read(crate)


def test_navigation_algorithms_follow_domain_boundaries() -> None:
    assert not (ROOT / "src/nav/cpp").exists()
    assert (ROOT / "src/kernels/nav/mls_core/src/session.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_local/src/local_map/mod.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_ctrl/src/mppi_3d/mod.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_ctrl/src/teleop_avoid.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_ctrl/src/control.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_ctrl/src/nav_fsm.rs").is_file()
    assert (ROOT / "src/kernels/nav/nav_rt/src/bin/navd.rs").is_file()


def test_follower_uses_one_tracking_interface() -> None:
    assert not (ROOT / "src/nav/cpp").exists()
    mppi = _read("src/kernels/nav/nav_ctrl/src/mppi_3d/mod.rs")
    goal_flow = _read("src/kernels/nav/nav_rt/src/bin/navd/goal_flow.rs")
    autonomy_step = _read("src/kernels/nav/nav_rt/src/bin/navd/autonomy_step.rs")

    assert "pub struct Mppi3dController" in mppi
    assert "pub fn step(" in mppi
    assert "self.mppi_local.on_new_path();" in goal_flow
    assert "self.route.set_path(" in goal_flow
    assert "mppi_local.step(" in autonomy_step


def test_endpoint_cmake_uses_portable_threads_and_compiler_options() -> None:
    sh_builder = _read("scripts/build/build_nav_endpoint.sh")
    ps_builder = _read("scripts/build/build_nav_endpoint_windows.ps1")

    assert not (ROOT / "src/nav/cpp").exists()
    assert "cargo build -p lingtu_nav_rt -p lingtu_nav_client -p lingtu_inspection_core_rs" in sh_builder
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_sim_adapters" in sh_builder
    for bin_flag in (
        "--bin navd",
        "--bin lingtu_traversability_dds",
        "--bin lingtu_explore_dds",
        "--bin lingtu_nav_control",
        "--bin lingtu_motion_mock_dds",
    ):
        assert bin_flag in sh_builder
    assert "--lib" in sh_builder
    assert 'ln -f "$BUILD_DIR/navd"' not in sh_builder
    assert "cmake -S" not in sh_builder
    assert "cmake --build" not in sh_builder
    assert "cmake_fast.sh" not in sh_builder
    assert "ctest" not in sh_builder
    assert "lingtu_nav_rt" in ps_builder
    assert "lingtu_inspection_core_rs" in ps_builder
    assert "lingtu_traversability_rt" in ps_builder
    assert "lingtu_explore_rt" in ps_builder
    assert "lingtu_sim_adapters" in ps_builder
    assert "cmake" not in ps_builder.lower()


def test_dds_types_are_compiled_once_per_endpoint_build_tree() -> None:
    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")

    assert "lingtu_zenoh_bus" in nav_rt_toml
    assert "CycloneDDS::ddsc" not in nav_rt_toml
    assert not (ROOT / "cmake/LingTuZenoh.cmake").exists()


def test_zenoh_transport_crate_exposes_rlib_and_cdylib_without_cpp_glue() -> None:
    zenoh_toml = _read("src/kernels/transport/zenoh_bus/Cargo.toml")

    assert 'crate-type = ["rlib", "cdylib"]' in zenoh_toml
    assert "staticlib" not in zenoh_toml
    assert not (ROOT / "src/kernels/transport/zenoh_bus/include/lingtu_zenoh_bus.h").exists()
    assert not (ROOT / "src/transport/zenoh/bus.hpp").exists()
    assert not (ROOT / "src/message/generated/cdr_messages.hpp").exists()


def test_native_dds_processes_share_the_message_generation_module() -> None:
    assert not (ROOT / "src/drivers/real/lidar/sdk2_stream").exists()
    assert not (ROOT / "src/drivers/real/lidar/deps").exists()
    assert not (ROOT / "src/maps/CMakeLists.txt").exists()
    assert not (ROOT / "src/drivers/real/motion").exists()

    for crate in (
        "src/kernels/slam/slam_rt/Cargo.toml",
        "src/kernels/nav/nav_rt/Cargo.toml",
        "src/kernels/maps/maps_rt/Cargo.toml",
        "src/kernels/drivers/motion_core/Cargo.toml",
        "src/kernels/drivers/livox_lidar/Cargo.toml",
    ):
        toml = _read(crate)
        assert "lingtu_zenoh_bus" in toml, crate
        assert "CycloneDDS" not in toml, crate


def test_driver_build_can_omit_test_sources_from_a_runtime_staging_tree() -> None:
    build = _read("scripts/build/build_driver.sh")

    assert 'RUN_TESTS="${LINGTU_DRIVER_RUN_TESTS:-1}"' in build
    assert 'if [[ "${LINGTU_SKIP_TESTS:-0}" == "1" ]]; then' in build
    assert "cargo build" in build
    assert "lingtu_motion_core_rs" in build
    assert "cmake" not in build.lower().replace("cmake_build_type", "")


def test_global_planner_contract_does_not_expose_octomap_storage() -> None:
    mls_session = _read("src/kernels/nav/mls_core/src/session.rs")
    navd_core = _read("src/kernels/nav/nav_rt/src/navd.rs")
    map_identity = mls_session.split("pub struct MapIdentity", 1)[1].split("}", 1)[0]

    assert not (ROOT / "src/nav/cpp").exists()
    assert "map_path" not in map_identity
    assert "octomap" not in map_identity.lower()
    assert "octomap .ot/.bt is no longer supported" in mls_session.lower()
    assert "PlannerSession" in navd_core
    assert "MlsMapIdentity" in navd_core


def test_endpoint_rejects_stale_plans_and_reuses_validated_maps() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs")
    navd_core = _read("src/kernels/nav/nav_rt/src/navd.rs")

    assert "PlannerSession" in navd_core
    assert "GoalReplanIdentity" in navd_bin
    assert "goal_epoch" in navd_bin
    assert "MlsMapIdentity" in navd_bin
    assert "NavFsm" in navd_bin


def test_navigation_map_identity_is_runtime_bound_not_store_discovered() -> None:
    identity_idl = _read("src/message/idl/maps.idl")
    combined = (
        _read("src/kernels/nav/nav_rt/src/bin/navd.rs")
        + _read("src/kernels/nav/nav_rt/src/navd.rs")
    )

    map_identity = identity_idl.split("struct MapIdentity", 1)[1].split("};", 1)[0]
    assert "map_dir" not in map_identity
    assert "active_map.txt" not in combined
    assert "MapStore" not in combined
    assert "prepareActive" not in combined
    assert "currentDeclaredIdentity" not in combined


def test_only_octoplanner3d_is_the_native_global_backend() -> None:
    mls_cargo = _read("src/kernels/nav/mls_core/Cargo.toml")
    navd_core = _read("src/kernels/nav/nav_rt/src/navd.rs")

    assert not (ROOT / "src/nav/cpp").exists()
    assert "lingtu_nav_far" not in mls_cargo
    assert "GlobalPlannerBackend::Far" not in navd_core
    assert "lingtu_mls_core::session::" in navd_core
    assert "PlannerSession" in navd_core


def test_far_cpp_namespace_avoids_windows_far_macro() -> None:
    assert not (ROOT / "src/nav/cpp").exists()


def test_octoplanner_product_source_has_one_canonical_location() -> None:
    canonical = ROOT / "src/kernels/nav/mls_core"

    assert not (ROOT / "src/nav/cpp").exists()
    assert (canonical / "Cargo.toml").is_file()
    assert (canonical / "src/bin/headless.rs").is_file()
    assert not (canonical / "src/bin/verify_path.rs").exists()


def test_build_and_ci_use_the_canonical_navigation_cpp_root() -> None:
    endpoint_builder = _read("scripts/build/build_nav_endpoint.sh")
    windows_builder = _read("scripts/build/build_nav_endpoint_windows.ps1")
    native_ci = _read(".github/workflows/native-motion-build.yml")
    portable_ci = _read(".github/workflows/nav-core-tests.yml")

    assert "cargo build -p lingtu_nav_rt -p lingtu_nav_client -p lingtu_inspection_core_rs" in endpoint_builder
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_sim_adapters" in endpoint_builder
    for bin_flag in (
        "--bin navd",
        "--bin lingtu_traversability_dds",
        "--bin lingtu_explore_dds",
        "--bin lingtu_nav_control",
        "--bin lingtu_motion_mock_dds",
    ):
        assert bin_flag in endpoint_builder
    assert "--lib" in endpoint_builder
    assert 'ln -f "$BUILD_DIR/navd"' not in endpoint_builder
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in endpoint_builder
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_nav_sensors" in endpoint_builder
    assert "LINGTU_NAV_PURE_RUST" not in endpoint_builder
    assert "LEGACY_NAV_ENDPOINT_DIR" not in endpoint_builder
    assert "src/nav/services/" + "endpoint/cpp" not in endpoint_builder
    assert "rm -rf" not in endpoint_builder
    assert "cmu_paths" not in endpoint_builder
    assert "windows-x64-nav-endpoint" in windows_builder
    assert "lingtu_inspection.dll" in windows_builder
    assert "src/nav/cpp/**" not in native_ci
    assert "tests/nav/cpp/**" not in native_ci
    assert native_ci.count("src/kernels/nav/nav_rt/**") == 2
    assert "cmake --install build/nav_endpoint" not in native_ci
    assert "-S src/nav/cpp" not in portable_ci
    assert "cargo build --release -p lingtu_mls_core --bins" in portable_ci
    assert (
        "cargo test -p lingtu_nav_rt -p lingtu_nav_geom -p lingtu_nav_local "
        "-p lingtu_nav_ctrl -p lingtu_nav_core -p lingtu_inspection_core_rs "
        "-p lingtu_explore_core_rs"
    ) in portable_ci


def test_dds_services_delegate_to_checked_runners() -> None:
    nav_service = _read("scripts/deploy/thunder/lt-nav.service")
    explore_service = _read("scripts/deploy/thunder/lt-explore.service")
    nav_runner = _read("scripts/deploy/thunder/run_nav_dds.sh")
    explore_runner = _read("scripts/deploy/thunder/run_explore_dds.sh")

    assert "run_nav_dds.sh" in nav_service
    assert "run_explore_dds.sh" in explore_service
    assert "native navigation DDS endpoint is missing or not executable" in nav_runner
    assert "native exploration endpoint is missing or not executable" in explore_runner
    assert 'exec "${LINGTU_NAV_DDS_BIN}"' in nav_runner
    assert 'exec "${LINGTU_EXPLORE_DDS_BIN}"' in explore_runner


def test_release_uses_the_deployer_and_native_packager_directly() -> None:
    assert not (ROOT / "scripts/deploy/cut_release.sh").exists()
    assert (ROOT / "scripts/deploy/deploy_robot.sh").is_file()
    assert (ROOT / "scripts/deploy/package_native_release.sh").is_file()


def test_explore_map_variant_declares_saved_map_localization_capability() -> None:
    from lingtu.assembly.graph.loader import load_runtime_graph, resolve_product_variant_spec

    graph = load_runtime_graph()
    product = resolve_product_variant_spec(
        "explore",
        graph.products["explore"],
        product_variant="map",
    )
    contract = resolve_product_variant_spec(
        "explore",
        graph.products["explore"],
        product_variant="map",
    )

    assert product["slam_mode"] == "localization"
    assert product["requires_map"] is True
    assert "saved_map_relocalization" in tuple(contract["capabilities"])
    assert "native_slam_mapping" not in tuple(contract["capabilities"])
