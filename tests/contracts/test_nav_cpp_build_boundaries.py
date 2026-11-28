from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def test_navigation_cpp_has_one_portable_build_entrypoint() -> None:
    root_cmake = _read("src/nav/cpp/CMakeLists.txt")
    targets = _read("src/nav/cpp/cmake/NavCoreTargets.cmake")

    assert "lingtu_nav_local_planner" in targets
    assert "lingtu_nav_follower" in targets
    assert "lingtu_nav_navigation" in targets
    assert "LINGTU_NAV_CPP_BUILD_ENDPOINT" not in root_cmake
    assert "add_subdirectory(endpoint)" not in root_cmake
    assert "services/endpoint/cpp" not in root_cmake
    assert not (ROOT / "src/nav/cpp/endpoint").exists()
    assert not (ROOT / "src/nav/cpp/client").exists()
    assert not (ROOT / "tests/nav/cpp/test_client.cpp").exists()
    assert not (ROOT / "src/explore/cpp/endpoint").exists()
    assert not (ROOT / "src/nav/inspection/CMakeLists.txt").exists()


def test_navigation_runtime_install_does_not_publish_internal_headers() -> None:
    root_cmake = _read("src/nav/cpp/CMakeLists.txt")
    targets = _read("src/nav/cpp/cmake/NavCoreTargets.cmake")
    for source in (root_cmake, targets):
        assert "INSTALL_INTERFACE:" not in source
        assert "DESTINATION include" not in source
        assert "ARCHIVE DESTINATION" not in source
        assert "lingtu_nav_far" not in source

    assert "install(" not in root_cmake
    assert "install(" not in targets

    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")
    inspection_toml = _read("src/kernels/nav/inspection_core/Cargo.toml")
    assert 'crate-type = ["rlib", "cdylib"]' in nav_rt_toml
    assert "cdylib" in inspection_toml
    for runtime_target in (
        "navd",
        "lingtu_traversability_dds",
        "lingtu_explore_dds",
        "lingtu_nav_control",
        "lingtu_motion_mock_dds",
    ):
        assert f'name = "{runtime_target}"' in nav_rt_toml

    maps_rt_toml = _read("src/kernels/maps/maps_rt/Cargo.toml")
    assert 'name = "mapd"' in maps_rt_toml
    assert 'name = "lingtu-mapctl"' in maps_rt_toml

    maps = _read("src/maps/CMakeLists.txt")
    assert "lingtu_maps_artifacts" in maps
    assert "install(" not in maps
    assert "add_executable(mapd" not in maps
    assert not (ROOT / "src/maps/cpp/mapd").exists()

    octoplanner_cmake = _read(
        "src/nav/cpp/planning/global/octoplanner/CMakeLists.txt"
    )
    assert "octomap_vendor" not in octoplanner_cmake
    assert "install(TARGETS octoplanner3d_route_viz" not in octoplanner_cmake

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
    targets = _read("src/nav/cpp/cmake/NavCoreTargets.cmake")

    for dep in (
        "lingtu_nav_core",
        "lingtu_mls_core",
        "lingtu_inspection_core_rs",
        "lingtu_explore_core_rs",
        "lingtu_map_core_rs",
        "lingtu_zenoh_bus",
    ):
        assert dep in nav_rt_toml
    assert "lingtu_nav_follower" in targets
    assert "lingtu_nav_core" in targets


def test_navigation_algorithms_follow_domain_boundaries() -> None:
    cpp = ROOT / "src/nav/cpp"

    assert (cpp / "planning/global/contract.hpp").is_file()
    assert (cpp / "planning/local/planner.hpp").is_file()
    assert (cpp / "trajectory/spline.hpp").is_file()
    assert (cpp / "tracking/follower.hpp").is_file()
    assert (cpp / "navigation/executor.hpp").is_file()


def test_follower_uses_one_tracking_interface() -> None:
    header = _read("src/nav/cpp/tracking/follower.hpp")
    implementation = _read("src/nav/cpp/tracking/follower.cpp")
    executor = _read("src/nav/cpp/navigation/executor.cpp")

    assert "FollowerOutput follow(const LocalPlan &plan, const FollowerState &state)" in header
    assert "FollowerAlgorithm::Spline" in implementation
    assert "follower_.follow(plan, follower_state)" in executor
    for retired in ("computeControl", "trackTrajectory", "compute_control"):
        assert retired not in header
        assert retired not in implementation
        assert retired not in executor


def test_endpoint_cmake_uses_portable_threads_and_compiler_options() -> None:
    root_cmake = _read("src/nav/cpp/CMakeLists.txt")
    sh_builder = _read("scripts/build/build_nav_endpoint.sh")
    ps_builder = _read("scripts/build/build_nav_endpoint_windows.ps1")

    assert "if(NOT UNIX)" not in root_cmake
    assert "/W4" in root_cmake
    assert "-Wall -Wextra -Wpedantic" in root_cmake
    assert "cargo build -p lingtu_nav_rt -p lingtu_inspection_core_rs" in sh_builder
    assert "cmake -S" not in sh_builder
    assert "cmake --build" not in sh_builder
    assert "cmake_fast.sh" not in sh_builder
    assert "ctest" not in sh_builder
    assert "lingtu_nav_rt" in ps_builder
    assert "lingtu_inspection_core_rs" in ps_builder
    assert "cmake" not in ps_builder.lower()


def test_dds_types_are_compiled_once_per_endpoint_build_tree() -> None:
    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")
    zenoh_cmake = _read("cmake/LingTuZenoh.cmake")

    assert "lingtu_zenoh_bus" in nav_rt_toml
    assert "CycloneDDS::ddsc" not in nav_rt_toml
    assert "add_library(lingtu_zenoh_contracts INTERFACE)" in zenoh_cmake


def test_zenoh_transport_module_builds_rust_staticlib_without_idlc() -> None:
    zenoh_cmake = _read("cmake/LingTuZenoh.cmake")

    assert "lingtu_zenoh_bus" in zenoh_cmake
    assert "lingtu_zenoh_contracts" in zenoh_cmake
    assert "find_package(CycloneDDS" not in zenoh_cmake
    assert "CycloneDDS::ddsc" not in zenoh_cmake
    assert "find_program(_LINGTU_IDLC" not in zenoh_cmake


def test_native_dds_processes_share_the_message_generation_module() -> None:
    consumers = (
        "src/drivers/real/lidar/sdk2_stream/CMakeLists.txt",
        "src/drivers/real/motion/CMakeLists.txt",
    )

    for path in consumers:
        cmake = _read(path)
        assert "LingTuZenoh.cmake" in cmake
        assert "lingtu_zenoh_contracts" in cmake
        assert "CycloneDDS::ddsc" not in cmake
        assert "CYCLONEDDS_IDLC_EXECUTABLE" not in cmake

    slam_rt_toml = _read("src/kernels/slam/slam_rt/Cargo.toml")
    nav_rt_toml = _read("src/kernels/nav/nav_rt/Cargo.toml")
    maps_rt_toml = _read("src/kernels/maps/maps_rt/Cargo.toml")
    maps_cmake = _read("src/maps/CMakeLists.txt")
    assert "lingtu_zenoh_bus" in slam_rt_toml
    assert "lingtu_zenoh_bus" in nav_rt_toml
    assert "lingtu_zenoh_bus" in maps_rt_toml
    assert "LingTuZenoh.cmake" not in maps_cmake
    assert "CycloneDDS::ddsc" not in maps_cmake


def test_driver_build_can_omit_test_sources_from_a_runtime_staging_tree() -> None:
    build = _read("scripts/build/build_driver.sh")

    assert 'BUILD_TESTS="${LINGTU_DRIVER_BUILD_TESTS:-ON}"' in build
    assert '-DBUILD_TESTING="${BUILD_TESTS}"' in build


def test_global_planner_contract_does_not_expose_octomap_storage() -> None:
    contract = _read("src/nav/cpp/planning/global/contract.hpp")
    navd_core = _read("src/kernels/nav/nav_rt/src/navd.rs")

    assert "map_path" not in contract
    assert "octomap" not in contract.lower()
    assert "pcd" not in contract.lower()
    assert "MapIdentity" in contract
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
    root_cmake = _read("src/nav/cpp/CMakeLists.txt")
    targets = _read("src/nav/cpp/cmake/NavCoreTargets.cmake")
    navd_core = _read("src/kernels/nav/nav_rt/src/navd.rs")

    assert "include(cmake/NavCoreTargets.cmake)" in root_cmake
    assert "lingtu_nav_far" not in targets
    assert "GlobalPlannerBackend::Far" not in navd_core
    assert "lingtu_mls_core::session::" in navd_core
    assert "PlannerSession" in navd_core


def test_far_cpp_namespace_avoids_windows_far_macro() -> None:
    suffixes = {".cpp", ".h", ".hpp"}
    forbidden_substrings = (
        "lingtu::nav::plan::far::",
        "plan::far::",
        "#undef far",
        '#pragma push_macro("far")',
        '#pragma pop_macro("far")',
    )
    violations: list[str] = []
    for path in (ROOT / "src/nav/cpp").rglob("*"):
        if path.suffix.lower() not in suffixes:
            continue
        relative = path.relative_to(ROOT).as_posix()
        text = path.read_text(encoding="utf-8", errors="ignore")
        for needle in forbidden_substrings:
            if needle in text:
                violations.append(f"{relative}: {needle}")
        if re.search(r"namespace\s+lingtu::nav::plan::far\s*\{", text):
            violations.append(f"{relative}: namespace lingtu::nav::plan::far")
        if re.search(r"namespace\s+.*::far\s*\{", text):
            violations.append(f"{relative}: namespace ending in ::far")
    assert not violations, "\n".join(violations)


def test_octoplanner_product_source_has_one_canonical_location() -> None:
    canonical = ROOT / "src/nav/cpp/planning/global/octoplanner"

    assert (canonical / "CMakeLists.txt").is_file()
    assert (canonical / "octoplanner3d_core.cpp").is_file()


def test_build_and_ci_use_the_canonical_navigation_cpp_root() -> None:
    endpoint_builder = _read("scripts/build/build_nav_endpoint.sh")
    windows_builder = _read("scripts/build/build_nav_endpoint_windows.ps1")
    native_ci = _read(".github/workflows/native-motion-build.yml")
    portable_ci = _read(".github/workflows/nav-core-tests.yml")

    assert "cargo build -p lingtu_nav_rt -p lingtu_inspection_core_rs" in endpoint_builder
    assert "cargo test -p lingtu_nav_rt -p lingtu_inspection_core_rs" in endpoint_builder
    assert "LINGTU_NAV_PURE_RUST" not in endpoint_builder
    assert "LEGACY_NAV_ENDPOINT_DIR" not in endpoint_builder
    assert "src/nav/services/" + "endpoint/cpp" not in endpoint_builder
    assert "rm -rf" not in endpoint_builder
    assert "cmu_paths" not in endpoint_builder
    assert "windows-x64-nav-endpoint" in windows_builder
    assert "lingtu_inspection.dll" in windows_builder
    assert native_ci.count("src/nav/cpp/**") == 2
    assert native_ci.count("src/kernels/nav/nav_rt/**") == 2
    assert "cmake --install build/nav_endpoint" not in native_ci
    assert "-S src/nav/cpp" in portable_ci
    assert (
        "cargo test -p lingtu_nav_rt -p lingtu_nav_core "
        "-p lingtu_inspection_core_rs -p lingtu_explore_core_rs"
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
