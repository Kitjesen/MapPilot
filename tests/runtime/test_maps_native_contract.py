"""Static boundaries for the native maps migration."""

from __future__ import annotations

from pathlib import Path

REPO = Path(__file__).resolve().parents[2]


def test_retired_python_live_map_layers_are_absent() -> None:
    retired = (
        REPO / "src" / "maps" / "modules" / "occupancy.py",
        REPO / "src" / "maps" / "modules" / "voxel_grid.py",
        REPO / "src" / "maps" / "modules" / "elevation.py",
        REPO / "src" / "maps" / "modules" / "esdf.py",
        REPO / "src" / "maps" / "modules" / "traversability.py",
        REPO / "src" / "maps" / "adapters" / "python" / "kernels.py",
        REPO / "src" / "maps" / "adapters" / "python" / "voxel.py",
    )
    for path in retired:
        assert not path.exists(), path


def test_mapd_status_uses_product_session_identity() -> None:
    assert not (REPO / "src" / "maps" / "cpp" / "mapd" / "main.cpp").exists()
    source = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "bin" / "mapd.rs").read_text(
        encoding="utf-8"
    )

    assert source.count("product_session_id") >= 4
    assert 'product: env_or("LINGTU_PRODUCT", "persistent")' in source
    assert 'product_session_id: env_or("LINGTU_PRODUCT_SESSION_ID", "persistent")' in source
    assert '"product_session_id": product_session_id' in source


def test_runtime_maps_stack_does_not_expose_python_map_management() -> None:
    assert not (REPO / "src" / "lingtu" / "assembly" / "host" / "stacks" / "maps.py").exists()


def test_legacy_nav_map_service_entry_is_removed() -> None:
    assert not (REPO / "src" / "nav" / "services" / "maps.py").exists()
    assert not (REPO / "src" / "nav" / "services" / "map").exists()
    old_service = "nav.services" + ".maps"
    files = (REPO / "src" / "lingtu" / "assembly" / "host" / "plugin_catalog.py",)
    for path in files:
        assert old_service not in path.read_text(encoding="utf-8")


def test_live_maps_modules_do_not_depend_on_scipy_fallbacks() -> None:
    module_dir = REPO / "src" / "maps" / "modules"
    for path in module_dir.glob("*.py"):
        text = path.read_text(encoding="utf-8").lower()
        assert "scipy" not in text
        assert "_scipy_available" not in text


def test_save_source_postprocess_uses_native_commit_contract() -> None:
    assert not (REPO / "src" / "maps" / "cpp" / "save.cpp").exists()
    assert not (REPO / "src" / "maps" / "cpp" / "build" / "pipeline.cpp").exists()
    save_coord = (
        REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "save_coord.rs"
    ).read_text(encoding="utf-8")
    assert "pub fn commit_captured_map(" in save_coord
    assert "validate_pcd_file(src_pcd)" in save_coord
    assert "write_map_pcd_with_preview(&staging_dir, &pts)" in save_coord
    assert "build_2d_artifacts(&staging_dir, &pts)" in save_coord
    assert "store.allocate_content_epoch()" in save_coord
    assert "current_version.txt" not in save_coord
    assert ".versions" not in save_coord


def test_save_map_commits_one_locked_checked_canonical_directory() -> None:
    assert not (REPO / "src" / "maps" / "cpp" / "storage" / "store.cpp").exists()
    save_coord = (
        REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "save_coord.rs"
    ).read_text(encoding="utf-8")
    store = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "store.rs").read_text(
        encoding="utf-8"
    )
    assert "MapLock::try_acquire" in save_coord
    assert "validate_pcd_file" in save_coord
    assert "write_text_atomic" in save_coord
    assert "MapLock::try_acquire" in store
    assert 'filename: "map.pcd"' in store
    assert 'filename: "octomap.ot"' in store
    assert '"metadata.json"' in store
    assert '".content_epoch"' in store
    assert not (REPO / "src" / "maps" / "cpp" / "version.cpp").exists()
    assert not (REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "version.hpp").exists()
    for retired in (
        "current_version.txt",
        ".versions",
        "save_manifest.json",
        "source_sha256",
        "artifact_checksums.sha256",
        "save_manifest.sha256",
        "command_sha256",
    ):
        assert retired not in save_coord.lower()


def test_python_map_sources_do_not_live_in_cmake_build_directory() -> None:
    build_dir = REPO / "src" / "maps" / "build"
    assert not (build_dir / "artifacts.py").exists()
    assert not (build_dir / "__init__.py").exists()
    assert not (REPO / "src" / "maps" / "artifact_builder.py").exists()


def test_retired_python_map_builders_and_prune_runtime_are_removed() -> None:
    assert not (REPO / "src" / "maps" / "artifact_builder.py").exists()
    assert not (REPO / "src" / "maps" / "services" / "voxel_edit.py").exists()
    assert not (REPO / "src" / "maps" / "prune" / "runtime.py").exists()
    assert not (REPO / "src" / "maps" / "services" / "records.py").exists()


def test_python_map_management_layers_are_absent() -> None:
    python_sources = tuple((REPO / "src" / "maps").rglob("*.py"))
    assert python_sources == ()


def test_retired_python_artifact_validator_is_absent() -> None:
    retired_files = (
        REPO / "src" / "gateway" / "routes" / "diagnostics.py",
        REPO / "src" / "diagnostics" / "field" / "map_artifacts.py",
        REPO / "src" / "diagnostics" / "field" / "map_acceptance.py",
    )
    for path in retired_files:
        assert not path.exists(), path
    active_files = (
        REPO / "src" / "diagnostics" / "field" / "gates.py",
        REPO / "src" / "gateway" / "maps" / "routes.py",
    )
    for path in active_files:
        assert "validate_saved_map_artifact_dir" not in path.read_text(encoding="utf-8")


def test_retired_map_c_apis_are_absent() -> None:
    retired = (
        REPO / "src" / "maps" / "cpp" / "store_c_api.cpp",
        REPO / "src" / "maps" / "cpp" / "pcd_c_api.cpp",
        REPO / "src" / "maps" / "cpp" / "rolling_occupancy_c_api.cpp",
        REPO / "src" / "maps" / "cpp" / "grid_layers_c_api.cpp",
        REPO / "src" / "maps" / "cpp" / "service_c_api.cpp",
        REPO / "src" / "maps" / "cpp" / "voxel_c_api.cpp",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "store.h",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "pcd.h",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "rolling_occupancy.h",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "grid_layers.h",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "service.h",
        REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "c_api" / "voxel_layer.h",
        REPO / "src" / "maps" / "adapters" / "python" / "store.py",
        REPO / "src" / "maps" / "adapters" / "python" / "pcd.py",
    )
    for path in retired:
        assert not path.exists(), path

    assert not (REPO / "src" / "maps" / "CMakeLists.txt").exists()
    assert not (REPO / "src" / "maps" / "cpp").exists()
    assert not (REPO / "src" / "maps" / "include").exists()
    assert not (REPO / "src" / "kernels" / "maps" / "map_core" / "src" / "ffi").exists()
    assert not (REPO / "src" / "kernels" / "maps" / "map_core" / "include").exists()


def test_gateway_uses_public_maps_contract() -> None:
    assert not (REPO / "src" / "gateway" / "routes" / "session.py").exists()
    assert not (REPO / "src" / "gateway" / "routes" / "diagnostics.py").exists()
    files = (
        REPO / "src" / "gateway" / "maps" / "transport.py",
        REPO / "src" / "gateway" / "maps" / "routes.py",
        *sorted((REPO / "src" / "gateway" / "routes").glob("*.py")),
    )
    forbidden = (
        "_map_list",
        "_get_active_map",
        "_get_map_bundle",
        "_get_map_points",
        "_validate_map_artifacts",
        "_map_set_active",
    )
    for path in files:
        text = path.read_text(encoding="utf-8")
        for name in forbidden:
            assert name not in text, f"{path}: private maps API {name}"


def test_gateway_does_not_construct_maps_service() -> None:
    text = (REPO / "src" / "gateway" / "maps" / "transport.py").read_text(encoding="utf-8")
    assert "MapsModule(" not in text
    assert "manager.setup()" not in text


def test_maps_service_does_not_expose_a_second_activation_owner() -> None:
    assert not (REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "service.hpp").exists()
    assert not (REPO / "src" / "maps" / "cpp" / "service_lifecycle.cpp").exists()
    service = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "service.rs").read_text(
        encoding="utf-8"
    )
    assert '"set_active_map"' not in service
    assert '"clear_active_map"' not in service


def test_retired_abstract_map_api_is_absent() -> None:
    assert not (REPO / "src" / "maps" / "include" / "lingtu" / "maps" / "api.hpp").exists()


def test_gateway_map_routes_use_typed_maps_boundary() -> None:
    route = (REPO / "src" / "gateway" / "maps" / "routes.py").read_text(encoding="utf-8")
    rust_routes = (
        REPO / "src" / "kernels" / "gateway" / "gateway_rt" / "src" / "routes" / "maps.rs"
    ).read_text(encoding="utf-8")
    assert "mapd_request(" in route
    assert "MapControlRequest" not in route
    assert 'pathlib.Path(str(resp.get("map_dir")' not in route
    # Persistent map PCD serving and rename routes now live in pure-Rust gateway_rt.
    assert "mapd_rpc(" in rust_routes
    assert "map_dir_existing(" in rust_routes
    assert "post_rename_map" in rust_routes
    assert "pub async fn get_map_pcd(" in rust_routes
    assert "open_stream_file_response(" in rust_routes
    assert "fn resolve_import_source_path(" in rust_routes
    assert '"path_forbidden"' in rust_routes


def test_map_package_exchange_paths_are_confined() -> None:
    assert not (REPO / "src" / "maps" / "cpp" / "service_jobs.cpp").exists()
    paths = (REPO / "src" / "runtime" / "endpoints" / "map_paths.py").read_text(encoding="utf-8")
    rust_routes = (
        REPO / "src" / "kernels" / "gateway" / "gateway_rt" / "src" / "routes" / "maps.rs"
    ).read_text(encoding="utf-8")
    store = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "store.rs").read_text(
        encoding="utf-8"
    )
    assert "LINGTU_MAP_IMPORT_DIR" in paths
    assert "resolve_exchange_path" in paths
    assert "map_dir_checked(" in rust_routes
    assert "resolve_import_source_path(" in rust_routes
    assert '"path_forbidden"' in rust_routes
    assert "normalize_map_id" in store


def test_maps_core_declares_optional_native_octomap_builder() -> None:
    assert not (REPO / "src" / "maps" / "CMakeLists.txt").exists()
    cargo = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "Cargo.toml").read_text(
        encoding="utf-8"
    )
    service = (REPO / "src" / "kernels" / "maps" / "maps_rt" / "src" / "service.rs").read_text(
        encoding="utf-8"
    )
    assert "octomap" not in cargo.lower()
    assert "build_octomap_artifact_json" in service
    assert '"build_mode": "pcd_native"' in service


def test_gateway_map_routes_delegate_remaining_persistent_mutations() -> None:
    route = (REPO / "src" / "gateway" / "maps" / "routes.py").read_text(encoding="utf-8")
    rust_routes = (
        REPO / "src" / "kernels" / "gateway" / "gateway_rt" / "src" / "routes" / "maps.rs"
    ).read_text(encoding="utf-8")
    assert '"action": "restore_source"' not in route
    assert '"action": "restore_source"' not in rust_routes
    assert '"action": "rename_map"' in rust_routes
    assert "shutil.copy" not in route
    assert "os.rename" not in route
    assert not (REPO / "src" / "gateway" / "routes" / "session.py").exists()


def test_runtime_uses_maps_service_alias() -> None:
    production_roots = (
        REPO / "src" / "runtime",
        REPO / "src" / "gateway",
        REPO / "src" / "lingtu",
        REPO / "cli",
    )
    stale_alias = "nav" + ".maps"
    for root in production_roots:
        for path in root.rglob("*.py"):
            if "tests" in path.parts:
                continue
            assert stale_alias not in path.read_text(encoding="utf-8"), path
