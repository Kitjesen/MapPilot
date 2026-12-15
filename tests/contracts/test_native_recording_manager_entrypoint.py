"""Contracts for the product-facing native recording supervisor."""


from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RECORDING = ROOT / "src" / "native" / "recording"
RECORDING_CLI_RS = ROOT / "src" / "kernels" / "recording" / "recording_cli"
RECORDING_CORE_RS = ROOT / "src" / "kernels" / "recording" / "recording_core" / "src"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def test_unified_recorder_is_a_ros_free_argv_supervisor() -> None:
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")
    camera_linux = _read(RECORDING_CLI_RS / "src" / "camera_linux.rs")

    assert 'name = "lingtu_recorder"' in cargo
    assert not (RECORDING / "src").exists()
    assert "RecordingManager" in source
    assert "Command::new(" in source
    assert "Command::new(" in camera_linux
    for forbidden in (
        "rclcpp",
        "rosbag",
        "ros2 ",
        "ament",
        "system(",
        "popen(",
        "bash -c",
    ):
        assert forbidden not in (source + camera_linux).lower()


def test_unified_recorder_owns_one_session_not_the_product() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")
    manager = _read(RECORDING_CORE_RS / "recording_manager.rs")

    for expected in (
        '"start" =>',
        '"record" =>',
        '"status" =>',
        '"stop" =>',
        '"--root"',
        '"--prefix"',
        '"--output-dir"',
        '"--product-session-id"',
        '"--robot-id"',
        '"--dds"',
        '"--camera"',
    ):
        assert expected in source
    assert "ProductControl" not in source + manager
    assert "manager_pid" in manager
    assert '"session.json.tmp"' in manager
    assert "pub struct RecordingContext" in manager
    assert 'env_or("LINGTU_PRODUCT", "manual")' in source
    assert "LINGTU_PRODUCT_" + "PROFILE" not in source
    assert "product_session_id" in manager


def test_root_control_and_catalog_are_native_owned() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")
    catalog = _read(RECORDING_CORE_RS / "recording_catalog.rs")
    gateway = _read(ROOT / "src" / "gateway" / "services" / "recording.py")

    for expected in (
        "RootControlLock",
        "cmd_start",
        "print_catalog_status",
        '"list" =>',
        '"manifest" =>',
        '"remove" =>',
        "inspect_recording_catalog",
        '\\"control_version\\":1',
    ):
        assert expected in source
    assert "multiple_recordings_active" in catalog
    assert "fn directory_size(" in catalog
    assert "maximum_files" in catalog
    for forbidden in ("os.scandir", "os.walk", "session.json", "subprocess.Popen"):
        assert forbidden not in gateway


def test_recording_file_management_is_native_catalog_bound_and_path_scoped() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")
    catalog = _read(RECORDING_CORE_RS / "recording_catalog.rs")
    router = _read(ROOT / "src" / "kernels" / "gateway" / "gateway_rt" / "src" / "routes" / "mod.rs")
    handlers = _read(ROOT / "src" / "kernels" / "gateway" / "gateway_rt" / "src" / "routes" / "recordings.rs")

    for command in ('"list" =>', '"manifest" =>', '"remove" =>'):
        assert command in source
    assert "validated_session_path" in source
    assert "pub sessions: Vec<RecordingManifestSnapshot>" in catalog
    assert '"/api/v1/recordings"' in router
    assert '"/api/v1/recordings/{id}/files/{*artifact_path}"' in router
    assert '"/api/v1/recordings/{id}"' in router
    assert "resolve_declared_session_file" in handlers
    assert "is_symlink()" in handlers
    assert "fs::canonicalize(" in handlers


def test_sdk_domain_uses_canonical_recording_api() -> None:
    source = _read(ROOT / "src/lingtu/sdk/observations.py")
    for endpoint in (
        "/api/v1/recordings/start",
        "/api/v1/recordings/status",
        "/api/v1/recordings/stop",
    ):
        assert endpoint in source
    assert "/api/v1/bag/" not in source

    async_source = _read(ROOT / "src/lingtu/sdk/async_domains.py")
    for method in ("start_recording", "recording_status", "stop_recording"):
        assert f"self._client.observations.{method}" in async_source

    assert not (ROOT / "web" / "src" / "components" / "BagRecorder.tsx").exists()
    assert not (ROOT / "web" / "src" / "components" / "BagRecorder.module.css").exists()


def test_status_and_stop_verify_the_live_manager_identity() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")

    for expected in (
        "cmd_stop_session",
        "read_recording_manifest",
        "MANAGER_STOP_SENTINEL",
        "sel.manager_process_id != child_pid",
        "libc::kill(snap.manager_process_id as libc::pid_t, libc::SIGTERM)",
    ):
        assert expected in source
    assert "kill(-" not in source


def test_build_is_pure_cargo_for_supervisor_and_camera_helpers() -> None:
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")
    build_script = _read(ROOT / "scripts" / "build" / "build_native_recording.sh")
    assert "cargo build" in build_script
    assert "-p lingtu_recording_cli" in build_script
    assert "cargo test" in build_script
    assert "cmake -S" not in build_script
    assert "ctest" not in build_script
    for binary in ("lingtu_recorder", "lingtu_camera_recorder", "lingtu_camera_player"):
        assert f'name = "{binary}"' in cargo
        assert binary in build_script
    assert not (RECORDING / "CMakeLists.txt").exists()


def test_product_context_does_not_compile_a_second_recording_policy() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")

    assert '"--dds-preset"' in source
    assert "dds_recording_plan(&opts.dds_preset, &opts.dds_topics)" in source
    assert "dds_recording_plan(&opts.product" not in source
    assert "selected_topics" in source
    assert '"--inspection-task-id"' in source
    assert "requires --product inspection" in source
    assert "requires --product-session-id" in source
    assert "task-bound inspection recording requires selected topic" in source
    assert "required_topics.push(t.to_owned())" in source


def test_manager_manifest_is_atomic_and_fails_closed_on_artifacts() -> None:
    manager = _read(RECORDING_CORE_RS / "recording_manager.rs")

    assert '"session.json.tmp"' in manager
    assert "sync_data()" in manager
    assert "durable_sync_directory" in manager
    assert "replace_file_durable" in manager
    assert "is_regular_file" in manager
    assert "meta.len() == 0" in manager
    assert "required recording artifact is empty" in manager


def test_native_recorder_storage_admission_is_visible_and_fail_fast() -> None:
    source = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")
    manager = _read(RECORDING_CORE_RS / "recording_manager.rs")
    manager = manager.replace("\\\"", '"')

    for expected in (
        '"--min-free-gib"',
        "DEFAULT_MIN_FREE_BYTES",
        "parse_gib",
        "minimum_free_bytes: opts.min_free_bytes",
        'println!("minimum_free_bytes={}"',
    ):
        assert expected in source

    assert "pub minimum_free_bytes: u64" in manager
    assert "pub available_bytes_at_start: u64" in manager
    assert "disk_space(" in manager
    assert "insufficient recording storage: required=" in manager
    assert '\"storage\":{\"minimum_free_bytes\":' in manager
    assert manager.index("self.storage_probe.available_bytes") < manager.index(
        "fs::create_dir(&spec.session_directory)"
    )
