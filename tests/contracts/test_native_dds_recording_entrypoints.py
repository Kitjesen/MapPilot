"""Contracts for the native Zenoh recording product entrypoints."""


from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LEGACY_RECORDING = ROOT / "src" / "native" / "recording"
RECORDING = ROOT / "src" / "kernels" / "recording"
RECORDING_CLI_RS = RECORDING / "recording_cli"
RECORDING_CORE_RS = RECORDING / "recording_core" / "src"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def test_native_recording_build_entrypoint_is_ros_free() -> None:
    text = _read(ROOT / "scripts" / "build" / "build_native_recording.sh").lower()
    for forbidden in ("source /opt/ros", "ros2 ", "ament", "colcon", "rclcpp"):
        assert forbidden not in text
    assert "cargo" in text
    assert "idlc" not in text


def test_dds_recorder_is_pure_rust_with_dedicated_writer_thread() -> None:
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")

    assert 'name = "lingtu_dds_recorder"' in cargo
    assert "let writer_handle = thread::spawn(" in cli_lib
    assert "BoundedMessageQueue::new(" in cli_lib
    assert not (LEGACY_RECORDING / "CMakeLists.txt").exists()
    assert not (LEGACY_RECORDING / "src").exists()


def test_player_defaults_to_an_isolated_domain_and_requires_live_opt_in() -> None:
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")
    player = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_dds_player.rs")
    assert "domain_id: 84," in cli_lib
    assert '"--allow-live-domain"' in player
    assert "validate_replay_domain" in cli_lib
    replay_examples = [
        line for line in _read(RECORDING / "README.md").replace("\\\n", " ").splitlines()
        if "lingtu_dds_player" in line
    ]
    assert replay_examples
    assert all("--domain 0" not in command or "--allow-live-domain" in command for command in replay_examples)


def test_replay_allowlist_excludes_motion_and_control_topics() -> None:
    text = _read(RECORDING_CORE_RS / "recording_core.rs")
    allowed_block = text.split("ALLOWED_SENSOR_REPLAY_TOPICS", 1)[1].split("];", 1)[0]
    assert '"/imu/raw"' in allowed_block
    assert '"/slam/registered_cloud"' in allowed_block
    for forbidden in (
        "/nav/cmd_vel",
        "/nav/command/request",
        "/nav/operator_motion/control",
    ):
        assert forbidden not in allowed_block


def test_inspection_timeline_is_recordable_but_never_sensor_replayable() -> None:
    core = _read(RECORDING_CORE_RS / "recording_core.rs")
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")
    recorder = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_dds_recorder.rs")
    supervisor = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")

    for topic in (
        '"/driver/control_state"',
        '"/nav/goal/status"',
        '"/nav/state"',
        '"/nav/operator_motion/status"',
        '"/nav/global_path"',
        '"/nav/local_path"',
        '"/nav/cmd_vel"',
        '"/nav/inspection/task/event"',
        '"/nav/inspection/evidence/result"',
    ):
        assert topic in core
    assert "find_topic_contract" in cli_lib
    assert "is_sensor_replay_topic" in cli_lib
    assert "skipped_record_only" in cli_lib
    assert '"--require-topic"' in recorder
    assert "required recording topic captured no samples" in cli_lib
    assert '"--inspection-task-id"' in recorder
    assert '"--inspection-task-id"' in supervisor
    assert "w.commit()" in cli_lib


def test_record_only_envelopes_are_checked_offline_and_terminal_is_evidence_gated() -> None:
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")
    verifier = _read(RECORDING_CORE_RS / "inspection_timeline.rs")

    assert "MCAP CDR payload is truncated" in cli_lib
    assert "publish_bytes_with_timestamp(&msg.data, msg.publish_time)" in cli_lib
    assert "dds_stream_countops" not in cli_lib
    assert "dds_stream_read_sample" not in cli_lib
    assert "last final cmd_vel before terminal is not zero" in verifier
    assert "driver zero-output state was not observed before terminal" in verifier
    assert "confirmation.map(|c| c.zero_output).unwrap_or(false)" in verifier
    assert "state.observed_time_ns <= zero_started_ns" in verifier
    assert "state.observed_time_ns > term.observed_time_ns" in verifier


def test_native_format_is_raw_cdr_with_embedded_omg_idl() -> None:
    text = _read(RECORDING_CORE_RS / "mcap_session.rs")
    mcap = _read(RECORDING_CORE_RS / "mcap.rs")
    assert "McapWriterOptions::new(" in text
    assert "MCAP_PROFILE" in text
    assert 'self.out.write_str("")?' in mcap
    assert '"omgidl"' in text
    assert '"cdr"' in text
    assert '"lingtu.idl_type"' in text
    assert 'temp_os.push(".tmp")' in text
    assert "replace_file_durable(&self.temporary_path, &self.final_path)" in text


def test_pure_rust_mcap_core_has_no_vendor_cpp_or_compression_deps() -> None:
    core_cargo = _read(RECORDING_CORE_RS.parent / "Cargo.toml").lower()
    mcap = _read(RECORDING_CORE_RS / "mcap.rs")
    assert not (LEGACY_RECORDING / "vendor" / "mcap").exists()
    assert "lz4" not in core_cargo
    assert "zstd" not in core_cargo
    assert 'self.out.write_str("")?' in mcap


def test_player_introspection_modes_are_offline_and_do_not_require_a_file_for_listing() -> None:
    player = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_dds_player.rs")
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")
    run_cli = player.split("pub fn run_player_cli", 1)[1]
    info = cli_lib.split("pub fn inspect_mcap", 1)[1].split("pub fn format_mcap_info_json", 1)[0]

    assert "lingtu_dds_player --list-topics" in player
    assert "lingtu_dds_player --info FILE" in player
    assert run_cli.index("if list_topics {") < run_cli.index("if opts.input.as_os_str().is_empty()")
    assert run_cli.index("if info_mode {") < run_cli.index("replay_session(&opts)")
    assert "BusSession" not in info


def test_replay_writer_disables_lifespan_for_historical_source_timestamps() -> None:
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")

    assert "BusPublisher" in cli_lib
    assert "publish_bytes_with_timestamp(&msg.data, msg.publish_time)" in cli_lib
    assert "dds_qset_lifespan" not in cli_lib


def test_recording_idl_resolution_is_relocatable_and_used_by_all_dds_entrypoints() -> None:
    core = _read(RECORDING_CORE_RS / "recording_core.rs")
    cli_lib = _read(RECORDING_CLI_RS / "src" / "lib.rs")
    supervisor = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_recorder.rs")

    environment_idl = core.index('std::env::var("LINGTU_RECORDING_IDL")')
    repository_root = core.index('std::env::var("LINGTU_REPO")')
    executable_relative = core.index('executable_path.parent()')
    compile_fallback = core.index("candidates.push(compile_time_fallback.to_path_buf())")
    assert environment_idl < repository_root < executable_relative < compile_fallback

    assert "resolve_recording_idl" in cli_lib
    assert "default_idl_path" in cli_lib
    assert "resolve_recording_idl" in supervisor
    assert "resolve_default_idl" in supervisor
