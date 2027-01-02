"""Contracts for the native camera recorder/player boundary."""



from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
LEGACY_RECORDING = ROOT / "src" / "native" / "recording"
RECORDING = ROOT / "src" / "kernels" / "recording"
RECORDING_CLI_RS = RECORDING / "recording_cli"
RECORDING_CORE_RS = RECORDING / "recording_core" / "src"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def test_camera_tools_are_separate_ros_free_native_entrypoints() -> None:
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")
    assert 'name = "lingtu_camera_recorder"' in cargo
    assert 'name = "lingtu_camera_player"' in cargo
    assert not (LEGACY_RECORDING / "CMakeLists.txt").exists()
    assert not (LEGACY_RECORDING / "src").exists()

    camera_sources = "\n".join(
        _read(path).lower()
        for path in (
            RECORDING_CLI_RS / "src" / "camera_linux.rs",
            RECORDING_CLI_RS / "src" / "bin" / "lingtu_camera_recorder.rs",
            RECORDING_CLI_RS / "src" / "bin" / "lingtu_camera_player.rs",
        )
    )
    for forbidden in ("rclcpp", "rosbag", "sensor_msgs", "ros2 ", "ament"):
        assert forbidden not in camera_sources


def test_recording_build_requires_no_cyclonedds_or_idlc() -> None:
    script = _read(ROOT / "scripts" / "build" / "build_native_recording.sh")
    assert "cargo build" in script
    assert "-p lingtu_recording_cli" in script
    assert "lingtu_camera_recorder" in script
    assert "lingtu_camera_player" in script
    assert "cmake -S" not in script
    assert "LINGTU_RECORDING_BUILD_DDS" not in script
    assert "LINGTU_RECORDING_PURE_RUST" not in script
    assert "cyclonedds" not in script.lower()
    assert "idlc" not in script.lower()


def test_linux_camera_shm_uses_unix_libc_posix_shm_primitives() -> None:
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")
    camera_linux = _read(RECORDING_CLI_RS / "src" / "camera_linux.rs")

    assert "[target.'cfg(unix)'.dependencies]" in cargo
    assert 'libc = "' in cargo or "libc.workspace = true" in cargo
    assert "libc::shm_open" in camera_linux
    assert "libc::mmap" in camera_linux
    assert "libc::munmap" in camera_linux


def test_camera_recorder_taps_shm_and_keeps_media_encoder_optional() -> None:
    recorder = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_camera_recorder.rs")
    assert "/lingtu_camera_color" in recorder
    assert "ffmpeg" in recorder.lower()
    assert ".tmp" in _read(RECORDING_CORE_RS / "camera_recording.rs")

    cargo = _read(RECORDING_CLI_RS / "Cargo.toml").lower()
    assert "ffmpeg" not in cargo
    assert "gstreamer" not in cargo


def test_field_camera_shm_ring_absorbs_segment_rotation_backlog() -> None:
    runner = _read(ROOT / "scripts" / "deploy" / "thunder" / "run_camera_dds.sh")
    service = _read(ROOT / "scripts" / "deploy" / "thunder" / "lt-camera.service")

    settings = yaml.safe_load(_read(ROOT / "config/system/settings/camera.yaml"))["camera"]
    assert settings["shm"]["slots"] == 16
    assert '--shm-slot-count "${LINGTU_CAMERA_SHM_SLOT_COUNT}"' in runner
    assert '--shm-slot-capacity-bytes "${LINGTU_CAMERA_SHM_SLOT_CAPACITY_BYTES}"' in runner
    assert "EnvironmentFile=-/run/lingtu/session.env" in service


def test_camera_image_shm_inherits_the_latest_camera_info_calibration() -> None:
    producer = _read(ROOT / "src" / "kernels" / "media" / "camera_rt" / "src" / "camera_dds.rs")
    runner = _read(ROOT / "src" / "kernels" / "media" / "camera_rt" / "src" / "bin" / "lingtu_camera_dds.rs")

    assert "pub fn attach_calibration(" in producer
    assert "with_calibration_from(" in producer
    assert runner.count("attach_calibration(&out_header, last_info_header.as_ref(), cfg.rotate_deg)") == 2


def test_default_camera_encoder_is_generic_software_not_a_platform_sdk() -> None:
    camera_linux = _read(RECORDING_CLI_RS / "src" / "camera_linux.rs")
    camera_core = _read(RECORDING_CORE_RS / "camera_recording.rs")
    recorder = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_camera_recorder.rs")
    tests = _read(RECORDING_CLI_RS / "tests" / "integration" / "camera_recording_e2e.rs")
    cargo = _read(RECORDING_CLI_RS / "Cargo.toml")

    assert 'DEFAULT_COLOR_CODEC: &str = "libx264"' in camera_core
    assert "DEFAULT_CODEC: &str = DEFAULT_COLOR_CODEC" in camera_linux
    assert "generic software" in recorder.lower()
    assert "encoder.verify()" in recorder
    assert recorder.index("encoder.verify()") < recorder.index("PosixShmCameraFrameSource::open")
    assert "dropped source frame(s); refusing a clean session result" in recorder
    assert "software_ffmpeg_writes_a_decodable_mkv_if_available" in tests
    for platform_encoder in ("HB_VENC", "SP_ENCODER", "RDK X5"):
        assert platform_encoder not in cargo
        assert platform_encoder not in camera_linux


def test_camera_player_is_offline_only_and_has_no_live_publish_escape_hatch() -> None:
    player = _read(RECORDING_CLI_RS / "src" / "bin" / "lingtu_camera_player.rs").lower()
    for expected in ("--list", "--verify", "--extract-window"):
        assert expected in player
    for forbidden in (
        "dds_write",
        "shm_open",
        "--allow-live",
        "/lingtu_camera_color",
        "bussession",
    ):
        assert forbidden not in player


def test_camera_index_is_lightweight_json_in_mcap_not_raw_image_payloads() -> None:
    implementation = _read(RECORDING_CORE_RS / "camera_recording.rs")
    assert "lingtu.camera.v1" in implementation
    assert '"jsonschema"' in implementation
    assert '"json"' in implementation
    schema = implementation.split('CAMERA_SCHEMA: &str = r#"', 1)[1].split('"#;', 1)[0]
    assert '"payload"' not in schema
    assert '"lingtu.payload_location"' in implementation
    assert '"external-segment"' in implementation


def test_camera_depth_is_not_misrepresented_as_lossy_video() -> None:
    readme = _read(RECORDING / "README.md").lower()
    assert "depth" in readme
    assert "lossless" in readme
    assert "not part of the default product" in readme


def test_native_release_carries_the_camera_runtime_used_by_systemd() -> None:
    package = _read(ROOT / "scripts" / "deploy" / "package_native_release.sh")
    runner = _read(ROOT / "scripts" / "deploy" / "thunder" / "run_camera_dds.sh")

    assert "${LINGTU_REPO}/bin/lingtu_camera_dds" in runner
    assert "${LINGTU_REPO}/bin/orbbec_capture" in runner
    assert "${LINGTU_REPO}/bin/realsense_capture" in runner
    assert "orbbec_native) CAMERA_CAPTURE=build/orbbec_native/orbbec_capture" in package
    assert "realsense_native) CAMERA_CAPTURE=build/realsense_native/realsense_capture" in package
    assert '"${ROOT}/${CAMERA_CAPTURE}"' in package
    assert '"${INSTALL_PREFIX}/bin/$(basename "${CAMERA_CAPTURE}")"' in package
    assert "libOrbbecSDK.so" in package
    assert "extensions/depthengine" in package
    assert '"${ROOT}/build/orbbec_native/lib/"' in package
    assert '"${INSTALL_PREFIX}/lib/"' in package


# Python launch config, run_camera_dds.sh, and lingtu_camera_dds agree on output_format values.
def test_camera_output_format_aligns() -> None:
    from lingtu.assembly.config.camera import camera_environment
    from runtime.config import CameraConfig

    runner = _read(ROOT / "scripts" / "deploy" / "thunder" / "run_camera_dds.sh")
    producer = _read(ROOT / "src" / "kernels" / "media" / "camera_rt" / "src" / "camera_dds.rs")
    camera_linux = _read(RECORDING_CLI_RS / "src" / "camera_linux.rs")
    base = yaml.safe_load(_read(ROOT / "config/system/settings/camera.yaml"))["camera"]

    # Omitting output_format defaults to native across Python config and shell launcher.
    omitted = {k: dict(v) for k, v in base.items()}
    omitted["shm"].pop("output_format", None)
    assert camera_environment(omitted, CameraConfig(), include_video=False)["LINGTU_CAMERA_OUTPUT_FORMAT"] == "native"
    assert ': "${LINGTU_CAMERA_OUTPUT_FORMAT:=native}"' in runner

    for fmt in ("native", "nv12", "rgb8", "bgr8"):
        cfg = {k: dict(v) for k, v in base.items()}
        cfg["shm"]["output_format"] = fmt
        assert camera_environment(cfg, CameraConfig(), include_video=False)["LINGTU_CAMERA_OUTPUT_FORMAT"] == fmt
        assert f'"{fmt}"' in producer

    # Linux SHM camera recorder accepts nv12 frames alongside rgb8/bgr8 via camera_recording.rs.
    camera_core = _read(RECORDING_CORE_RS / "camera_recording.rs")
    assert '"nv12"' in camera_core
    assert "is_color_encoding" in camera_linux
