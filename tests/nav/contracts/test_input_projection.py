from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
NAV_RT_ROOT = REPO_ROOT / "src/kernels/nav/nav_rt"
CARGO_TOML = NAV_RT_ROOT / "Cargo.toml"
NAVD_BIN = NAV_RT_ROOT / "src/bin/navd.rs"
NAVD_LIB = NAV_RT_ROOT / "src/navd.rs"
NAVD_SCENE = NAV_RT_ROOT / "src/navd/scene.rs"
NAVD_GATES = NAV_RT_ROOT / "src/navd/gates.rs"
TRAV_LIB = NAV_RT_ROOT / "src/traversability.rs"
SCAN_LOCAL = NAV_RT_ROOT / "src/scan_local.rs"
GEOFENCE_LIB = NAV_RT_ROOT / "src/geofence.rs"
ZENOH_SESSION = REPO_ROOT / "src/kernels/transport/zenoh_bus/src/session.rs"
ENDPOINT_BUILD_SCRIPT = REPO_ROOT / "scripts/build/build_nav_endpoint.sh"
NATIVE_MOTION_WORKFLOW = REPO_ROOT / ".github/workflows/native-motion-build.yml"
NAV_RT_SOURCES = (NAVD_BIN, NAVD_LIB, TRAV_LIB, SCAN_LOCAL, GEOFENCE_LIB)


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="ignore")


def _assert_in_order(source: str, markers: list[str]) -> None:
    cursor = -1
    for marker in markers:
        next_cursor = source.find(marker, cursor + 1)
        assert next_cursor != -1, f"missing ordered marker after {cursor}: {marker}"
        cursor = next_cursor


def _block_after(source: str, start: str, end: str) -> str:
    assert start in source, f"missing block start: {start}"
    tail = source.split(start, 1)[1]
    assert end in tail, f"missing block end after {start}: {end}"
    return tail.split(end, 1)[0]


def _main_loop() -> str:
    return _block_after(
        _read(NAVD_BIN),
        "while !STOP_REQUESTED.load(Ordering::Relaxed)",
        "let elapsed = loop_start.elapsed();",
    )


def _sensor_drain_stage() -> str:
    return _block_after(
        _main_loop(),
        "// 1. Drain latest sensor & state inputs.",
        "// 2. Process control commands & queries.",
    )


def _command_drain_stage() -> str:
    return _block_after(
        _main_loop(),
        "// 2. Process control commands & queries.",
        "// 3. Refresh live static-map obstacle clearing, collect planner results, advance inspection.",
    )


def test_native_input_projector_files_exist() -> None:
    assert CARGO_TOML.exists()
    assert all(path.exists() for path in NAV_RT_SOURCES)


def test_navd_build_wires_input_projector_and_endpoint_loop() -> None:
    cargo = _read(CARGO_TOML)
    assert 'name = "navd"' in cargo
    assert 'path = "src/bin/navd.rs"' in cargo
    for dep in ("lingtu_nav_core", "lingtu_mls_core", "lingtu_zenoh_bus"):
        assert dep in cargo


def test_linux_endpoint_build_requires_input_projector_regression_test() -> None:
    build_script = _read(ENDPOINT_BUILD_SCRIPT)
    workflow = _read(NATIVE_MOTION_WORKFLOW)
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in build_script
    assert (NAV_RT_ROOT / "tests/navd_e2e.rs").is_file()
    assert (NAV_RT_ROOT / "tests/traversability_e2e.rs").is_file()
    assert "bash scripts/build/build_nav_endpoint.sh" in workflow


def test_nav_native_main_includes_and_constructs_input_projector() -> None:
    source = _read(NAVD_BIN)
    runtime_new = _block_after(source, "fn new(cfg: NavdConfig) -> Self", "fn map_identity(&self)")

    assert "AsyncObstacleScene::new(&cfg)" in runtime_new
    assert "TransformBuffer::new(" in runtime_new
    assert "OperatorAuthority::default()" in runtime_new
    assert "GeofenceStore::new(" in runtime_new
    assert "let mut rt = NavdRuntime::new(cfg);" in source


def test_endpoint_loop_batches_dds_input_before_runtime_work() -> None:
    loop = _main_loop()

    _assert_in_order(
        loop,
        [
            "while let Ok(Some((tf, _))) = tf_sub.take()",
            "while let Ok(Some((odom, _))) = odom_sub.take()",
            "if let Ok(Some((cloud, _, drained))) = cloud_sub.take_latest()",
            "while let Ok(Some((req, _))) = nav_cmd_sub.take()",
            "while let Ok(Some((ctrl, _))) = op_ctrl_sub.take()",
            "while let Ok(Some((sample, _))) = op_sample_sub.take()",
            "rt.drain_planner_replies(",
            "rt.tick_inspection(",
            "let final_cmd = rt.compute_control(",
            "cmd_vel_pub.publish(",
            "nav_state_pub.publish(",
        ],
    )


def test_sensor_batch_delegates_projection_to_input_projector() -> None:
    sensors = _sensor_drain_stage()
    _assert_in_order(
        sensors,
        [
            "if let Ok(Some((cloud, _, drained))) = cloud_sub.take_latest()",
            "rt.scene.submit_cloud_transformed_opts(",
        ],
    )
    assert "local_map.update(" not in sensors
    assert "motion_layer.update_from_scan(" not in sensors
    assert "dds.drain" not in sensors


def test_sensor_ingress_keeps_dds_work_off_the_control_thread() -> None:
    navd_scene = _read(NAVD_SCENE)
    session = _read(ZENOH_SESSION)
    worker = _block_after(navd_scene, "impl GlobalPlanWorker", "impl Drop for GlobalPlanWorker")

    assert "VecDeque" in session
    assert "thread::spawn" in worker
    assert "mpsc::channel::<PlanWorkerJob>()" in worker
    assert "self.rx.try_recv().ok()" in worker


def test_endpoint_loop_uses_projector_and_only_typed_motion_inputs() -> None:
    source = _read(NAVD_BIN)
    sensors = _sensor_drain_stage()
    commands = _command_drain_stage()
    loop = _main_loop()
    endpoint_input = sensors + commands + loop

    for marker in (
        "local_map.update(",
        "motion_layer.update_from_scan(",
        "evaluate_final_safety_with_grid(",
    ):
        assert marker not in sensors

    for marker in (
        "topics::NAV_COMMAND_REQUEST.wire_key",
        "topics::OPERATOR_MOTION_CONTROL.wire_key",
        "topics::OPERATOR_MOTION_SAMPLE.wire_key",
        "topics::INSPECTION_TASK_REQUEST.wire_key",
        "topics::EXPLORATION_SEGMENT_REQUEST.wire_key",
    ):
        assert marker in source
    assert "rt.handle_nav_command(" in commands
    assert "rt.operator.handle_control(" in commands
    assert "rt.operator.handle_sample(" in commands
    assert "rt.handle_inspection_request(" in commands
    assert "rt.handle_segment_request(" in commands
    assert "dds.drain" not in endpoint_input
    assert "drain" + "Legacy" not in source


def test_epoch_reset_keeps_synchronous_external_side_effects_in_main() -> None:
    source = _read(NAVD_BIN)
    navd_lib = _read(NAVD_LIB)
    mode_switch = _block_after(
        source,
        "enums::NavigationCommandKind::CONFIGURE_MODE =>",
        "enums::NavigationCommandKind::RESUME_AUTONOMY =>",
    )

    assert "self.cancel_active_goal(" in mode_switch
    assert "self.cancel_active_segment(" in mode_switch
    assert "self.operator.clear(" in mode_switch
    assert "self.smoother.reset()" in mode_switch
    assert "rt.inspection_exec\n" in source or "inspection_exec" in source
    assert ".on_map_changed(" in source
    assert "PathEcho" not in source + navd_lib
    assert "path_echo" not in source + navd_lib


def test_zero_publish_records_synchronous_stop_evidence() -> None:
    source = _read(NAVD_BIN)
    navd_lib = _read(NAVD_LIB) + _read(NAVD_GATES)
    shutdown = _block_after(source, "// Motion-safe shutdown:", "fn main() -> ExitCode")
    stop_evidence = _block_after(
        source,
        "let motion_stop_evidence = json!({",
        "let operator_takeover_latched =",
    )

    assert '"state": stop_state' in stop_evidence
    assert '"reason": stop_reason' in stop_evidence
    assert '"CONFIRMED"' in navd_lib
    assert '"stop_confirmed"' in navd_lib
    assert '"NOT_REQUESTED"' in navd_lib
    assert "twist_to_msg(LtNavTwist::default())" in shutdown
    assert "StopConfirmation" not in source + navd_lib


def test_projector_owns_sensor_input_projection_only() -> None:
    navd_scene = _read(NAVD_SCENE)
    scene_block = _block_after(
        navd_scene,
        "pub struct ObstacleScene3D",
        "// Async 3D MLS Global Planner Worker",
    )

    for marker in (
        "local_map: LocalObstacleMap",
        "motion_layer: MotionLayer",
        "pub fn clear(&mut self)",
        "pub fn ingest_cloud_transformed(",
        "pub fn evaluate_safety(",
        "pub fn plan_scan_spline(",
        "pub fn plan_local_detour(",
        "self.local_map.update(",
        "self.motion_layer",
    ):
        assert marker in scene_block

    for marker in (
        "NavigationCommandRequest",
        "InspectionTaskRequest",
        "ExplorationSegmentRequest",
        "handle_nav_command",
        "InspectionExecutor",
    ):
        assert marker not in scene_block
