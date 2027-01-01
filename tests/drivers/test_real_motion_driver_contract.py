from __future__ import annotations

from pathlib import Path

import yaml

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.assembly.host.stacks.calibration_check import run_calibration_check
from runtime.config import load_config

ROOT = Path(__file__).resolve().parents[2]
MOTION_CORE = ROOT / "src" / "kernels" / "drivers" / "motion_core"


def _read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8-sig")


def test_real_robot_config_selects_go2_by_network_interface() -> None:
    config = load_config(str(ROOT / "config" / "robots" / "unitree" / "go2" / "robot.yaml"))

    assert config.driver.backend == "go2"
    assert config.driver.network_interface
    assert config.driver.network_address == "192.168.123.18/24"
    assert config.driver.probe_ip == "192.168.123.161"
    assert config.driver.target == ""


def test_go2_sensor_products_accept_verified_slam_mount() -> None:
    config = load_config(str(ROOT / "config" / "robots" / "unitree" / "go2" / "robot.yaml"))

    report = run_calibration_check(config=config, require_slam=True)

    assert report.errors == []
    assert any("Camera calibration is marked verified" in info for info in report.info)


def test_real_run_plan_owns_driver_backend_configuration() -> None:
    plan = compile_run_plan("teleop", "real", robot="unitree/go2")

    assert plan.env == "real"
    assert plan.native_process_environment["LINGTU_DRIVER_BACKEND"] == "go2"
    assert plan.native_process_environment["LINGTU_DRIVER_NETWORK_INTERFACE"]
    assert plan.native_process_environment["LINGTU_DRIVER_NETWORK_ADDRESS"] == "192.168.123.18/24"
    assert plan.native_process_environment["LINGTU_DRIVER_PROBE_IP"] == "192.168.123.161"
    assert plan.native_process_environment["LINGTU_DDS_NETWORK_INTERFACE"] == "eth0"
    assert (
        "<NetworkInterfaceAddress>eth0</NetworkInterfaceAddress>"
        in plan.native_process_environment["CYCLONEDDS_URI"]
    )

    driver = next(process for process in plan.processes if process.name == "driver")
    assert driver.target == "lt-driver.service"
    assert driver.lifecycle == "mode"


def test_generic_deployment_entrypoints_are_target_parameterized() -> None:
    deploy = _read("scripts/deploy/deploy_robot.sh")
    sync = _read("scripts/deploy/sync_robot.ps1")

    assert "LINGTU_DRIVER_BACKEND" in deploy
    assert 'scripts/lingtu" --robot "${ROBOT}" --env real up --profile "${profile}"' in deploy
    assert 'scripts/lingtu" mode "${target_mode}"' in deploy
    assert "--env real switch" not in deploy
    assert 'if [ -z "${PRODUCT}" ]; then' in deploy
    assert "specify the Product as the first argument" in deploy
    assert deploy.index('if [ -z "${PRODUCT}" ]; then') < deploy.index('PYTHON_BIN="')
    assert "all_native_build_scripts" not in deploy
    assert "LINGTU_DEPLOY_PLAN_ONLY" in deploy
    assert "LINGTU_TARGET_HOST" in sync
    assert "LINGTU_TARGET_USER" in sync
    assert "192.168.123.18" not in deploy + sync
    assert "sunrise" not in (deploy + sync).lower()
    assert not (ROOT / "scripts" / "deploy" / "sync_sunrise.ps1").exists()


def test_unified_rust_driver_has_one_body_trait_and_two_backends() -> None:
    body = _read("src/kernels/drivers/motion_core/src/runtime/body.rs")
    common = _read("src/kernels/drivers/motion_core/src/common.rs")
    doso = _read("src/kernels/drivers/motion_core/src/runtime/doso.rs")
    go2 = _read("src/kernels/drivers/motion_core/src/runtime/go2.rs")
    go2_bridge = _read("src/kernels/drivers/motion_core/cpp/go2_bridge.cpp")
    build_rs = _read("src/kernels/drivers/motion_core/build.rs")
    cargo = _read("src/kernels/drivers/motion_core/Cargo.toml")
    bin_rs = _read("src/kernels/drivers/motion_core/src/bin/lingtu_driver.rs")

    assert "pub trait Body" in body
    assert "fn move_vel(&mut self, vel: Velocity) -> BodyResult;" in body
    assert "fn stop(&mut self) -> BodyResult;" in body
    assert "fn act(&mut self, action: BodyAction) -> BodyResult;" in body
    assert "fn capabilities(&self) -> Capabilities;" in body
    assert "pub fn confirms_stop(&self) -> bool" in common
    assert "fn diagnostics(&self) -> AdapterDiagnostics;" in body
    assert "pub struct DosoBody" in doso
    assert "pub struct Go2Body" in go2
    assert '"doso" =>' in bin_rs
    assert '"go2" =>' in bin_rs
    assert "ChannelFactory::Instance()->Init" in go2_bridge
    assert "SportClient" in go2_bridge
    assert "StopMove()" in go2_bridge
    assert "Move(vx, vy, wz)" in go2_bridge
    assert "StandUp()" in go2_bridge
    assert "Sit()" in go2_bridge
    assert "RecoveryStand()" in go2_bridge
    assert "Damp()" in go2_bridge
    assert "vel.vx_mps *" not in go2
    ready_fn = go2[go2.index("fn ready_mode(") : go2.index("fn mode_name(")]
    assert "matches!(mode, 0..=3)" in ready_fn
    assert "mode == 8" not in ready_fn
    assert "stand_up()" in doso
    assert "sit_down()" in doso
    assert "control_lease: true" in doso
    assert "CARGO_FEATURE_GO2" in build_rs
    assert "unitree_sdk2" in build_rs
    assert 'crate-type = ["rlib"]' in cargo
    assert 'name = "lingtu_driver"' in cargo
    assert "go2 = []" in cargo


def test_driver_common_velocity_is_physical_and_never_normalized() -> None:
    common = _read("src/kernels/drivers/motion_core/src/common.rs")
    core = _read("src/kernels/drivers/motion_core/src/core.rs")
    body = _read("src/kernels/drivers/motion_core/src/runtime/body.rs")

    assert "pub struct Velocity" in common
    assert "pub vx_mps: f64" in common
    assert "pub vy_mps: f64" in common
    assert "pub yaw_rps: f64" in common
    assert "fn move_vel(&mut self, vel: Velocity) -> BodyResult;" in body
    assert "value / maximum" not in core
    assert "normalize(" not in core


def test_send_failure_stops_output_without_resetting_adapter() -> None:
    runner = _read("src/kernels/drivers/motion_core/src/runtime/runner.rs")
    go2 = _read("src/kernels/drivers/motion_core/src/runtime/go2.rs")
    bus = _read("src/kernels/drivers/motion_core/src/runtime/bus.rs")
    stop_output = runner[runner.index("fn stop_output") : runner.index("fn send(")]
    go2_stop = go2[go2.index("fn stop(&mut self)") : go2.index("fn act(&mut self")]

    assert "body.move_vel(Velocity::default())" in stop_output
    assert "stop_and_release" not in stop_output
    assert "self.core.reset()" not in stop_output
    assert "publish_control_state(bus)" in stop_output
    assert "NAV_COMMAND_REQUEST" not in runner + bus
    assert "self.transport.stop_move()" in go2_stop
    assert '"stop_confirmed"' in go2_stop
    assert "stop_confirmed: stopped" in go2_stop
    assert 'control.reason = "released"' not in runner


def test_driver_public_state_is_vendor_neutral() -> None:
    common = _read("src/kernels/drivers/motion_core/src/common.rs")
    status = _read("src/kernels/drivers/motion_core/src/status.rs")
    bus = _read("src/kernels/drivers/motion_core/src/runtime/bus.rs")

    control = common[common.index("pub struct ControlState") : common.index("pub struct BodyResult")]
    assert "grpc" not in control
    assert "sdk2" not in control
    assert 'owner: "none".to_string()' in control
    assert '\\"adapter\\"' in status
    assert '\\"last_velocity\\"' in status
    assert '\\"last_walk\\"' not in status
    assert '\\"brainstem\\"' not in status
    assert "owner: state.owner.clone()" in bus


def test_legacy_cpp_motion_driver_and_ffi_are_retired() -> None:
    assert not (ROOT / "src" / "drivers" / "real" / "motion").exists()
    assert not (ROOT / "tests" / "drivers" / "real" / "motion").exists()
    assert not (MOTION_CORE / "src" / "ffi").exists()
    assert not (MOTION_CORE / "include").exists()
    proto_root = MOTION_CORE / "proto" / "brainstem_api" / "brainstem_api"
    for name in ("cms.proto", "common.proto", "external.proto", "recovery.proto"):
        assert (proto_root / name).is_file()
    legacy = ROOT / "src" / "drivers" / "real" / "thunder" / "native"
    assert not any(path.is_file() for path in legacy.rglob("*"))


def test_driver_service_consumes_the_product_session_without_user_identity() -> None:
    unit = _read("scripts/deploy/thunder/lt-driver.service")
    runner = _read("scripts/deploy/thunder/run_driver.sh")

    assert "Description=LingTu native field driver" in unit
    assert "EnvironmentFile=-/run/lingtu/session.env" in unit
    assert "require_product_session.sh" not in unit
    assert "brainstem.env" not in unit
    assert "User=lingtu" in unit
    assert "Group=lingtu" in unit
    assert "LINGTU_DRIVER_BACKEND" in runner
    assert "LINGTU_DRIVER_NETWORK_INTERFACE" in runner
    assert "LINGTU_DRIVER_NETWORK_ADDRESS" in runner
    assert "LINGTU_DRIVER_PROBE_IP" not in runner
    assert "ldd" in runner
    assert "sunrise" not in (unit + runner).lower()


def test_driver_readiness_contract_is_backend_neutral() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs") + "\n" + _read(
        "src/kernels/nav/nav_rt/src/bin/navd/loop_run.rs"
    )
    navd_lib = _read("src/kernels/nav/nav_rt/src/navd.rs")
    switch = _read("src/lingtu/real/switch.py")

    assert "topics::DRIVER_CONTROL_STATE.wire_key" in navd_bin
    assert 'owner == "grpc"' not in navd_bin + navd_lib
    assert "lingtu-driver@sunrise" not in navd_bin + navd_lib
    assert 'driver.get("backend") != "thunder"' not in switch
    assert "lingtu-driver@sunrise" not in switch


def test_active_deployment_files_have_no_sunrise_account_or_home() -> None:
    active_files = (
        "scripts/deploy/deploy_robot.sh",
        "scripts/deploy/sync_robot.ps1",
        "scripts/deploy/thunder/configure_gateway_api_key.sh",
        "scripts/deploy/thunder/lt-driver.service",
        "scripts/deploy/thunder/lt-nav.service",
        "scripts/deploy/thunder/lt-slam.service",
        "scripts/deploy/thunder/lingtu-runtime.conf",
        "scripts/deploy/thunder/lt-host.service",
        "scripts/deploy/thunder/runtime-env.sh",
        "src/kernels/drivers/motion_core/src/runtime/doso.rs",
        "src/lingtu/real/switch.py",
    )

    offenders = [relative for relative in active_files if "sunrise" in _read(relative).lower()]
    assert offenders == []


def test_products_do_not_own_robot_backend_or_deployment_host() -> None:
    for path in sorted((ROOT / "config" / "system" / "products").glob("*.yaml")):
        product = yaml.safe_load(path.read_text(encoding="utf-8"))
        text = str(product)
        assert "go2" not in text
        assert "192.168.123.18" not in text


def test_pure_rust_driver_build_release_and_ci_wiring() -> None:
    doso_rs = _read("src/kernels/drivers/motion_core/src/runtime/doso.rs")
    build_script = _read("scripts/build/build_driver.sh")
    release_script = _read("scripts/deploy/fast_robot_release.sh")
    ci = _read(".github/workflows/native-motion-build.yml")

    assert "K_DRIVER_MOTION_PRINCIPAL" in doso_rs
    assert "remote Brainstem requires mTLS credentials" in doso_rs
    assert "-p lingtu_motion_core_rs --bin lingtu_driver" in build_script
    assert "--features go2" in build_script
    assert "cmake -S" not in build_script
    assert "cmake --build" not in build_script
    assert "cmake_fast.sh" not in build_script
    assert "-p lingtu_motion_core_rs --bin lingtu_driver" in release_script
    assert "-p lingtu_livox_lidar" in release_script
    assert "--bin livox_sdk2_stream" in release_script
    assert "cpp_driver" not in release_script
    assert "cpp_livox_sdk2_stream" not in release_script
    assert "Kitjesen/DOSO-SDK" not in ci
    assert "libgrpc++-dev" not in ci
    assert "protobuf-compiler" not in ci
    assert "src/drivers/real/motion/**" not in ci
    assert "src/kernels/drivers/motion_core/**" in ci
    assert "bash scripts/build/build_driver.sh" in ci
