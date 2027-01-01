from __future__ import annotations

import ast
import os
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
_THUNDER_SERVICE_DIR = ROOT / "scripts" / "deploy" / "thunder"

# Bash-only constructs that systemd mangles before handing ExecStart to the shell.
# Field evidence (2026-07-04): ${VAR:-default} and ${args[@]} produced an empty
# positional arg and crash-looped lingtu-thunder-dds-endpoint for 29h.
_BASH_ONLY_EXECSTART_PATTERNS = (
    re.compile(r"\$\{[^}]*:-"),  # ${VAR:-default} / ${VAR:-${OTHER:-}}
    re.compile(r"\$\{args\[@\]\}"),
    re.compile(r"args=\("),
)


def _read(rel_path: str) -> str:
    return (ROOT / rel_path).read_text(encoding="utf-8-sig")


def _read_dir_rs(rel_dir: str) -> str:
    base = ROOT / rel_dir
    return "\n".join(p.read_text(encoding="utf-8-sig") for p in sorted(base.glob("*.rs")))



def test_traversability_service_uses_product_session_body_to_lidar_translation() -> None:
    text = _read("scripts/deploy/thunder/lt-terrain.service")

    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    for axis in ("X", "Y", "Z"):
        assert f"Environment=LINGTU_TRAVERSABILITY_SENSOR_OFFSET_{axis}_M=" not in text
        assert f'--sensor-offset-{axis.lower()}-m "$${{LINGTU_NAV_SENSOR_OFFSET_{axis}_M}}"' in text


def test_thunder_nav_motion_geometry_comes_only_from_the_product_session() -> None:
    service = _read("scripts/deploy/thunder/lt-nav.service")
    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")
    required_session_keys = (
        "LINGTU_NAV_VEHICLE_LENGTH_M",
        "LINGTU_NAV_VEHICLE_WIDTH_M",
        "LINGTU_NAV_SENSOR_OFFSET_X_M",
        "LINGTU_NAV_SENSOR_OFFSET_Y_M",
        "LINGTU_NAV_SENSOR_OFFSET_Z_M",
    )

    assert "EnvironmentFile=-/run/lingtu/session.env" in service
    for key in required_session_keys:
        assert f"Environment={key}=" not in service
        assert f"${{{key}:?" in runner


def _exec_start_lines(unit_text: str) -> list[str]:
    return [
        line
        for line in unit_text.splitlines()
        if line.startswith("ExecStart=") or line.startswith("ExecStartPre=") or line.startswith("ExecStartPost=")
    ]


def test_generic_deploy_script_owns_flow() -> None:
    text = _read("scripts/deploy/deploy_robot.sh")
    build_plan = _read("src/lingtu/assembly/build_scripts.py")

    assert "LINGTU_DEPLOY_PRODUCT" in text
    assert 'PRODUCT="${LINGTU_DEPLOY_PRODUCT:-}"' in text
    assert 'if [ -z "${PRODUCT}" ] && [ $# -gt 0 ]; then' in text
    assert "LINGTU_DEPLOY_PROFILE" not in text
    assert "compile_run_plan" not in text
    assert "product_native_build_scripts" in text
    assert "LINGTU_DEPLOY_PLAN_ONLY" in text
    assert "tare_explore" not in text
    assert 'scripts/lingtu" --robot "${ROBOT}" --env real up --profile "${profile}"' in text
    assert 'scripts/lingtu" mode "${target_mode}"' in text
    assert "--env real switch" not in text
    assert "LINGTU_DEPLOY_ROBOT" in text
    assert "LINGTU_DEPLOY_MAP" in text
    assert "LINGTU_DEPLOY_INSTALL_SERVICES" in text
    assert "ProductControl" in text
    assert "git reset --hard" not in text
    assert "git pull --ff-only" in text
    assert "LINGTU_PROFILE" not in text
    assert "/opt/ros" not in text
    assert "nohup" not in text
    assert "--daemon" not in text
    assert 'for build_script in "${NATIVE_BUILD_SCRIPTS[@]}"' in text
    for build_script in (
        "scripts/build/build_livox_sdk2_stream.sh",
        "scripts/build/build_slam_core.sh",
        "scripts/build/build_mapd.sh",
        "scripts/build/build_nav_endpoint.sh",
        "scripts/build/build_dds_probe.sh",
        "scripts/build/build_driver.sh",
        "scripts/build/build_orbbec_native.sh",
        "scripts/build/build_camera_dds.sh",
    ):
        assert build_script in build_plan
    assert "scripts/build/build_maps.sh" not in text + build_plan


def test_legacy_s100p_deploy_alias_is_removed() -> None:
    assert not (ROOT / "scripts" / "deploy" / "deploy_s100p.sh").exists()


def test_thunder_service_installer_defaults_to_native_field_cpp_stack() -> None:
    text = _read("scripts/deploy/thunder/install_services.sh")

    assert 'MODE="${1:-field-cpp}"' in text
    assert "lingtu.real.service_catalog install-services" in text
    assert "lingtu.real.service_catalog install-modes" in text
    assert 'catalog_services_for_mode "${MODE}"' in text
    assert 'run_catalog_services "${service_text}"' in text
    assert "from lingtu.real.service_catalog import service_install_unit, service_spec" in text
    assert 'sudo cp "${SCRIPT_DIR}/${unit}" "${systemd_dir}/${unit}"' in text
    assert 'bash "${SCRIPT_DIR}/install_driver_service.sh"' in text
    assert "PYTHONPATH=" in text
    assert "camera-dds|native-camera|camera" not in text
    assert "slam-dds|cpp-slam" not in text
    assert "traversability-dds|terrain-dds" not in text
    assert "field|nav|thunder-nav|field-cpp|dds-cpp" not in text
    assert "lidar-dds|livox|livox-dds" not in text
    assert "nav-dds|cpp-nav" not in text
    assert "lingtu|app|runtime" not in text
    assert "install_" + ("lc" + "m") + "_endpoint_service.sh" not in text
    assert "install_lite_service.sh" not in text
    assert "Unknown real service install mode" in text
    assert "Usage: $0 [<catalog-mode>]" in text
    assert "Catalog modes:" in text
    assert "Compatibility modes:" not in text
    assert "../s100p/install_services.sh" not in text
    assert "ros2-env.sh" not in text
    assert "LINGTU_ENABLE_LEGACY_ROS2_SERVICES" not in text
    assert "LEGACY_INSTALLER" not in text
    assert "ros-compat|legacy)" not in text
    assert "Refusing to install legacy ROS compatibility services by default" not in text
    assert "lite|thunder-lite|basic|thunder-basic" not in text


def test_thunder_runtime_env_has_no_hidden_profile_or_deployment_identity() -> None:
    text = _read("scripts/deploy/thunder/runtime-env.sh")

    assert "LINGTU_ENV:=real" in text
    assert "LINGTU_PROFILE:=" not in text
    assert "export LINGTU_PROFILE" not in text
    assert "LINGTU_MODULE_TRANSPORT:=local" in text
    assert "LINGTU_PROFILE_ADAPTER:=" not in text
    assert "LINGTU_ENDPOINT_TRANSPORT:=local" in text
    assert "LINGTU_ENDPOINT_CONTRACT:=" in text
    assert "LINGTU_SIMULATION_ONLY:=0" in text
    assert "LINGTU_ENABLE_ROBOT_DRIVER:=1" in text
    assert "LINGTU_COMMAND_OUTPUT_MODE:=local_driver" in text
    assert "LINGTU_HARDWARE_CONTROL_BOUNDARY:=module_graph_driver" in text
    assert "LINGTU_LIVOX_LIDAR_IP:=" in text
    assert "LINGTU_LIVOX_HOST_IP:=" in text
    assert "LINGTU_LIVOX_NET_IFACE:=" in text
    assert "LINGTU_LIVOX_LIDAR_IP:=192.168" not in text
    assert "LINGTU_LIVOX_HOST_IP:=192.168" not in text
    assert "LINGTU_LIVOX_NET_IFACE:=eth1" not in text
    assert "LINGTU_MAP_ARTIFACT_CONVERTER" not in text
    assert "LINGTU_MAPS_LIB" not in text
    assert "/opt/ros" not in text
    assert "ROS_DOMAIN_ID" not in text
    assert "RMW_IMPLEMENTATION" not in text


def test_field_python_runtime_is_resolved_once_and_reused() -> None:
    resolver = _read("scripts/deploy/python-runtime.sh")
    deploy = _read("scripts/deploy/deploy_robot.sh")
    installer = _read("scripts/deploy/thunder/install_services.sh")
    catalog_installer = _read("scripts/deploy/thunder/install_catalog_service.sh")
    driver_installer = _read("scripts/deploy/thunder/install_driver_service.sh")
    runtime_env = _read("scripts/deploy/thunder/runtime-env.sh")
    livox_runner = _read("scripts/deploy/thunder/run_livox_dds.sh")
    host_unit = _read("scripts/deploy/thunder/lt-host.service")
    systemd_runner = _read("src/lingtu/real/systemd.py")
    operator_cli = _read("scripts/lingtu")

    assert "resolve_lingtu_python()" in resolver
    assert "Python 3.10 or newer is required" in resolver
    assert "install_lingtu_python_env()" in resolver
    assert "realpath" not in resolver
    assert "readlink -f" not in resolver
    for script in (deploy, installer, catalog_installer, driver_installer, operator_cli):
        assert "resolve_lingtu_python" in script
        assert "${PYTHON:-python3}" not in script
    assert "install_lingtu_python_env" in catalog_installer
    assert '${LINGTU_CONFIG_DIR}/python.env' in runtime_env
    assert "export LINGTU_PYTHON" in runtime_env
    assert ': "${LINGTU_PYTHON:=python3}"' not in livox_runner
    assert "Environment=LINGTU_PYTHON=python3" not in host_unit
    assert 'exec "$${LINGTU_PYTHON}" -m lingtu.real.host' in host_unit
    assert "LINGTU_DDS_PROBE_SCRIPT" not in host_unit + systemd_runner
    assert "LINGTU_DDS_PROBE_BIN" in host_unit + systemd_runner
    assert "LINGTU_DDS_PROBE_ALLOW_BUILD" not in host_unit
    assert "sys.executable" not in systemd_runner


def test_thunder_main_lingtu_service_consumes_product_control_runtime() -> None:
    text = _read("scripts/deploy/thunder/lt-host.service")
    wants = next(line for line in text.splitlines() if line.startswith("Wants="))
    after = next(line for line in text.splitlines() if line.startswith("After="))

    assert "Description=LingTu runtime host (pure-Rust gateway)" in text
    assert wants == "Wants=network-online.target"
    assert after == "After=network-online.target"
    assert "lt-driver.service" not in wants + after
    assert "lt-slam.service" not in wants + after
    assert "lt-nav.service" not in wants + after
    assert "lingtu-thunder-dds-endpoint.service" not in text
    assert "LINGTU_ENV=real" in text
    assert "LINGTU_MODULE_TRANSPORT=local" in text
    assert "NAV_MAP_DIR=" not in text
    assert "LINGTU_INSPECTION_DIR=/var/lib/lingtu/inspection" in text
    assert "LINGTU_OCTOPLANNER3D_MAP=" not in text
    assert "LINGTU_OCTOPLANNER3D_EXECUTABLE=" not in text
    assert "LINGTU_PROFILE=standard" in text
    assert "LINGTU_PROFILE_ADAPTER=" not in text
    assert "LINGTU_PRODUCT=" not in text
    assert "LINGTU_SERVICE_DDS_CHECK=1" in text
    assert "LINGTU_DDS_PROBE_BIN=/opt/lingtu/current/bin/lingtu_dds_probe" in text
    assert "LINGTU_SERVICE_READINESS_JSON=/tmp/lingtu_service_readiness.json" in text
    assert "LINGTU_INSPECTION_LIBRARY=/opt/lingtu/current/lib/liblingtu_inspection.so" in text
    assert (
        "LINGTU_INSPECTION_EVIDENCE_BRIDGE_LIBRARY="
        "/opt/lingtu/current/lib/liblingtu_inspection_evidence_bridge.so" in text
    )
    assert "LINGTU_INSPECTION_EVIDENCE_DIR=/var/lib/lingtu/inspection_evidence" in text
    assert "LINGTU_INSPECTION_EVIDENCE_STATUS_FILE=/dev/shm/lingtu/inspection_evidence_status.json" in text
    assert "LINGTU_CLOUD_VIEWER_MAX_HZ=2" in text
    assert "LINGTU_SCAN_VIEWER_MAX_HZ=10" in text
    assert "lingtu-teleop-dds.service" not in text
    assert "run_http_watchdog.sh" not in text
    assert "--readiness-url http://127.0.0.1:5050/ready" not in text
    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    assert "require_product_session.sh" not in text
    assert '"$${LINGTU_PYTHON}" -m lingtu.real.host' in text
    assert "ros2-env.sh" not in text


@pytest.mark.parametrize(
    "rel_path",
    (
        "scripts/deploy/thunder/install_dds_endpoint_service.sh",
        "scripts/deploy/thunder/lingtu-thunder-dds-endpoint.service",
        "scripts/deploy/thunder/run_dds_endpoint_service.py",
    ),
)
def test_retired_python_dds_field_deployment_files_are_absent(rel_path: str) -> None:
    assert not (ROOT / rel_path).exists()


def test_field_driver_service_is_native_product_entrypoint() -> None:
    unit = _read("scripts/deploy/thunder/lt-driver.service")
    runner = _read("scripts/deploy/thunder/run_driver.sh")
    cargo = _read("src/kernels/drivers/motion_core/Cargo.toml")
    loop_rs = _read("src/kernels/drivers/motion_core/src/runtime/runner.rs")
    bus_rs = _read("src/kernels/drivers/motion_core/src/runtime/bus.rs")
    status = _read("src/kernels/drivers/motion_core/src/status.rs")
    doso = _read("src/kernels/drivers/motion_core/src/runtime/doso.rs")
    core = _read("src/kernels/drivers/motion_core/src/core.rs")

    assert not (ROOT / "src/drivers/real/motion").exists()
    assert "Description=LingTu native field driver" in unit
    assert "lt-nav.service" not in unit
    assert "lingtu-thunder-lite.service" not in unit
    assert "Environment=LINGTU_DRIVER_BIN=" not in unit
    assert "EnvironmentFile=-/run/lingtu/session.env" in unit
    assert "LINGTU_DRIVER_STATUS_FILE=/dev/shm/lingtu/driver_status.json" in unit
    assert "lingtu-thunder-dds-endpoint.service" in unit
    assert "run_driver.sh" in unit
    assert "python" not in unit.lower()
    assert "/opt/ros" not in unit
    assert "build_driver.sh" in runner
    assert "${LINGTU_REPO}/bin/lingtu_driver" in runner
    assert 'exec "${BIN}"' in runner
    assert 'name = "lingtu_driver"' in cargo
    assert "lingtu_zenoh_bus" in cargo
    assert "tonic" in cargo
    assert "refresh_control(" in loop_rs
    assert "RobotControlClient" in doso
    assert "best_effort_stop(body, bus, ActionReason::Shutdown)" in loop_rs
    assert "backend_errors" in status
    assert "state.core.take(send_time_ns)" in loop_rs
    assert "state.observe_cmd_writers(bus, now_ns);" in loop_rs
    assert "body.stop()" in loop_rs
    assert "self.cmd_sub.matched_publishers()" in bus_rs
    assert '"missing_cmd_vel_writer"' in loop_rs
    assert '"ambiguous_cmd_vel_writers"' in loop_rs
    assert "matched_cmd_vel_writers" in status
    assert "cmd_vel_writer_ready" in status
    assert 'frame == "body" || frame == "base_link"' in core

    installer = _read("scripts/deploy/thunder/install_driver_service.sh")
    assert 'install_catalog_service.sh" driver' in installer
    assert "systemctl disable --now" in installer
    assert "lingtu-thunder-dds-endpoint.service" in installer


def test_thunder_service_units_avoid_bash_only_execstart_constructs() -> None:
    """systemd expands ${VAR} before bash; bash-only syntax crash-loops the unit."""
    unit_paths = sorted(_THUNDER_SERVICE_DIR.glob("*.service"))
    assert unit_paths, "expected thunder service unit files"

    offenders: list[str] = []
    for path in unit_paths:
        text = path.read_text(encoding="utf-8-sig")
        for line in _exec_start_lines(text):
            for pattern in _BASH_ONLY_EXECSTART_PATTERNS:
                if pattern.search(line):
                    offenders.append(f"{path.name}: {pattern.pattern}")

    assert not offenders, (
        "ExecStart uses bash-only constructs that systemd mangles "
        f"(use direct flags from Environment= instead): {offenders}"
    )

    # Guard: the old buggy dds-endpoint form must stay rejected.
    buggy = (
        'args=(--contract "${LINGTU_ENDPOINT_CONTRACT}"); '
        'sources="${LINGTU_ENDPOINT_SOURCES:-${LINGTU_ENDPOINT_SOURCE:-}}"; '
        'if [ -n "${sources}" ]; then args+=(--source "${sources}"); fi; '
        'exec "${LINGTU_PYTHON}" scripts/deploy/thunder/run_dds_endpoint_service.py '
        '"${args[@]}"'
    )
    for pattern in _BASH_ONLY_EXECSTART_PATTERNS:
        assert pattern.search(buggy), pattern.pattern


def test_thunder_slam_dds_service_runs_cpp_runtime() -> None:
    text = _read("scripts/deploy/thunder/lt-slam.service")
    runner = _read("scripts/deploy/thunder/run_slam_dds.sh")

    assert "Description=LingTu C++ Zenoh SLAM runtime" in text
    assert "After=network-online.target" in text
    assert "Wants=network-online.target" in text
    assert "After=network-online.target lt-lidar.service" in text
    assert "ConditionPathExists=!/etc/doso/features/lidar.disabled" in text
    assert "Wants=network-online.target lt-lidar.service" not in text
    assert "systemd-time-wait-sync.service" not in text
    assert "wait_for_time_sync.sh" not in text
    assert "time-sync.target" not in text
    assert "robot-lidar.service" not in text
    assert "Environment=LINGTU_SLAM_BIN=" not in text
    assert "LINGTU_SLAM_BACKEND=ltlio" in text
    assert "LINGTU_SLAM_MODE=odometry" in text
    assert "NAV_MAP_DIR=" not in text
    assert "LINGTU_SLAM_MAP=" not in text
    assert "LINGTU_SLAM_TRACK_SEED_FILE=/var/lib/lingtu/maps/active/track_seed.json" not in text
    assert "LINGTU_SLAM_TRACK_INITIAL_X=" not in text
    assert "LINGTU_SLAM_TRACK_INITIAL_Y=" not in text
    assert "LINGTU_SLAM_TRACK_INITIAL_Z=" not in text
    assert "LINGTU_SLAM_TRACK_INITIAL_YAW=" not in text
    assert "Environment=LINGTU_SLAM_CONFIG=" not in text
    assert "${LINGTU_SLAM_CONFIG:?" in runner
    assert "config/robots/doso/thunder_v4" not in text + runner
    assert "LINGTU_DDS_DOMAIN_ID=0" in text
    assert "LINGTU_SLAM_STATUS_JSON=/tmp/lingtu_slam_status.json" in text
    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    assert "LINGTU_SLAM_LIDAR_SCAN_SNAPSHOT_HZ=" not in text
    assert "--lidar-scan-snapshot-hz" not in runner
    assert "run_slam_dds.sh" in text
    assert "native SLAM DDS runtime is missing or not executable" in runner
    assert "build_slam_core.sh" in runner
    assert "${LINGTU_REPO}/bin/slamd" in runner
    assert "--domain-id" in runner
    assert "--mode" in runner
    assert '--map "$LINGTU_SLAM_MAP"' in runner
    assert "--track-against-map-seed-file" in runner
    assert 'track_seed_file="$(dirname "$LINGTU_SLAM_MAP")/track_seed.json"' in runner
    assert "--track-against-map-initial-pose" in runner
    assert "source /opt/lingtu/config/thunder-runtime-env.sh" not in text
    assert "source /opt/lingtu/config/ros2-env.sh" not in text
    assert "python" not in text.lower()
    assert "ros2 run fastlio2" not in text
    assert "rclcpp" not in text


def test_slam_runtime_uses_persisted_track_seed_before_fallback_seed() -> None:
    text = _read("src/kernels/slam/slam_rt/src/slamd_runtime.rs")

    assert "explicit_pose.or_else(|| load_track_seed(seed_file, &map_path))" in text
    assert "save_track_seed(" in text
    assert "track_against_map_initial_pose" in text
    assert "let mut tracking = MapTrackingState::new(" in text
    track_request = text.split('if action == "track_against_map" {', 1)[1].split(
        'if action != "load_map"', 1
    )[0]
    assert "finish_loaded_map(" in track_request
    finish_track = (
        text.split("let finish_loaded_map =", 1)[1]
        .split('"track_against_map" => {', 1)[1]
        .split("_ => {", 1)[0]
    )
    assert "tracking.reset_for_track_request(" in finish_track
    assert "&req.map_path," in finish_track
    assert ".has_initial_pose" in finish_track
    assert "load_track_seed(seed_file, target_map)" in text
    assert "target_map == self.path && self.seed.is_some()" in text


def test_slam_track_against_map_waits_for_inputs_without_disabling() -> None:
    text = _read("src/kernels/slam/slam_rt/src/slamd_runtime.rs")

    assert "fn is_track_against_map_input_wait" in text
    assert 'eprintln!("track_against_map waiting: registered_cloud_unavailable");' in text
    assert 'eprintln!("track_against_map waiting: registered_cloud_stale");' in text
    assert "is_track_against_map_input_wait(&start_st.message)" in text
    assert "backend.poll_relocalize_async()" in text
    assert "project_map_tracking_health" in text


def test_lidar_network_service_waits_for_managed_eth1_before_secondary_address() -> None:
    text = _read("tools/robot/setup_network.sh")

    assert "NetworkManager-wait-online.service" in text
    assert "ip addr replace ${HOST_IP}/${SUBNET_MASK} dev \\$IFACE" in text
    assert "ip route replace ${LIDAR_SUBNET} dev \\$IFACE src ${HOST_IP}" in text
    assert "nmcli device set \\$IFACE managed no" not in text
    assert "ip link set \\$IFACE down" not in text


def test_native_mapd_service_is_packaged_as_a_strict_cpp_boundary() -> None:
    unit = _read("scripts/deploy/thunder/lt-maps.service")
    build = _read("scripts/build/build_mapd.sh")
    package_release = _read("scripts/deploy/package_native_release.sh")
    manifest = _read("src/kernels/maps/maps_rt/Cargo.toml")
    main = _read("src/kernels/maps/maps_rt/src/bin/mapd.rs")
    topics = _read("src/kernels/transport/zenoh_bus/src/generated/topics.rs")

    assert "Description=Native live maps and map service runtime" in unit
    assert "After=network-online.target" in unit
    assert "lt-slam.service" not in unit
    assert "LINGTU_MAPD_BIN=/opt/lingtu/current/bin/mapd" in unit
    assert "LINGTU_MAP_ARTIFACT_CONVERTER" not in unit
    assert "LINGTU_MAPD_STATUS_FILE=/dev/shm/lingtu/mapd_status.json" in unit
    assert "Group=lingtu" in unit
    assert "User=" not in unit
    assert "UMask=0002" in unit
    assert "EnvironmentFile=-/run/lingtu/session.env" in unit
    assert "LINGTU_MAPD_STATE_HZ=" not in unit
    assert "LINGTU_MAPD_STATUS_FILE" in main
    assert "live/voxel/local-collision rate limit" in main
    assert "ExecStartPre=/bin/rm -f /dev/shm/lingtu/mapd_status.json" in unit
    assert "native maps runtime is missing or not executable" in unit
    assert "OctoMap converter" not in unit
    assert "python" not in unit.lower()
    assert 'PRUNE="${PRUNE_BUILD_DIR}/prune"' in build
    assert "ERASOR2" not in build
    assert 'CMAKE_BUILD_TYPE="${BUILD_TYPE}" \\' in build
    assert 'bash "${ROOT}/scripts/build/build_prune.sh"' in build
    assert "native map prune runtime is missing after build" in build
    assert "build_octoplanner3d.sh" not in build
    assert "octoplanner3d_pcd_to_octomap" not in build
    assert "build/prune/prune" in package_release
    assert "packager accepted a mapd bundle without prune" in package_release
    assert "native-release/build/prune/prune" in package_release
    assert "octoplanner3d_pcd_to_octomap" not in package_release
    assert "build/octoplanner3d_headless" not in package_release

    assert "--manifest-path \"${ROOT}/src/kernels/maps/maps_rt/Cargo.toml\"" in build
    assert "cargo build" in build
    assert "cargo test" in build
    assert "libddsc|libpcl_|libvtk" in build
    assert "cmake" not in build.lower().replace("cmake_build_type", "")
    assert "ctest --test-dir" not in build
    assert 'name = "mapd"' in manifest
    assert 'name = "lingtu-mapctl"' in manifest
    for topic in (
        "MAPS_STATE",
        "MAPS_LIVE_CLOUD",
        "MAPS_VOXEL_CLOUD",
        "MAPS_LOCAL_COLLISION",
        "MAPS_ACCUMULATED_CLOUD",
        "MAPS_OCCUPANCY",
        "MAPS_ELEVATION",
        "MAPS_ESDF",
        "MAPS_SCENE",
    ):
        assert topic in topics


def test_thunder_traversability_dds_service_runs_cpp_runtime() -> None:
    text = _read("scripts/deploy/thunder/lt-terrain.service")
    source = _read("src/kernels/nav/traversability_rt/src/daemon.rs")
    cargo = _read("src/kernels/nav/traversability_rt/Cargo.toml")
    topics = _read("src/kernels/transport/zenoh_bus/src/generated/topics.rs")
    idl = _read("src/message/idl/common.idl")

    assert "Description=LingTu native traversability DDS producer" in text
    assert "lt-slam.service" not in text
    assert "require_product_session.sh" not in text
    assert "LINGTU_TRAVERSABILITY_DDS_BIN=/opt/lingtu/current/bin/lingtu_traversability_dds" in text
    assert "LINGTU_TRAVERSABILITY_PUBLISH_HZ=10" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MAP_HZ=5" in text
    assert '--slow-hz "$${LINGTU_TRAVERSABILITY_TERRAIN_MAP_HZ}"' in text
    assert "LINGTU_TRAVERSABILITY_TICK_HZ=50" in text
    assert "LINGTU_TRAVERSABILITY_STATUS_FILE=/dev/shm/lingtu/traversability_status.json" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_DECAY_S=2.0" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_BLOCK_POINTS=5" in text
    assert "LINGTU_TRAVERSABILITY_RADIUS=6" in text
    assert "LINGTU_TRAVERSABILITY_MAX_POINTS=12000" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_CACHE_MAX_POINTS=0" in text
    assert "LINGTU_TRAVERSABILITY_ROBOT_RADIUS_M=0.35" in text
    assert '--robot-radius "$${LINGTU_TRAVERSABILITY_ROBOT_RADIUS_M}"' in text
    assert "LINGTU_TRAVERSABILITY_OBSERVED_FREE_TTL_S=0.60" in text
    assert '--observed-free-ttl-s "$${LINGTU_TRAVERSABILITY_OBSERVED_FREE_TTL_S}"' in text
    assert "LINGTU_TRAVERSABILITY_CLOUD_POSE_MAX_GAP_S=0.25" in text
    assert '--cloud-pose-max-gap-s "$${LINGTU_TRAVERSABILITY_CLOUD_POSE_MAX_GAP_S}"' in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_SOFT_HEIGHT_M=0.14" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_HARD_HEIGHT_M=0.25" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_SOFT_SLOPE_DEG=20" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG=45" in text
    assert '--terrain-soft-height-m "$${LINGTU_TRAVERSABILITY_TERRAIN_SOFT_HEIGHT_M}"' in text
    assert '--terrain-hard-height-m "$${LINGTU_TRAVERSABILITY_TERRAIN_HARD_HEIGHT_M}"' in text
    assert '--terrain-soft-slope-deg "$${LINGTU_TRAVERSABILITY_TERRAIN_SOFT_SLOPE_DEG}"' in text
    assert '--terrain-hard-slope-deg "$${LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG}"' in text
    assert '--sensor-offset-x-m "$${LINGTU_NAV_SENSOR_OFFSET_X_M}"' in text
    assert '--sensor-offset-y-m "$${LINGTU_NAV_SENSOR_OFFSET_Y_M}"' in text
    assert '--sensor-offset-z-m "$${LINGTU_NAV_SENSOR_OFFSET_Z_M}"' in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_CLEAR_DY_OBS=0" in text
    assert '--terrain-clear-dy-obs "$${LINGTU_TRAVERSABILITY_TERRAIN_CLEAR_DY_OBS}"' in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_DY_OBS_DIS=0.30" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_DY_OBS_ANGLE=0.0" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_DY_OBS_REL_Z=-0.5" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_ABS_DY_OBS_REL_Z_THRE=0.2" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_DY_OBS_VFOV=-16.0" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MAX_DY_OBS_VFOV=16.0" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_MIN_DY_OBS_POINT_NUM=1" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_NO_DATA_OBSTACLE=0" in text
    assert "LINGTU_TRAVERSABILITY_TERRAIN_NO_DATA_BLOCK_SKIP_NUM=0" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR=1" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_VOXEL_SIZE=0.20" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_WEAK_TTL_S=0.80" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_STATIC_TTL_S=3.0" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_STATIC_MIN_HITS=3" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_STATIC_MIN_FRAMES=2" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_RAYCAST=1" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_RAYCAST_MIN_FRAMES=2" in text
    assert "LINGTU_TRAVERSABILITY_DYNAMIC_CLEAR_RAYCAST_MAX_RANGE=6.0" in text
    assert "--publish-hz" in text
    assert "--tick-hz" in text
    assert "--resolution" in text
    assert "--radius" in text
    assert "--max-points" in text
    assert "--terrain-decay-s" in text
    assert "--terrain-min-block-points" in text
    assert "--terrain-cache-max-points" in text
    assert "--terrain-clear-dy-obs" in text
    assert "--terrain-min-dy-obs-dis" in text
    assert "--terrain-min-dy-obs-angle" in text
    assert "--terrain-min-dy-obs-rel-z" in text
    assert "--terrain-abs-dy-obs-rel-z-thre" in text
    assert "--terrain-min-dy-obs-vfov" in text
    assert "--terrain-max-dy-obs-vfov" in text
    assert "--terrain-min-dy-obs-point-num" in text
    assert "--terrain-no-data-obstacle" in text
    assert "--terrain-no-data-block-skip-num" in text
    assert "--dynamic-clear" in text
    assert "--dynamic-clear-voxel-size" in text
    assert "--dynamic-clear-weak-ttl-s" in text
    assert "--dynamic-clear-static-ttl-s" in text
    assert "--dynamic-clear-static-min-hits" in text
    assert "--dynamic-clear-static-min-frames" in text
    assert "--dynamic-clear-raycast" in text
    assert "--dynamic-clear-raycast-min-frames" in text
    assert "--dynamic-clear-raycast-max-range" in text
    assert "native traversability DDS producer is missing or not executable" in text
    assert "build_nav_endpoint.sh" in text
    assert "ros2-env.sh" not in text
    assert "python" not in text.lower()
    assert 'systemctl disable "${SERVICE_NAME}"' in _read("scripts/deploy/thunder/install_catalog_service.sh")
    assert "publish_hz: 10.0," in source
    assert "tick_hz: 40.0," in source
    assert "RollingExplorationMap::new(" in source
    assert ".with_terrain_thresholds(" in source
    assert "rolling_exp.update(&xyz, sensor_origin, floor_z, stamp_ns)" in source
    assert 'name = "lingtu_traversability_dds"' in cargo
    assert 'path = "src/bin/lingtu_traversability_dds.rs"' in cargo
    assert "lingtu_mls_core" in cargo
    assert "lingtu_nav_sensors" in cargo
    assert "lingtu_map_core_rs" in cargo
    assert "lingtu_zenoh_bus" in cargo
    assert "$t.wire_key" in source
    assert "pub_!(topics::TRAVERSABILITY," in source
    assert "pub_!(topics::EXPLORATION_GRID," in source
    assert "pub_!(topics::EXPLORATION_SNAPSHOT," in source
    assert "pub_!(topics::EXPLORATION_EXECUTION_SNAPSHOT," in source
    assert "sub!(topics::MAP_CLEARING," in source
    assert "sub!(topics::CLOUD_CLEARING," in source
    assert "use lingtu_zenoh_bus::BusSession;" in source
    assert "dds_qset_reliability" not in source
    assert "RigidTransform::from_odometry(&odom)" in source
    assert "TransformBuffer::new(" in source
    assert "map_body_buf.sample(c_stamp, cfg.cloud_pose_max_gap_s)" in source
    assert "terrain_soft_height_m: 0.14," in source
    assert "terrain_hard_height_m: 0.25," in source
    assert "terrain_soft_slope_deg: 20.0," in source
    assert '.unwrap_or(45.0),' in source
    assert "re.clear();" in source
    assert 'topic: "/nav/map_clearing",\n    wire_key: "rt/nav/map_clearing"' in topics
    assert 'topic: "/nav/cloud_clearing",\n    wire_key: "rt/nav/cloud_clearing"' in topics
    assert "struct Bool" in idl


def test_thunder_livox_dds_service_publishes_native_sdk2_stream() -> None:
    text = _read("scripts/deploy/thunder/lt-lidar.service")
    runner = _read("scripts/deploy/thunder/run_livox_dds.sh")
    time_sync_waiter = _read("scripts/deploy/thunder/wait_for_time_sync.sh")

    assert "Description=LingTu native Livox SDK2 DDS publisher" in text
    assert "After=network-online.target" in text
    assert "Wants=network-online.target" in text
    assert "systemd-time-wait-sync.service" not in text
    assert "time-sync.target" not in text
    assert "Environment=LINGTU_TIME_SYNC_WAIT_SECONDS=8" in text
    assert ("ExecStartPre=-/bin/bash /opt/lingtu/current/scripts/deploy/thunder/wait_for_time_sync.sh") in text
    assert "LINGTU_TIME_SYNC_WAIT_MAX_SECONDS=15" in time_sync_waiter
    assert "LINGTU_TIME_SYNC_WAIT_MARKER:-/run/lingtu/time-sync-wait.done" in time_sync_waiter
    assert "trap mark_wait_complete EXIT" in time_sync_waiter
    assert 'timeout --signal=TERM --kill-after=1s "${wait_seconds}s"' in time_sync_waiter
    assert "NTPSynchronized" in time_sync_waiter
    assert "continuing without synchronized wall clock" in time_sync_waiter
    assert "systemctl" not in time_sync_waiter
    assert time_sync_waiter.rstrip().endswith("exit 0")
    assert "Environment=LINGTU_LIVOX_BIN=" not in text
    assert "LINGTU_LIVOX_CONFIG_DIR=/opt/lingtu/config/livox" in text
    assert "Environment=LINGTU_LIVOX_NET_IFACE=" not in text
    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    assert "run_livox_dds.sh" in text
    assert "native Livox DDS publisher is missing or not executable" in runner
    assert "build_livox_sdk2_stream.sh" in runner
    assert "${LINGTU_REPO}/bin/livox_sdk2_stream" in runner
    assert "Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json" not in text
    assert "ensure_mid360_config_file" in runner
    assert "select_livox_host_ip" not in runner
    assert "${LINGTU_LIVOX_HOST_IP:?" in runner
    assert "${LINGTU_LIVOX_LIDAR_IP:?" in runner
    assert "${LINGTU_LIVOX_NET_IFACE:?" in runner
    assert "require_product_session.sh" not in runner
    assert "LINGTU_LIVOX_LIDAR_FRAME:?" in runner
    assert "LINGTU_LIVOX_IMU_HZ" in runner
    assert "head -n 1" not in runner
    assert "--dds" in runner
    assert "--domain-id" in runner
    assert "--publish-freq" in runner
    assert "--imu-publish-freq" in runner
    assert "--lidar-frame" in runner
    assert "--imu-frame" in runner
    assert "source /opt/lingtu/config/thunder-runtime-env.sh" in runner
    assert "ros2-env.sh" not in text
    assert "ros2-env.sh" not in runner
    assert "livox_ros_driver2" not in text
    assert "livox_ros_driver2" not in runner


@pytest.mark.skipif(os.name == "nt", reason="Runtime contract requires native Bash")
def test_time_sync_waiter_runtime_contract() -> None:
    completed = subprocess.run(
        [
            "bash",
            str(ROOT / "tests" / "scripts" / "deploy" / "test_wait_for_time_sync.sh"),
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=10,
    )

    assert completed.returncode == 0, completed.stderr
    assert "wait_for_time_sync tests passed" in completed.stdout


@pytest.mark.skipif(os.name == "nt", reason="Runtime contract requires native Bash")
def test_python_runtime_selector_preserves_virtualenv_executable() -> None:
    completed = subprocess.run(
        [
            "bash",
            str(ROOT / "tests" / "scripts" / "deploy" / "test_python_runtime.sh"),
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=10,
    )

    assert completed.returncode == 0, completed.stderr
    assert "python runtime tests passed" in completed.stdout


def test_thunder_camera_dds_service_is_optional_and_fails_without_native_publisher() -> None:
    text = _read("scripts/deploy/thunder/lt-camera.service")
    runner = _read("scripts/deploy/thunder/run_camera_dds.sh")
    build = _read("scripts/build/build_camera_dds.sh")
    camera_cargo = _read("src/kernels/media/camera_rt/Cargo.toml")
    nav_rt_cargo = _read("src/kernels/nav/nav_rt/Cargo.toml")
    source_bin = _read("src/kernels/media/camera_rt/src/bin/lingtu_camera_dds.rs")
    source_lib = _read("src/kernels/media/camera_rt/src/camera_dds.rs")
    topics = _read("src/kernels/transport/zenoh_bus/src/generated/topics.rs")
    idl = _read("src/message/idl/sensors.idl")

    assert "Description=LingTu native camera DDS publisher" in text
    assert "Environment=LINGTU_CAMERA_DDS_BIN=" not in text
    assert "Environment=LINGTU_ORBBEC_CAPTURE_BIN=" not in text
    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    assert "run_camera_dds.sh" in text
    assert "native camera DDS publisher is missing or not executable" in runner
    assert "build_camera_dds.sh" in runner
    assert "build_orbbec_native.sh" in runner
    assert "${LINGTU_REPO}/bin/lingtu_camera_dds" in runner
    assert "${LINGTU_REPO}/bin/orbbec_capture" in runner
    assert "--domain-id" in runner
    assert "--capture-bin" in runner
    assert "--frame-id" in runner
    assert "--status-file" in runner
    assert "capture_args=(" in runner
    assert "--color-width" in runner
    assert "--color-height" in runner
    assert "--color-fps" in runner
    assert "--depth-width" in runner
    assert "--depth-height" in runner
    assert "--depth-fps" in runner
    assert "--connect-timeout-ms" in runner
    assert "--timeout-ms" in runner
    assert "--serial-number" in runner
    assert "--uid" in runner
    assert "--product-id" in runner
    assert "--device-index" in runner
    assert "--sdk-config" in runner
    assert "--enable-frame-sync" in runner
    assert '-- "${capture_args[@]}"' in runner
    assert "${LINGTU_CAMERA_FRAME_ID}" in runner
    assert "${LINGTU_CAMERA_STATUS_FILE}" in runner
    assert "${LINGTU_CAMERA_COLOR_WIDTH}" in runner
    assert "${LINGTU_CAMERA_DEPTH_WIDTH}" in runner
    assert "${LINGTU_ORBBEC_CONNECT_TIMEOUT_MS}" in runner
    assert "ros2-env.sh" not in text
    helper = _read("scripts/deploy/thunder/install_catalog_service.sh")
    assert 'systemctl disable "${SERVICE_NAME}"' in helper
    assert "-p lingtu_camera_rt --bin lingtu_camera_dds" in build
    assert "native camera DDS publisher is missing" in build
    assert 'name = "lingtu_camera_dds"' in camera_cargo
    assert 'path = "src/bin/lingtu_camera_dds.rs"' in camera_cargo
    assert "src/drivers/real/camera/native" not in nav_rt_cargo
    assert not (ROOT / "src/nav/cpp/endpoint").exists()
    assert "msg::Image" in source_bin
    assert "msg::CameraInfo" in source_bin
    assert "Command::new(&cfg.capture_bin)" in source_bin
    assert "RecordHeader" in source_bin
    assert "header.dist_k1" in source_lib
    assert "header.dist_k2" in source_lib
    assert "header.dist_p1" in source_lib
    assert "header.dist_p2" in source_lib
    assert "header.dist_k3" in source_lib
    assert "zenoh_publish(camera_color)" in source_bin
    assert "zenoh_publish(camera_depth)" in source_bin
    assert "zenoh_publish(camera_info)" in source_bin
    assert 'topic: "/camera/color/image_raw",\n    wire_key: "rt/camera/color"' in topics
    assert 'topic: "/camera/depth/image_raw",\n    wire_key: "rt/camera/depth"' in topics
    assert 'topic: "/camera/color/camera_info",\n    wire_key: "rt/camera/info"' in topics
    assert "struct Image" in idl
    assert "struct CameraInfo" in idl


def test_thunder_nav_dds_service_enables_bounded_local_planner_diagnostics() -> None:
    text = _read("scripts/deploy/thunder/lt-nav.service")
    config = _read("src/kernels/nav/nav_rt/src/navd.rs") + "\n" + _read("src/kernels/nav/nav_rt/src/navd/config.rs")
    navd_scene = _read_dir_rs("src/kernels/nav/nav_rt/src/navd/scene")
    navd_status = _read("src/kernels/nav/nav_rt/src/bin/navd/status.rs")

    assert "LINGTU_INSPECTION_DIR=/var/lib/lingtu/inspection" in text
    assert "Environment=LINGTU_NAV_STATUS_S=" not in text
    assert "EnvironmentFile=-/run/lingtu/session.env" in text
    assert "LINGTU_NAV_LOCAL_PLANNER_DEBUG_CANDIDATES" not in text
    assert "LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS=" not in text
    assert 'env(f64 "LINGTU_NAV_STATUS_S")' in config
    assert '"--local-map-debug-points"' in config
    assert "worker_scene.sample_debug_obstacle_points(" in navd_scene
    assert "self.scene.debug_obstacle_points()" in navd_status


def test_nav_session_rejects_a_removed_path_library() -> None:
    service = _read("scripts/deploy/thunder/lt-nav.service")
    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")

    assert "Environment=LINGTU_LOCAL_PLANNER_PATHS=" not in service
    assert "EnvironmentFile=-/run/lingtu/session.env" in service
    assert "local planner must be scan" in runner
    assert "LINGTU_LOCAL_PLANNER_PATHS is removed" in runner


def test_nav_runner_uses_product_bound_map_artifacts_without_a_map_root() -> None:
    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")

    assert "NAV_GLOBAL_PLANNER" in runner
    assert "OCTOPLANNER_MAP_PATH" in runner
    assert "FAR_OCCUPANCY_PATH" not in runner
    assert "NAV_MAP_DIR" not in runner


def test_real_nav_preflight_and_runner_support_pcd_only_maps_without_octomap(tmp_path: Path) -> None:
    from lingtu.assembly.graph import ProcessSpec
    from lingtu.control import ProductControl
    from lingtu.real.switch import build_session_environment, start_real_stack
    from lingtu.run_plan import RunPlan
    from lingtu.switch_contracts import SwitchRequest

    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")
    gate = _read("src/kernels/nav/mls_core/src/session.rs")
    operator_cli = _read("scripts/lingtu")

    assert "octomap.ot" not in runner
    assert "octomap.ot" not in operator_cli
    assert 'Some("pcd") | Some("PCD")' in gate
    assert "OctoPlanner3D requires a .pcd point-cloud map" in gate

    nav_process = ProcessSpec(
        name="nav",
        manager="systemd",
        target="lt-nav.service",
        order=40,
        timeout_s=20,
        lifecycle="mode",
        provides=("nav",),
    )
    plan = RunPlan.create(
        product="nav",
        product_variant="standard",
        env="real",
        robot="unitree/go2",
        process_control="systemd",
        modules=(),
        processes=(nav_process,),
        available_processes=(nav_process,),
        stop_before_start=("lt-nav.service",),
        required_topics=(),
        required_capabilities=("saved_map_relocalization", "octoplanner3d_global_planning"),
        critical_modules=(),
        route_contract="robot",
        host_config={
            "_endpoint_transport": "dds",
            "_endpoint_contract": "field_dds_v1",
            "command_output_mode": "endpoint_only",
            "hardware_control_boundary": "driver",
        },
        lifecycle={
            "product": "nav",
            "product_variant": "standard",
            "label": "Nav",
            "session_mode": "navigating",
            "native_control_mode": "autonomy",
            "slam_mode": "localization",
            "requires_map": True,
            "switch_policy": "online",
            "default_for_session_mode": True,
            "online_hot_switch_supported": True,
        },
        native_nav={
            "control_mode": "autonomy",
            "global_planner": "octoplanner3d",
            "local_planner": "scan",
            "publish_cmd_vel": True,
            "check_obstacle": True,
            "allow_teleop_takeover": True,
            "teleop_local_planner": True,
        },
    )
    control = ProductControl(robot="unitree/go2", env="real", process_env={})
    dry_run_report = start_real_stack(
        control,
        SwitchRequest(target_product="nav", map_name="pcd-only-site"),
        environment={"NAV_MAP_DIR": "/maps"},
        state_dir=tmp_path,
        dry_run=True,
        resolved_plan=plan,
    )
    assert dry_run_report.ok is True
    assert dry_run_report.status == "planned"

    plan_path = tmp_path / "plan-pcd-only.json"
    plan.write(plan_path)
    session = build_session_environment(
        run_plan_path=plan_path,
        plan=plan,
        product_session_id="product-pcd-only-1",
    )
    assert session["LINGTU_SLAM_MODE"] == "odometry"
    assert session["OCTOPLANNER_MAP_PATH"] == ""


def test_thunder_nav_dds_service_diagnoses_missing_endpoint_binary() -> None:
    text = _read("scripts/deploy/thunder/lt-nav.service")
    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")
    config_source = _read("src/kernels/nav/nav_rt/src/navd.rs") + "\n" + _read("src/kernels/nav/nav_rt/src/navd/config.rs")
    status = _read("src/kernels/nav/nav_rt/src/bin/navd.rs") + "\n" + _read("src/kernels/nav/nav_rt/src/bin/navd/status.rs")

    assert "Description=LingTu native navigation DDS endpoint" in text
    assert "Wants=network-online.target lt-terrain.service" not in text
    assert "Environment=LINGTU_NAV_DDS_BIN=" not in text
    assert [line for line in text.splitlines() if line.startswith("EnvironmentFile=")] == [
        "EnvironmentFile=-/opt/lingtu/current/etc/lingtu/release-runtime.env",
        "EnvironmentFile=-/run/lingtu/session.env",
        "EnvironmentFile=-/etc/lingtu/stack.env",
        "EnvironmentFile=-/etc/lingtu/nav.env",
    ]
    assert "run_nav_dds.sh" in text
    assert "NAV_GLOBAL_PLANNER=octoplanner3d" in text
    assert "OCTOPLANNER_MAP_PATH=" not in text
    assert "FAR_OCCUPANCY_PATH=" not in text
    assert "LINGTU_NAV_CONTROL_MODE=teleop_avoid" in text
    assert "LINGTU_TELEOP_LOCAL_PLANNER=1" in text
    assert "LINGTU_SLAM_MODE=odometry" in text
    assert "LINGTU_NAV_STATUS_FILE=/dev/shm/lingtu/nav_endpoint_status.json" in text
    assert "User=lingtu" in text
    assert "Group=lingtu" in text
    assert "StateDirectory=lingtu" in text
    assert "LINGTU_NAV_ESTOP_LATCH_FILE=/var/lib/lingtu/nav_estop_latched" in text
    assert "LINGTU_NAV_GEOFENCE_FILE=/var/lib/lingtu/nav_geofences.dat" in text
    assert "Environment=LINGTU_NAV_STATUS_S=" not in text
    assert "NAV_GLOBAL_PLANNER" in runner
    assert "OCTOPLANNER_MAP_PATH" in runner
    assert "FAR_OCCUPANCY_PATH" not in runner
    assert 'case "${LINGTU_SLAM_MODE}" in' in runner
    assert "odometry|mapping|none)" in runner
    assert 'OCTOPLANNER_MAP_PATH=""' in runner
    assert 'FAR_OCCUPANCY_PATH=""' not in runner
    assert "LINGTU_ACTIVE_" not in runner
    assert "--max-speed-mps" in config_source
    assert "--max-accel-mps2" in config_source
    assert 'exec "${LINGTU_NAV_DDS_BIN}"' in runner
    assert "${LINGTU_REPO}/bin/navd" in runner
    assert "nav_args" not in runner
    assert "--gateway-host" not in runner
    assert "--gateway-port" not in runner
    assert "native navigation DDS endpoint is missing or not executable" in runner
    assert "build_nav_endpoint.sh" in runner
    assert "ros2-env.sh" not in text
    assert "ros2-env.sh" not in runner
    assert "LINGTU_NAV_CHECK_OBSTACLE" in config_source
    assert "LINGTU_NAV_MAX_SPEED_MPS" in config_source
    assert "LINGTU_NAV_MAX_ACCEL_MPS2" in config_source
    assert "LINGTU_NAV_VEHICLE_LENGTH_M" in config_source
    assert "LINGTU_NAV_VEHICLE_WIDTH_M" in config_source
    assert "LINGTU_NAV_SENSOR_OFFSET_Z_M" in config_source
    assert 'env_opt("LINGTU_DDS_DOMAIN_ID")' in config_source
    assert 'env(f64 "LINGTU_NAV_DDS_TICK_HZ")' in config_source
    assert 'env(f64 "LINGTU_NAV_STATUS_S")' in config_source
    assert 'env(bool "LINGTU_NAV_CHECK_OBSTACLE")' in config_source
    assert "motion_layer" in config_source
    assert "last_sensor_origin" in status
    assert "dynamic_clusters" in status
    assert "predicted_volumes" in status
    assert '"local_controller": "mppi_3d"' in status
    assert "mppi_steps" in status
    assert "local_planner_footprint" not in status
    assert '"input_gate":' in status
    assert '"control_mode":' in status
    assert '"require_odom":' in status
    assert '"final_safety":' in status
    assert "LINGTU_NAV_ODOM_MAX_AGE_S" in config_source
    assert "LINGTU_NAV_CLOUD_MAX_AGE_S" in config_source


def test_native_endpoint_accepts_only_typed_command_and_operator_motion_inputs() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs") + "\n" + _read_dir_rs("src/kernels/nav/nav_rt/src/bin/navd")
    navd_lib = _read("src/kernels/nav/nav_rt/src/navd.rs")
    runner = _read("scripts/deploy/thunder/run_nav_dds.sh")

    combined = "\n".join((navd_bin, navd_lib))
    assert "drain" + "Legacy" not in combined
    for removed_reader_suffix in (
        "goal_reader_",
        "global_path_reader_",
        "cancel_reader_",
        "teleop_reader_",
    ):
        assert "legacy_" + removed_reader_suffix not in combined
    assert "topics::NAV_COMMAND_REQUEST.wire_key" in navd_bin
    assert "topics::OPERATOR_MOTION_CONTROL.wire_key" in navd_bin
    assert "topics::OPERATOR_MOTION_SAMPLE.wire_key" in navd_bin
    for removed_flag in (
        "allow_" + "legacy_motion_inputs",
        "LINGTU_NAV_ALLOW_" + "LEGACY_MOTION_INPUTS",
        "legacy_" + "motion_inputs_enabled",
        "legacy_" + "inputs_enabled",
    ):
        assert removed_flag not in "\n".join((navd_bin, navd_lib, runner))
    assert "external_global_path" not in navd_bin
    assert "topics::GLOBAL_PATH.wire_key" in navd_bin
    assert "let global_path_pub = session.declare_typed_publisher::<msg::Path>(" in navd_bin


def test_nav_endpoint_uses_relative_height_when_cloud_has_no_height_field() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd/loop_run.rs") + "\n" + _read("src/kernels/nav/nav_rt/src/bin/navd/status.rs")
    navd_scene = _read("src/kernels/nav/nav_rt/src/navd/scene/mod.rs")

    assert "let ground_z = (sensor_origin[2] - self.sensor_offset_z_m) as f32;" in navd_scene
    assert "compute_local_point_heights(&mut self.scratch_xyzh, ground_z);" in navd_scene
    assert "(wz - local_floor).max(0.0)" in navd_scene
    assert "topics::MAP_CLEARING.wire_key" in navd_bin
    assert "topics::CLOUD_CLEARING.wire_key" in navd_bin
    assert "rt.scene.clear();" in navd_bin
    assert '"endpoint": "navd"' in navd_bin
    assert '"local_path_role": "dds_telemetry_and_preview"' in navd_bin
    assert '"path_follower_role": "embedded_before_cmd_vel_gate"' in navd_bin
    assert '"command_boundary": {' in navd_bin
    assert '"final_cmd_vel":' in navd_bin


def test_thunder_catalog_installer_owns_unit_installation() -> None:
    helper = _read("scripts/deploy/thunder/install_catalog_service.sh")

    assert "lingtu.real.service_catalog" in helper
    assert "install-unit" in helper
    assert "thunder-runtime-env.sh" in helper
    assert "ros2-env.sh" not in helper
    assert "run_dds_endpoint_service.py" not in helper
    assert "../s100p/install_services.sh" not in helper


def test_legacy_s100p_ros2_service_templates_are_absent() -> None:
    for rel_path in (
        "scripts/deploy/s100p/lidar.service",
        "scripts/deploy/s100p/slam.service",
        "scripts/deploy/s100p/slam_pgo.service",
        "scripts/deploy/s100p/localizer.service",
        "scripts/deploy/s100p/genz_icp.service",
        "scripts/deploy/s100p/hba.service",
    ):
        assert not (ROOT / rel_path).exists()


def test_retired_localization_units_are_stop_only_field_tombstones() -> None:
    for rel_path in (
        "scripts/deploy/s100p/super_lio.service",
        "scripts/deploy/s100p/super_lio_relocation.service",
    ):
        assert not (ROOT / rel_path).exists()

    assert not (ROOT / "integrations/super_lio").exists()

    real_env = _read("config/system/envs/real.yaml").lower()
    processes = real_env.split("processes:", 1)[1].split("conflicts:", 1)[0]
    assert "super_lio" not in processes
    assert "super-lio" not in processes

    conflicts = real_env.split("conflicts:", 1)[1].split("endpoints:", 1)[0]
    tombstones = {
        "robot-super-lio.service",
        "robot-super-lio-relocation.service",
        "super_lio.service",
        "super_lio_relocation.service",
        "robot-hba.service",
        "robot-genz-icp.service",
        "slam_pgo.service",
    }
    for tombstone in tombstones:
        assert f"- {tombstone}" in conflicts

    installer = _read("scripts/deploy/thunder/install_services.sh").lower()
    assert "super_lio" not in installer
    assert "super-lio" not in installer

    from lingtu.assembly.compile_plan import compile_run_plan
    from lingtu.assembly.config.product import resolve_product_host_runtime

    resolved = resolve_product_host_runtime("nav", "real", robot="unitree/go2")
    plan = compile_run_plan(resolved.product, resolved.env, robot="unitree/go2")
    assert tombstones <= set(plan.stop_before_start)


def test_native_nav_endpoint_has_a_release_install_manifest() -> None:
    nav_rt_cargo = _read("src/kernels/nav/nav_rt/Cargo.toml")
    nav_client_cargo = _read("src/kernels/nav/nav_client/Cargo.toml")
    trav_rt_cargo = _read("src/kernels/nav/traversability_rt/Cargo.toml")
    explore_rt_cargo = _read("src/kernels/explore/explore_rt/Cargo.toml")
    inspection_cargo = _read("src/kernels/nav/inspection_core/Cargo.toml")
    builder = _read("scripts/build/build_nav_endpoint.sh")
    packager = _read("scripts/deploy/package_native_release.sh")
    service = _read("scripts/deploy/thunder/lt-nav.service")

    assert 'name = "navd"' in nav_rt_cargo
    assert 'name = "lingtu_traversability_dds"' in trav_rt_cargo
    assert 'name = "lingtu_explore_dds"' in explore_rt_cargo
    assert 'name = "lingtu_nav_control"' in nav_client_cargo
    assert 'crate-type = ["rlib"]' in nav_rt_cargo
    assert 'crate-type = ["rlib", "cdylib"]' in nav_client_cargo
    assert "cdylib" in inspection_cargo
    assert "liblingtu_nav_client.so" in builder
    assert "liblingtu_inspection_evidence_bridge.so" in builder
    assert "liblingtu_inspection.so" in builder
    assert "cmu_paths" not in builder
    assert "CMU_PATH_PROFILES" not in packager
    assert "cmu_paths" not in packager
    assert "EnvironmentFile=-/opt/lingtu/current/etc/lingtu/release-runtime.env" in service


def test_native_dds_build_scripts_check_service_binaries() -> None:
    slam = _read("scripts/build/build_slam_core.sh")
    livox = _read("scripts/build/build_livox_sdk2_stream.sh")
    nav = _read("scripts/build/build_nav_endpoint.sh")

    assert 'BUILD_DDS_RUNTIME="${LINGTU_SLAM_BUILD_DDS_RUNTIME:-ON}"' in slam
    assert "LINGTU_SLAM_BUILD_CPP_DDS_RUNTIME" in slam
    assert "was removed; use" in slam
    assert "slamd" in slam
    assert "native SLAM DDS runtime is missing" in slam
    assert "LINGTU_SLAM_BUILD_ROS2_DDS_RUNTIME" not in slam

    assert "cargo build" in livox
    assert "lingtu_livox_lidar" in livox
    assert "livox_sdk2_stream" in livox

    assert "navd" in nav
    assert "lingtu_traversability_dds" in nav
    assert "lingtu_explore_dds" in nav
    assert "lingtu_nav_control" in nav
    assert "lingtu_motion_mock_dds" in nav
    assert "liblingtu_nav_client.so" in nav
    assert "pure-Rust navigation binary missing" in nav
    assert "LINGTU_NAV_CPP_BUILD_TESTS:-ON" in nav
    assert "LINGTU_NAV_ENDPOINT_RUN_TESTS:-" in nav
    assert "cargo build -p lingtu_nav_rt -p lingtu_nav_client -p lingtu_inspection_core_rs" in nav
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_sim_adapters" in nav
    assert "--bin navd" in nav
    assert "--bin lingtu_traversability_dds" in nav
    assert "--bin lingtu_explore_dds" in nav
    assert "--bin lingtu_nav_control" in nav
    assert "--bin lingtu_motion_mock_dds" in nav
    assert "--lib" in nav
    assert 'ln -f "$BUILD_DIR/navd"' not in nav
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in nav
    assert "-p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_nav_sensors" in nav
    assert "libddsc|libpcl_|libvtk" in nav
    assert not (ROOT / "src/nav/cpp").exists()
    assert not (ROOT / "tests/nav/cpp").exists()
    assert (ROOT / "src/kernels/nav/nav_core/Cargo.toml").is_file()
    assert (ROOT / "src/kernels/nav/mls_core/Cargo.toml").is_file()


def test_motion_mock_dds_closes_cmd_vel_to_odom_loop_without_hardware() -> None:
    cargo = _read("src/kernels/sim/sim_adapters/Cargo.toml")
    source = _read("src/kernels/sim/sim_adapters/src/bin/lingtu_motion_mock_dds.rs")

    assert 'name = "lingtu_motion_mock_dds"' in cargo
    assert 'path = "src/bin/lingtu_motion_mock_dds.rs"' in cargo
    assert "topics::CMD_VEL.wire_key" in source
    assert "topics::ODOMETRY.wire_key" in source
    assert "topics::TF.wire_key" in source
    assert "(cmd[0] * c - cmd[1] * s) * dt" in source
    assert "(cmd[0] * s + cmd[1] * c) * dt" in source
    assert 'make_header(now, "odom")' in source
    assert 'child_frame_id: "body".into()' in source
    assert 'make_header(now, "map")' in source
    assert 'child_frame_id: "odom".into()' in source
    assert '"lingtu.motion_mock.status.v1"' in source
    assert "LINGTU_MOTION_MOCK_STATUS_FILE" in source


def test_nav_control_external_path_is_explicit_legacy_smoke_only() -> None:
    text = _read("src/kernels/nav/nav_client/src/bin/lingtu_nav_control.rs")
    client = _read("src/kernels/nav/nav_client/src/client.rs")

    assert "clear <map|cloud|all>" in text
    assert "instruction TEXT" in text
    assert "topics::MAP_CLEARING" in client
    assert "topics::CLOUD_CLEARING" in client
    assert "topics::SEMANTIC_INSTRUCTION" in client
    assert "t.wire_key, t.qos" in client
    assert "use lingtu_zenoh_bus::{BusSession," in client
    assert "dds_qset_reliability" not in text
    assert "dds_qset_reliability" not in client
    assert "client.publish_clear(target)" in text
    assert "client.publish_instruction(&text)" in text


def test_nav_control_exposes_typed_exploration_lifecycle() -> None:
    text = _read("src/kernels/nav/nav_client/src/bin/lingtu_nav_control.rs")
    client = _read("src/kernels/nav/nav_client/src/client.rs")

    assert "explore <start|pause|resume|stop> RUN_ID SESSION_ID [REASON]" in text
    assert '"--request-id"' in text
    assert "enums::ExplorationCommandKind::START" in text
    assert "enums::ExplorationCommandKind::PAUSE" in text
    assert "enums::ExplorationCommandKind::RESUME" in text
    assert "enums::ExplorationCommandKind::STOP" in text
    assert "client.send_explore_command(req, timeout)" in text
    assert "topics::EXPLORATION_COMMAND" in client
    assert "topics::EXPLORATION_ACK" in client
    assert "req.wire_key, req.qos, ack.wire_key, ack.qos" in client
    assert "kNavExplorationCommand" not in text


def test_typed_navigation_client_uses_application_ack_as_authority() -> None:
    c_api = _read("src/kernels/nav/nav_client/src/nav_client_c_api.rs")
    demux = _read("src/kernels/nav/nav_client/src/nav_client_c_api/demux.rs")
    client = _read("src/kernels/nav/nav_client/src/client.rs")

    assert "rid == req_id" in demux
    assert "RpcChannel::open(" in c_api
    assert "topics::NAV_COMMAND_ACK" in c_api
    assert "|a: &msg::NavigationCommandAck| a.request_id.as_str()" in client
    assert "topics::NAV_COMMAND_ACK.wire_key" in client
    assert "dds_wait_for_acks" not in c_api
    assert "dds_wait_for_acks" not in client


def test_native_nav_endpoint_uses_shared_dds_qos_catalog() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs") + "\n" + _read("src/kernels/nav/nav_rt/src/bin/navd/loop_run.rs")
    cargo = _read("src/kernels/nav/nav_rt/Cargo.toml")

    assert "use lingtu_zenoh_bus::{BusSession, QosProfile};" in navd_bin
    assert "topics::CMD_VEL.wire_key" in navd_bin
    assert "topics::$t.qos" in navd_bin
    assert "dds_qset_reliability" not in navd_bin
    assert 'name = "navd"' in cargo
    assert "lingtu_zenoh_bus" in cargo
    assert "lingtu_nav_core" in cargo
    assert "lingtu_mls_core" in cargo
    assert (ROOT / "src/kernels/nav/nav_rt/tests/integration/navd_e2e.rs").is_file()


def test_native_motion_publishers_use_canonical_body_frame() -> None:
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs")
    navd_goal_flow = _read("src/kernels/nav/nav_rt/src/bin/navd/goal_flow.rs")
    mock_bin = _read("src/kernels/sim/sim_adapters/src/bin/lingtu_motion_mock_dds.rs")

    assert 'now_header("base_link")' not in navd_bin
    assert 'now_header("base_link")' not in navd_goal_flow
    assert 'make_header(now, "base_link")' not in mock_bin
    assert 'build_path_msg(&waypoints, &self.map_frame)' in navd_goal_flow
    assert 'make_header(now, "body")' in mock_bin
    assert 'child_frame_id: "body".into()' in mock_bin


def test_retired_ota_tree_is_absent_and_native_release_is_canonical() -> None:
    package_script = _read("scripts/deploy/package_native_release.sh")
    installer = _read("scripts/deploy/install_native_release.sh")
    release_guide = _read("scripts/deploy/README.md")
    scripts_index = _read("scripts/README.md")
    component_build_guide = _read("scripts/build/README.md")
    getting_started = ROOT / "docs" / "getting-started.md"
    build_guide = _read("docs/getting-started.md") if getting_started.exists() else ""
    combined = "\n".join(part for part in (package_script, installer, release_guide, build_guide) if part)

    assert not (ROOT / "scripts" / "ota").exists()
    assert 'INSTALLER_SOURCE="${SCRIPT_ROOT}/scripts/deploy/install_native_release.sh"' in package_script
    assert '"${PYTHON_BIN}" -m lingtu.control' in installer
    assert "scripts/deploy/package_native_release.sh" in release_guide
    assert "scripts/ota/" not in scripts_index
    for retired in ("build_nav_package.sh", "deploy_to_robot.sh", "generate_manifest.py"):
        assert retired not in scripts_index
        assert retired not in release_guide

    assert "--packages-select fastlio2 local_planner" not in combined
    assert "--packages-select local_planner" not in combined
    assert "local_planner terrain_analysis terrain_analysis_ext" not in combined
    if build_guide:
        assert "(../scripts/build/README.md)" in build_guide
    assert not (ROOT / "scripts/build/build_octoplanner3d.sh").exists()
    assert "build directly via Cargo" in component_build_guide
    assert "the native camera does not use a ROS2" in component_build_guide
    if build_guide:
        assert "make build           # source ROS Humble" not in build_guide


def test_scripts_readme_uses_product_control_as_field_entrypoint() -> None:
    text = _read("scripts/README.md")

    assert "deploy/deploy_robot.sh" in text
    assert "scripts/lingtu up --profile standard --robot unitree/go2 --env real" in text
    assert "scripts/lingtu status --robot unitree/go2 --env real" in text
    assert "scripts/lingtu down --robot unitree/go2 --env real" in text
    assert "only executes `python -m lingtu.control`" in text
    assert "Build and deploy the old ROS OTA package" not in text
    assert "validate_lcm_jsonl_feed.py" not in text


def test_robot_ops_is_a_thin_product_control_adapter() -> None:
    text = _read("scripts/lingtu")

    assert "LINGTU_GATEWAY_ENV_FILE:-/etc/lingtu/gateway.env" in text
    assert 'source "${gateway_env}"' in text
    assert 'exec "$LINGTU_PYTHON" -m lingtu.control "$@"' in text
    assert "cmd_" not in text
    assert "systemctl" not in text


def test_native_endpoint_uses_and_reports_compiled_product_motion_parameters() -> None:
    config = _read("src/kernels/nav/nav_rt/src/navd/config.rs")
    status = _read("src/kernels/nav/nav_rt/src/bin/navd/status.rs")

    for key in (
        "LINGTU_NAV_GOAL_REACHED_M",
        "LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS",
        "LINGTU_NAV_PATH_FOLLOWER_MIN_SPEED_MPS",
        "LINGTU_NAV_PATH_FOLLOWER_MAX_ACCEL_MPS2",
        "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_ENTER_RAD",
        "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_EXIT_RAD",
        "LINGTU_TELEOP_MAX_SPEED_MPS",
        "LINGTU_TELEOP_MAX_YAW_RATE",
    ):
        assert key in config
    assert '"native_product":' in status
    assert '"control_loop_health":' in status
    assert '"local_path_role":' in status
    assert '"path_follower_role":' in status


def test_persistent_stack_units_target_lt_stack_without_session_gate() -> None:
    expected_units = (
        "scripts/deploy/thunder/lt-lidar.service",
        "scripts/deploy/thunder/lt-slam.service",
        "scripts/deploy/thunder/lt-maps.service",
        "scripts/deploy/thunder/lt-terrain.service",
        "scripts/deploy/thunder/lt-nav.service",
        "scripts/deploy/thunder/lt-explore.service",
        "scripts/deploy/thunder/lt-camera.service",
        "scripts/deploy/thunder/lt-video.service",
        "scripts/deploy/thunder/lt-host.service",
    )
    for relative in expected_units:
        unit = _read(relative)
        assert "EnvironmentFile=-/run/lingtu/session.env" in unit
        assert "require_product_session.sh" not in unit
        assert "Restart=on-failure" in unit

    assert (ROOT / "scripts" / "deploy" / "thunder" / "lt-stack.target").is_file()
    assert not (ROOT / "scripts" / "deploy" / "thunder" / "require_product_session.sh").exists()
    assert not (ROOT / "scripts" / "deploy" / "thunder" / "lt-control.service").exists()


def test_product_switch_uses_gateway_availability_before_runtime_readiness() -> None:
    runner = _read("src/lingtu/real/systemd.py")

    assert "service_spec(service)" in runner
    assert "http_check=True" in runner
    assert '"http://127.0.0.1:5050/ready"' in runner
    assert 'payload.get("startup_state") == "ready"' in runner
    assert "http_startup_not_ready:" in runner
    assert "status_file_stale:" in runner


def test_retired_field_gate_wrappers_stay_absent() -> None:
    for retired in (
        "motion_smoke.py",
        "gate_support.py",
        "system_acceptance.py",
        "map_acceptance.py",
        "ble.py",
    ):
        assert not (ROOT / "src" / "diagnostics" / "field" / retired).exists()


def test_rerun_gateway_live_is_ros_free_gateway_viewer() -> None:
    path = ROOT / "tools" / "visualization" / "rerun_gateway_live.py"
    text = path.read_text(encoding="utf-8-sig")
    tree = ast.parse(text, filename=str(path))
    imports: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imports.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imports.add(node.module)

    assert "rclpy" not in imports
    assert "runtime.adapters.ros2.context" not in imports
    assert "/api/v1/runtime/dataflow" in text
    assert "Gateway-backed Rerun live viewer" in text


# Verify real stack startup/shutdown keeps lt-stack.target active for OTA restarts.
def test_sync_stack_target(tmp_path: Path, monkeypatch) -> None:
    from lingtu.assembly.graph import ProcessSpec
    from lingtu.real.switch import start_real_stack, stop_real_stack
    from lingtu.real.systemd import SystemdRunner
    from lingtu.run_plan import RunPlan
    from lingtu.switch_contracts import ProcessReport, SwitchRequest

    class FakeManager:
        def __init__(self) -> None:
            self.active_units: set[str] = set()
            self.calls: list[tuple[str, str]] = []

        def available(self, target: str) -> bool:
            return target == "lt-stack.target"

        def active(self, target: str) -> bool:
            return target in self.active_units

        def start(self, target: str, timeout_s: float) -> None:
            self.calls.append(("start", target))
            self.active_units.add(target)

        def stop(self, target: str, timeout_s: float) -> None:
            self.calls.append(("stop", target))
            self.active_units.discard(target)

    mgr = FakeManager()
    runner = SystemdRunner(manager=mgr, readiness=object())
    assert runner.sync_target("missing.target", active=True) is False
    assert runner.sync_target("lt-stack.target", active=True) is True
    assert runner.sync_target("lt-stack.target", active=True) is False
    assert runner.sync_target("lt-stack.target", active=False) is True
    assert mgr.calls == [("start", "lt-stack.target"), ("stop", "lt-stack.target")]

    mgr.calls.clear()

    class StubRunner:
        def apply(self, plan: RunPlan) -> ProcessReport:
            return ProcessReport(product=plan.product, env="real", action="apply", ok=True, status="active")

        def stop(self, plan: RunPlan, *, dry_run: bool = False) -> ProcessReport:
            return ProcessReport(product=plan.product, env="real", action="stop", ok=True, status="stopped")

        def sync_target(self, target: str, *, active: bool) -> bool:
            return runner.sync_target(target, active=active)

    class StubControl:
        env = "real"

        def _systemd_runner(self) -> StubRunner:
            return StubRunner()

    nav_proc = ProcessSpec("nav", "systemd", "lt-nav.service", 40, 20, "mode")
    plan = RunPlan.create(
        product="nav",
        product_variant="standard",
        env="real",
        robot="doso/thunder_v4",
        process_control="systemd",
        modules=(),
        processes=(nav_proc,),
        available_processes=(nav_proc,),
        stop_before_start=(),
        required_topics=(),
        required_capabilities=(),
        critical_modules=(),
        route_contract="robot",
        host_config={"command_output_mode": "endpoint_only", "hardware_control_boundary": "driver"},
        lifecycle={"product_variant": "standard"},
        native_nav={
            "control_mode": "autonomy",
            "global_planner": "octoplanner3d",
            "local_planner": "scan",
            "publish_cmd_vel": True,
            "check_obstacle": True,
            "allow_teleop_takeover": True,
            "teleop_local_planner": True,
        },
    )
    report = start_real_stack(
        StubControl(),
        SwitchRequest(target_product="nav"),
        environment={"LINGTU_SESSION_ROOT": str(tmp_path)},
        state_dir=tmp_path,
        resolved_plan=plan,
    )
    assert report.ok is True
    assert "lt-stack.target" in mgr.active_units
    monkeypatch.setattr("lingtu.real.switch.stop_native_motion", lambda *_a, **_kw: None)
    stop_report = stop_real_stack(
        StubControl(),
        plan,
        environment={"LINGTU_SESSION_ROOT": str(tmp_path), "LINGTU_NAV_SERVICE": "missing.service"},
        state_dir=tmp_path,
    )
    assert stop_report.ok is True
    assert "lt-stack.target" not in mgr.active_units
    assert mgr.calls == [("start", "lt-stack.target"), ("stop", "lt-stack.target")]
