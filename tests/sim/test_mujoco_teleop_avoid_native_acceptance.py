from __future__ import annotations

import inspect
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import sim.scripts.mujoco.teleop_avoid_native_acceptance as acceptance
from sim.scripts.mujoco.teleop_avoid_native_acceptance import (
    _binary_source_provenance,
    _path_lateral_offset_m,
    _with_native_env,
    build_parser,
    prepare_runtime,
)


def _platform_os(name: str) -> SimpleNamespace:
    platform_os = SimpleNamespace(**vars(os))
    platform_os.name = name
    return platform_os


def test_manifest_uses_scan_with_live_mapd_collision() -> None:
    manifest = json.loads(
        Path("config/acceptance/mujoco/teleop_avoid.json").read_text(
            encoding="utf-8"
        )
    )

    assert manifest["navigation_runtime"]["local_planner"] == "scan"
    assert manifest["slam_runtime"]["provider"] == "ltlio"
    assert manifest["sensor_runtime"]["scan_time_profile"] == "physical_rolling"
    assert manifest["sensor_runtime"]["publish_odom_prior"] is False
    assert "path_library" not in manifest["paths"]
    assert "rt/maps/local_collision" in manifest["contracts"]["navigation_inputs"]


def test_local_detour_is_measured_from_command_corridor_not_path_chord() -> None:
    diagonal_detour = [
        [0.0, 0.0, 0.0],
        [0.4, -0.4, 0.0],
        [0.8, -0.8, 0.0],
    ]

    assert _path_lateral_offset_m(diagonal_detour, 0.0) == pytest.approx(0.8)
    assert _path_lateral_offset_m(diagonal_detour, -math.pi / 4.0) == pytest.approx(0.0)


@pytest.mark.parametrize(
    ("final_published", "final_nonzero", "progress_m", "command_vy", "odom_yaw", "expected_blocker"),
    [
        (True, True, 0.4, 0.0, 0.0, None),
        (True, False, 0.0, 0.0, 0.0, "nonzero_control_missing"),
        (False, True, 0.4, 0.0, 0.0, "nonzero_control_missing"),
        (True, True, 0.0, 0.0, 0.0, "odometry_forward_progress_insufficient"),
        (True, True, 0.4, 0.18, math.pi / 2.0, None),
        (True, True, -0.4, 0.18, math.pi / 2.0, "odometry_forward_progress_insufficient"),
    ],
)
def test_attached_case_requires_published_motion_and_odometry_progress_without_starting_runtime(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    final_published: bool,
    final_nonzero: bool,
    progress_m: float,
    command_vy: float,
    odom_yaw: float,
    expected_blocker: str | None,
) -> None:
    readiness = SimpleNamespace(kind="file", target="nav.status.json")
    plan = SimpleNamespace(
        product="teleop_avoid",
        native_process_environment={"LINGTU_HOST_BOOT_ID": "boot"},
        processes=tuple(
            SimpleNamespace(
                name=name,
                command=SimpleNamespace(readiness=readiness),
            )
            for name in (
                "lidar_publisher",
                "imu_publisher",
                "camera_publisher",
                "slam_runtime",
                "nav_runtime",
            )
        ),
    )
    calls: list[tuple[str, ...]] = []
    command_vx = 0.0 if command_vy else 0.18
    odom_command_heading = odom_yaw + math.atan2(command_vy, command_vx)

    def control(_binary, arguments, **_kwargs):
        calls.append(tuple(arguments))
        if arguments[0] == "stop":
            return {"returncode": 0, "stdout": "accepted stop: exact"}
        return {"returncode": 0, "stdout": "motion events"}

    monkeypatch.setattr(acceptance, "_run_control", control)
    monkeypatch.setattr(
        acceptance,
        "parse_operator_motion_events",
        lambda _output: [{"action": action, "accepted": True} for action in ("claim", "sample", "hold", "release")],
    )
    monkeypatch.setattr(
        acceptance,
        "_samples",
        lambda *_args, **_kwargs: [
            {
                "wall_s": float(index),
                "nav": {
                    "stamp_s": float(index),
                    "control_mode": "teleop_avoid",
                    "input_gate": {"ready": True},
                    "final_cmd_vel": {"vx": 0.2 if final_nonzero else 0.0, "vy": 0.0, "wz": 0.0},
                    "final_output": {"published": final_published},
                    "teleop": {
                        "reason": reason,
                        "obstacle_distance_m": -1.0,
                        "output": {"vx": 0.2, "vy": 0.1, "wz": 0.0},
                    },
                    "local_path_points": 4,
                    "local_path": [
                        [0.0, 0.0, 0.0],
                        [0.7, 1.0, 0.0],
                        [2.5, 1.0, 0.0],
                        [3.5, 0.0, 0.0],
                    ],
                    "control_authority": {"resume_required": False},
                },
                "slam": {
                    "stamp_s": float(index),
                    "has_odom": True,
                    "odometry": {
                        "frame_id": "odom",
                        "child_frame_id": "body",
                        "pose": {
                            "x": (index - 1) * progress_m / 2.0 * math.cos(odom_command_heading),
                            "y": (index - 1) * progress_m / 2.0 * math.sin(odom_command_heading),
                            "z": 0.0,
                            "qx": 0.0,
                            "qy": 0.0,
                            "qz": math.sin(odom_yaw / 2.0),
                            "qw": math.cos(odom_yaw / 2.0),
                        },
                    },
                },
            }
            for index, reason in enumerate(
                ("terrain_slow", "accepted", "accepted"),
                start=1,
            )
        ],
    )
    monkeypatch.setattr(acceptance, "_status", lambda _path: {"stamp_s": 10.0})
    monkeypatch.setattr(
        acceptance,
        "_fresh_zero",
        lambda *_args, **_kwargs: [
            {
                "stamp_s": 11.0 + index,
                "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            }
            for index in range(acceptance.POST_STOP_REQUIRED_STATUS_SAMPLES)
        ],
    )
    args = SimpleNamespace(domain_base=225, command_vx=command_vx, command_vy=command_vy, duration_s=None)

    result = acceptance.run_attached(
        plan=plan,
        run_plan_path=tmp_path / "run-plan.json",
        product_session_id="s" * 32,
        prepared={
            "binaries": {"navigation_control": tmp_path / "navctl.exe"},
            "manifest": {
                "teleop_command": {"duration_s": 1.0},
                "detour_acceptance": {"minimum_forward_progress_m": 0.3},
                "robot_geometry": {
                    "vehicle_length_m": 1.0,
                    "vehicle_width_m": 0.6,
                }
            },
        },
        args=args,
    )

    assert result["ok"] is (expected_blocker is None)
    if expected_blocker is not None:
        assert expected_blocker in result["blockers"]
    assert result["metrics"]["odometry_forward_progress_m"] == pytest.approx(progress_m)
    assert result["sensor_processes"] == [
        "lidar_publisher",
        "imu_publisher",
        "camera_publisher",
    ]
    assert result["robot_geometry"] == {
        "vehicle_length_m": 1.0,
        "vehicle_width_m": 0.6,
    }
    assert [call[0] for call in calls] == ["operator-motion", "stop"]
    assert calls[0][calls[0].index("--duration-s") + 1] == "1.0"
    source = inspect.getsource(acceptance.run_attached)
    assert "Popen" not in source
    assert "ManagedProcess" not in source
    assert "execute_case" not in source


def test_binary_provenance_includes_native_client_shared_library(tmp_path) -> None:
    control = tmp_path / "lingtu_nav_control"
    client_library = tmp_path / "liblingtu_nav_client.so"
    control.write_bytes(b"control")
    client_library.write_bytes(b"client")

    provenance, blockers = _binary_source_provenance({"navigation_control": control})

    assert blockers == []
    dependency = provenance["navigation_control"]["runtime_dependencies"]
    assert dependency["lingtu_nav_client"]["path"] == str(client_library)
    assert dependency["lingtu_nav_client"]["size_bytes"] == len(b"client")
    dependency_specs = dependency["lingtu_nav_client"]["source_specs"]
    assert all(not Path(spec).as_posix().endswith("bin/lingtu_nav_control.rs") for spec in dependency_specs)


def test_binary_provenance_uses_windows_nav_client_dll_for_exe(tmp_path) -> None:
    control = tmp_path / "lingtu_nav_control.exe"
    client_library = tmp_path / "lingtu_nav_client.dll"
    control.write_bytes(b"control")
    client_library.write_bytes(b"client")

    provenance, blockers = _binary_source_provenance({"navigation_control": control})

    assert "native_runtime_dependency_missing:navigation_control" not in blockers
    dependency = provenance["navigation_control"]["runtime_dependencies"]
    assert dependency["lingtu_nav_client"]["path"] == str(client_library)
    assert dependency["lingtu_nav_client"]["size_bytes"] == len(b"client")


def test_binary_provenance_uses_current_native_source_tree(tmp_path: Path) -> None:
    navigation = tmp_path / "navd"
    navigation.write_bytes(b"navigation")

    provenance, blockers = _binary_source_provenance({"navigation": navigation})

    item = provenance["navigation"]
    normalized_specs = [Path(spec).as_posix() for spec in item["source_specs"]]
    assert any(spec.endswith("src/kernels/nav/nav_rt/Cargo.toml") for spec in normalized_specs)
    assert any(spec.endswith("src/kernels/nav/nav_rt/src") for spec in normalized_specs)
    assert any(spec.endswith("src/kernels/nav/nav_core/Cargo.toml") for spec in normalized_specs)
    assert any(spec.endswith("src/kernels/nav/inspection_core/Cargo.toml") for spec in normalized_specs)
    assert any(spec.endswith("src/kernels/transport/zenoh_bus/Cargo.toml") for spec in normalized_specs)
    retired_endpoint_root = "src/nav/services/" + "endpoint/cpp"
    assert all(retired_endpoint_root not in spec for spec in normalized_specs)
    assert all("src/nav/cpp/endpoint" not in spec for spec in normalized_specs)
    excluded_specs = [Path(spec).as_posix() for spec in item["excluded_source_specs"]]
    assert any(spec.endswith("src/kernels/nav/nav_rt/src/bin/lingtu_nav_control.rs") for spec in excluded_specs)
    assert "missing_source_specs" not in item
    assert not any(blocker.startswith("native_source_spec_missing:navigation:") for blocker in blockers)


def test_binary_provenance_includes_slam_build_contract(tmp_path: Path) -> None:
    slam = tmp_path / "slamd"
    slam.write_bytes(b"slam")

    provenance, blockers = _binary_source_provenance({"slam": slam})

    normalized_specs = [Path(spec).as_posix() for spec in provenance["slam"]["source_specs"]]
    for suffix in (
        "src/kernels/slam/slam_rt/Cargo.toml",
        "src/kernels/slam/slam_rt/src",
        "src/kernels/slam/lidar_frontend/Cargo.toml",
        "src/kernels/slam/lidar_frontend/src",
        "src/kernels/slam/map_opt_core/Cargo.toml",
        "src/kernels/slam/map_opt_core/src",
    ):
        assert any(spec.endswith(suffix) for spec in normalized_specs)
    assert not any(spec.endswith("src/localization/ltlio/src") for spec in normalized_specs)
    assert "missing_source_specs" not in provenance["slam"]
    assert not any(blocker.startswith("native_source_spec_missing:slam:") for blocker in blockers)


@pytest.mark.parametrize("changed_source", (
    "src/kernels/slam/slam_rt/Cargo.toml",
    "src/kernels/slam/slam_rt/src/slamd_runtime.rs",
    "src/kernels/slam/lidar_frontend/src/esekf.rs",
    "src/kernels/slam/map_opt_core/src/loop_icp.rs",
))
def test_binary_provenance_tracks_slam_core_and_dependency_changes(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    changed_source: str,
) -> None:
    fake_root = tmp_path / "source-root"
    source_files = (
        fake_root / "src/kernels/slam/slam_rt/Cargo.toml",
        fake_root / "src/kernels/slam/slam_rt/src/slamd_runtime.rs",
        fake_root / "src/kernels/slam/lidar_frontend/Cargo.toml",
        fake_root / "src/kernels/slam/lidar_frontend/src/esekf.rs",
        fake_root / "src/kernels/slam/map_opt_core/Cargo.toml",
        fake_root / "src/kernels/slam/map_opt_core/src/loop_icp.rs",
        fake_root / "src/kernels/maps/map_core/Cargo.toml",
        fake_root / "src/kernels/maps/map_core/src/lib.rs",
        fake_root / "src/kernels/transport/zenoh_bus/Cargo.toml",
        fake_root / "src/kernels/transport/zenoh_bus/src/lib.rs",
        fake_root / "src/message/idl/messages.idl",
        fake_root / "src/message/topics/core.yaml",
        fake_root / "cmake/LingTuZenoh.cmake",
        fake_root / "src/message/generated/topics.hpp",
        fake_root / "src/transport/dds/profile.hpp",
        fake_root / "src/transport/zenoh/bus.hpp",
    )
    for source in source_files:
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text("source", encoding="utf-8")
    future_ns = time.time_ns() + 1_000_000_000
    os.utime(fake_root / changed_source, ns=(future_ns, future_ns))
    slam = tmp_path / "slamd"
    slam.write_bytes(b"slam")
    monkeypatch.setattr(acceptance, "ROOT", fake_root)

    provenance, blockers = acceptance._binary_source_provenance({"slam": slam})

    assert provenance["slam"]["source_latest_mtime_ns"] == future_ns
    assert "native_binary_stale:slam" in blockers


def test_binary_provenance_covers_transitive_native_build_contracts(
    tmp_path: Path,
) -> None:
    binaries = {
        "mapd": tmp_path / "mapd",
        "traversability": tmp_path / "lingtu_traversability_dds",
        "navigation_control": tmp_path / "lingtu_nav_control",
        "sensor_publisher": tmp_path / "livox_sdk2_stream",
    }
    for binary in binaries.values():
        binary.write_bytes(binary.name.encode("utf-8"))
    (tmp_path / "liblingtu_nav_client.so").write_bytes(b"nav-client")

    provenance, blockers = _binary_source_provenance(binaries)

    expected_suffixes = {
        "mapd": (
            "src/kernels/maps/maps_rt/Cargo.toml",
            "src/kernels/maps/maps_rt/src",
            "src/kernels/maps/map_core/Cargo.toml",
            "src/kernels/transport/zenoh_bus/Cargo.toml",
        ),
        "traversability": (
            "src/kernels/nav/nav_rt/src/bin/lingtu_traversability_dds.rs",
            "src/kernels/nav/nav_core/Cargo.toml",
            "src/kernels/transport/zenoh_bus/Cargo.toml",
        ),
        "navigation_control": (
            "src/message/protocol/exploration.hpp",
            "src/message/protocol/operator_motion.hpp",
        ),
        "sensor_publisher": (
            "src/drivers/real/lidar/sdk2_stream/CMakeLists.txt",
            "src/drivers/real/lidar/native",
        ),
    }
    for artifact, suffixes in expected_suffixes.items():
        normalized_specs = [Path(spec).as_posix() for spec in provenance[artifact]["source_specs"]]
        assert all(any(spec.endswith(suffix) for spec in normalized_specs) for suffix in suffixes)
        assert "missing_source_specs" not in provenance[artifact]
        assert not any(blocker.startswith(f"native_source_spec_missing:{artifact}:") for blocker in blockers)


def test_formal_command_defaults_to_half_meter_per_second_with_override() -> None:
    defaults = build_parser().parse_args([])
    assert defaults.duration_s is None
    assert (defaults.command_vx, defaults.command_vy, defaults.command_wz) == (
        0.5,
        0.0,
        0.0,
    )
    overridden = build_parser().parse_args(
        [
            "--command-vx",
            "0.31",
            "--command-vy",
            "-0.2",
            "--command-wz",
            "0.7",
            "--duration-s",
            "12",
            "--start-yaw-deg",
            "90",
        ]
    )
    assert (
        overridden.command_vx,
        overridden.command_vy,
        overridden.command_wz,
        overridden.duration_s,
        overridden.start_yaw_deg,
    ) == (0.31, -0.2, 0.7, 12.0, 90.0)


def test_scene_only_preparation_generates_no_saved_map(tmp_path: Path) -> None:
    manifest = {
        "world": "",
        "asset_builder": {
            "kind": "scene_only",
            "scene_preset": "corridor",
            "length": 3.0,
            "width": 1.8,
        },
    }

    preparation = acceptance._prepare_teleop_scene_asset(manifest, tmp_path)

    assert preparation["ok"] is True
    assert preparation["reason"] == "teleop_scene_prepared"
    scene = Path(preparation["scene_xml"])
    assert scene.is_file()
    assert manifest["world"] == str(scene)
    assert not (tmp_path / "prepared_assets" / "same_source_map").exists()
    assert "map_dir" not in manifest
    assert "map_files" not in manifest


def test_product_contract_rejects_localization_and_saved_map_inputs() -> None:
    from sim.scripts.mujoco import native_navigation_acceptance as native

    manifest = native._load_manifest(acceptance.DEFAULT_MANIFEST)
    manifest["slam_runtime"]["mode"] = "localization"
    manifest["map_dir"] = "maps/legacy"
    manifest["map_files"] = {"slam": "map.pcd"}

    evidence = acceptance._teleop_product_contract_evidence(manifest)

    assert evidence["ok"] is False
    assert "teleop_slam_runtime_mode_not_mapping" in evidence["blockers"]
    assert "teleop_saved_map_contract_forbidden" in evidence["blockers"]


def test_generic_navigation_preflight_stays_map_required() -> None:
    from sim.scripts.mujoco import native_navigation_acceptance as native

    _binaries, map_paths, blockers, _provenance = native._preflight({})
    _free_binaries, free_paths, free_blockers, free_provenance = native._preflight_map_free({})

    assert any(blocker.startswith("map_artifact_missing:") for blocker in blockers)
    assert {"map_dir", "slam", "planner", "metadata"} <= set(map_paths)
    assert not any(blocker.startswith("map_artifact_missing:") for blocker in free_blockers)
    assert not {"map_dir", "slam", "planner", "metadata"} & set(free_paths)
    assert free_provenance["map_contract"]["required"] is False


def test_binary_provenance_fails_closed_when_source_specs_move(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    missing_root = tmp_path / "missing-source-root"
    missing_root.mkdir()
    navigation = tmp_path / "navd"
    navigation.write_bytes(b"navigation")
    monkeypatch.setattr(acceptance, "ROOT", missing_root)

    provenance, blockers = acceptance._binary_source_provenance({"navigation": navigation})

    item = provenance["navigation"]
    assert item["missing_source_specs"]
    assert "newer_than_sources" not in item
    assert any(blocker.startswith("native_source_spec_missing:navigation:") for blocker in blockers)


def test_binary_provenance_tracks_c_abi_header_changes(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_root = tmp_path / "source-root"
    nav_rt = fake_root / "src" / "kernels" / "nav" / "nav_rt"
    zenoh_bus = fake_root / "src" / "kernels" / "transport" / "zenoh_bus"
    common_files = (
        fake_root / "src" / "message" / "idl" / "messages.idl",
        fake_root / "src" / "message" / "topics" / "core.yaml",
        fake_root / "cmake" / "LingTuZenoh.cmake",
        fake_root / "src" / "message" / "generated" / "topics.hpp",
        fake_root / "src" / "transport" / "dds" / "profile.hpp",
        fake_root / "src" / "transport" / "zenoh" / "bus.hpp",
        fake_root / "src" / "message" / "protocol" / "exploration.hpp",
        fake_root / "src" / "message" / "protocol" / "inspection.hpp",
        fake_root / "src" / "message" / "protocol" / "navigation.hpp",
        fake_root / "src" / "message" / "protocol" / "operator_motion.hpp",
    )
    sources = (
        nav_rt / "Cargo.toml",
        nav_rt / "src" / "bin" / "lingtu_nav_control.rs",
        nav_rt / "src" / "client.rs",
        zenoh_bus / "Cargo.toml",
        zenoh_bus / "src" / "lib.rs",
        *common_files,
    )
    for source in sources:
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text("source", encoding="utf-8")

    control = tmp_path / "lingtu_nav_control"
    client_library = tmp_path / "liblingtu_nav_client.so"
    control.write_bytes(b"control")
    client_library.write_bytes(b"client")
    c_api_source = nav_rt / "src" / "nav_client_c_api.rs"
    c_api_source.write_text("abi", encoding="utf-8")
    future_ns = time.time_ns() + 1_000_000_000
    os.utime(c_api_source, ns=(future_ns, future_ns))
    monkeypatch.setattr(acceptance, "ROOT", fake_root)

    provenance, blockers = acceptance._binary_source_provenance({"navigation_control": control})

    assert provenance["navigation_control"]["source_latest_mtime_ns"] == future_ns
    assert "native_binary_stale:navigation_control" in blockers
    assert "native_runtime_dependency_stale:navigation_control" in blockers


def test_binary_provenance_tracks_sensor_publisher_idl_changes(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_root = tmp_path / "source-root"
    publisher_source = fake_root / "src" / "drivers" / "real" / "lidar" / "sdk2_stream" / "main.cpp"
    publisher_cmake = publisher_source.with_name("CMakeLists.txt")
    common_files = (
        fake_root / "src" / "message" / "idl" / "messages.idl",
        fake_root / "src" / "message" / "topics" / "core.yaml",
        fake_root / "cmake" / "LingTuZenoh.cmake",
        fake_root / "src" / "message" / "generated" / "topics.hpp",
        fake_root / "src" / "transport" / "dds" / "profile.hpp",
        fake_root / "src" / "transport" / "zenoh" / "bus.hpp",
        fake_root / "src" / "drivers" / "real" / "lidar" / "native" / "dds_module.cpp",
    )
    for source in (publisher_source, publisher_cmake, *common_files):
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text("source", encoding="utf-8")

    publisher = tmp_path / "livox_sdk2_stream"
    publisher.write_bytes(b"publisher")
    future_ns = time.time_ns() + 1_000_000_000
    os.utime(common_files[0], ns=(future_ns, future_ns))
    monkeypatch.setattr(acceptance, "ROOT", fake_root)

    provenance, blockers = acceptance._binary_source_provenance({"sensor_publisher": publisher})

    assert provenance["sensor_publisher"]["source_latest_mtime_ns"] == future_ns
    assert "native_binary_stale:sensor_publisher" in blockers


def _mapd_status(**overrides: object) -> dict:
    status = {
        "schema_version": "lingtu.maps.runtime.v1",
        "process": "mapd",
        "status": "ready",
        "ready": True,
        "running": True,
        "live": True,
        "accepted_observations": 4,
        "processed_observations": 3,
        "generation": 3,
        "dds_received": 4,
        "dds_decoded": 4,
        "dds_rejected": 0,
        "dds_write_attempts": 16,
        "dds_write_failures": 0,
        "dds_serialization_rejections": 0,
        "dds_scene_oversize_rejections": 0,
        "dds_unhealthy_writers": 0,
        "required_publications_ready": True,
        "current_generation_published": True,
        "state_published_generation": 3,
        "realtime_clouds_published_generation": 3,
        "map_layers_published_generation": 3,
        "scene_published_generation": 3,
        "capacity_limited": False,
        "voxel_capacity_rejections": 0,
        "accumulated_capacity_rejections": 0,
        "producer_boot_id": "must-not-leak-into-bounded-evidence",
    }
    status.update(overrides)
    return status


def test_manifest_keeps_mapd_scene_separate_from_navigation_safety_authority() -> None:
    manifest = json.loads(
        Path("config/acceptance/mujoco/navigation.json").read_text(encoding="utf-8")
    )
    contracts = manifest["contracts"]

    assert manifest["binaries"]["mapd"]["env"] == "LINGTU_MUJOCO_MAPD_BIN"
    assert "build/maps/mapd" in manifest["binaries"]["mapd"]["candidates"]
    assert "native maps (mapd)" in manifest["description"]
    assert contracts["mapd_input"] == "rt/slam/map_observation"
    assert "rt/maps/state" in contracts["mapd_outputs"]
    assert "rt/maps/scene" in contracts["mapd_outputs"]
    assert contracts["terrain_output"] == "rt/nav/traversability"
    assert contracts["navigation_traversability_authority"] == "rt/nav/traversability"
    assert "rt/nav/traversability" in contracts["navigation_inputs"]


def _nav_sample(
    *,
    phase: str,
    reason: str,
    output_vx: float,
    gate_ready: bool = True,
    gate_reason: str = "ready",
    command_count: int = 1,
) -> dict:
    return {
        "phase": phase,
        "wall_s": float(command_count),
        "nav": {
            "control_mode": "teleop_avoid",
            "input_gate": {
                "ready": gate_ready,
                "recovering": gate_reason == "recovering",
                "reason": gate_reason,
            },
            "teleop": {
                "seen": True,
                "fresh": True,
                "age_s": 0.01,
                "reason": reason,
                "request": {"vx": 0.18, "vy": 0.0, "wz": 0.0},
                "output": {"vx": output_vx, "vy": 0.0, "wz": 0.0},
            },
            "operator_motion": {
                "status": {
                    "observed": True,
                    "published": True,
                    "active_source_id": "acceptance-teleop",
                    "active_source_epoch": 1,
                    "has_active_authority": True,
                    "holding": False,
                    "has_active_sample": True,
                    "last_sample_sequence": command_count,
                    "admitted_sequence": command_count,
                    "final_output_sequence": command_count,
                }
            },
            "final_cmd_vel": {"vx": output_vx, "vy": 0.0, "wz": 0.0},
            "counters": {"teleop_cmd": command_count},
        },
    }


def _motion_posture_sample(
    *,
    z: float = 0.48,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    phase: str = "steady",
    t: float = 0.0,
    x: float = 0.0,
    y: float = 0.0,
    cmd_vx: float = 0.0,
    lidar_world: list[list[float]] | None = None,
) -> dict:
    cr = math.cos(roll_rad * 0.5)
    sr = math.sin(roll_rad * 0.5)
    cp = math.cos(pitch_rad * 0.5)
    sp = math.sin(pitch_rad * 0.5)
    # Quaternion for yaw=0 using MuJoCo qpos order qw, qx, qy, qz.
    quaternion = [cr * cp, sr * cp, cr * sp, -sr * sp]
    return {
        "phase": phase,
        "driving": True,
        "t": t,
        "qpos": [x, y, z, *quaternion],
        "cmd": [cmd_vx, 0.0, 0.0],
        "x": x,
        "y": y,
        "yaw": 0.0,
        "lidar_world": list(lidar_world or []),
    }


def _dynamic_scene_sample(wall_s: float, count: int) -> dict:
    return {
        "type": "scene",
        "wall_s": wall_s,
        "producer_boot_id": "mapd-boot",
        "reset_epoch": 1,
        "generation": int(wall_s * 10),
        "roi_counts": {
            "live": count,
            "voxel": count,
            "accumulated": count,
        },
    }


def test_native_stop_budget_exceeds_endpoint_confirmation_window() -> None:
    confirmation_ms = int(float(acceptance.FIELD_TELEOP_AVOID_PROFILE["stop_confirmation_timeout_s"]) * 1000)

    assert acceptance.NATIVE_STOP_CLIENT_TIMEOUT_MS > confirmation_ms
    assert acceptance.NATIVE_STOP_PROCESS_TIMEOUT_S > acceptance.NATIVE_STOP_CLIENT_TIMEOUT_MS / 1000.0
    assert acceptance.NATIVE_STOP_MARGIN_SIM_S > confirmation_ms / 1000.0
    assert acceptance._native_stop_arguments("cleanup") == ["stop", "cleanup", "--timeout-ms", "7000"]


def test_manifest_only_declares_runtime_tolerances_consumed_by_the_harness() -> None:
    manifest = json.loads(acceptance.DEFAULT_MANIFEST.read_text(encoding="utf-8"))

    assert set(manifest["runtime_tolerances"]) == {
        "sim_hardware_realtime_factor",
        "sim_hardware_catch_up_yield_steps",
        "input_future_tolerance_s",
        "sensor_publisher_write_mode",
        "sensor_publisher_async_max_bytes",
        "sensor_publisher_async_max_records",
        "sensor_publisher_async_max_batches",
        "sensor_publisher_async_oldest_s",
        "sensor_publisher_async_shutdown_s",
    }
    assert manifest["runtime_tolerances"]["sim_hardware_catch_up_yield_steps"] >= 40


def test_manifest_declares_windows_native_candidates_for_sensor_and_nav_bins() -> None:
    manifest = json.loads(acceptance.DEFAULT_MANIFEST.read_text(encoding="utf-8"))
    assert manifest["binaries"]["sensor_publisher"]["candidates"][0] == (
        "build/windows-native-dds-adapter/Release/lingtu_mujoco_sensor_publisher.exe"
    )
    assert manifest["binaries"]["driver_bridge"]["env"] == ("LINGTU_MUJOCO_DRIVER_BRIDGE_BIN")
    assert manifest["binaries"]["driver_bridge"]["candidates"][0] == (
        "build/windows-native-dds-adapter/Release/lingtu_mujoco_driver_bridge.exe"
    )
    assert "cmd_vel_tap" not in manifest["binaries"]
    assert manifest["binaries"]["navigation"]["candidates"][0] == (
        "build/nav-cpp/windows-x64-nav-endpoint/Release/navd.exe"
    )
    assert manifest["binaries"]["traversability"]["candidates"][0] == (
        "build/nav-cpp/windows-x64-nav-endpoint/Release/lingtu_traversability_dds.exe"
    )
    assert manifest["binaries"]["navigation_control"]["candidates"][0] == (
        "build/nav-cpp/windows-x64-nav-endpoint/Release/lingtu_nav_control.exe"
    )


def test_native_teleop_with_native_windows_exe_uses_popen_env_not_prefix(monkeypatch):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))

    command, env = _with_native_env(
        ["C:\\build\\Release\\lingtu_traversability_dds.exe", "--domain-id", "226"],
        LINGTU_EXPLORE_ROUTE="live",
    )

    assert command == ["C:\\build\\Release\\lingtu_traversability_dds.exe", "--domain-id", "226"]
    assert env == {"LINGTU_EXPLORE_ROUTE": "live"}


def test_native_teleop_wsl_command_keeps_env_wrapper_for_linux_child(monkeypatch):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))

    command, env = _with_native_env(
        ["C:\\Windows\\System32\\wsl.exe", "-e", "/home/sunrise/navd", "--domain-id", "226"],
        LINGTU_EXPLORE_ROUTE="live",
    )

    assert command == [
        "C:\\Windows\\System32\\wsl.exe",
        "-e",
        "env",
        "LINGTU_EXPLORE_ROUTE=live",
        "/home/sunrise/navd",
        "--domain-id",
        "226",
    ]
    assert env == {}


@pytest.mark.parametrize("state_provider", ["mujoco_navigation_fixture", "ltlio"])
def test_prepare_runtime_state_override_aligns_sensor_inputs_and_localization_scope(
    tmp_path: Path,
    monkeypatch,
    state_provider: str,
) -> None:
    from sim.scripts.mujoco import native_navigation_acceptance as native

    declared_scope = json.loads(acceptance.DEFAULT_MANIFEST.read_text(encoding="utf-8"))["acceptance_scope"]
    world = tmp_path / "scene.xml"
    world.write_text("<mujoco><worldbody/></mujoco>", encoding="utf-8")
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text("{}", encoding="utf-8")
    manifest = {
        "world": str(world),
        "product_contract": {
            "product": "teleop_avoid",
            "source": "config/system/products/teleop_avoid.yaml",
            "native_control_mode": "teleop_avoid",
            "slam_mode": "mapping",
            "requires_map": False,
        },
        "slam_runtime": {
            "provider": "ltlio" if state_provider == "mujoco_navigation_fixture" else "mujoco_navigation_fixture",
            "mode": "mapping",
        },
        "sensor_runtime": {
            "scan_time_profile": "physical_rolling" if state_provider == "mujoco_navigation_fixture" else "instantaneous",
            "publish_odom_prior": state_provider != "mujoco_navigation_fixture",
        },
        "asset_builder": {"kind": "scene_only"},
        "acceptance_scope": declared_scope,
        "binaries": {},
    }
    binaries = {
        name: tmp_path / name
        for name in (
            "sensor_publisher",
            "mapd",
            "traversability",
            "navigation",
            "navigation_control",
            "driver_bridge",
        )
    }
    paths = {
        "world": world,
        "sensor_runner": tmp_path / "sensor.py",
        "policy": tmp_path / "policy.onnx",
    }
    if state_provider == "ltlio":
        binaries["slam"] = tmp_path / "slamd"
    monkeypatch.setattr(native, "_load_manifest", lambda _path: dict(manifest))
    monkeypatch.setattr(
        native,
        "_preflight_map_free",
        lambda _manifest: (
            binaries,
            paths,
            [],
            {"map_contract": {"required": False}},
        ),
    )
    monkeypatch.setattr(
        acceptance,
        "_binary_source_provenance",
        lambda _binaries: ({}, []),
    )

    args = build_parser().parse_args(
        [
            "--manifest",
            str(manifest_path),
            "--state-provider",
            state_provider,
            "--artifact-dir",
            str(tmp_path / "artifacts"),
            "--preflight-only",
        ]
    )
    prepared = prepare_runtime(args)

    assert all(
        blocker not in prepared["blockers"]
        for blocker in ("native_binary_missing:mapd", "native_binary_missing:slam")
    )
    assert prepared["details"]["binaries"] == {key: str(path) for key, path in binaries.items()}
    assert prepared["details"]["state_provider"] == state_provider
    fixture = state_provider == "mujoco_navigation_fixture"
    assert prepared["details"]["localization_authority"] == ("mujoco_truth" if fixture else "slam_estimator")
    sensor_runtime = prepared["manifest"]["sensor_runtime"]
    assert sensor_runtime["scan_time_profile"] == ("instantaneous" if fixture else "physical_rolling")
    assert sensor_runtime["publish_odom_prior"] is fixture
    assert ("LTLIO state estimation" in prepared["details"]["acceptance_scope"].get("excluded_claims", [])) is fixture
    effective_scope = prepared["details"]["acceptance_scope"]
    if fixture:
        assert effective_scope["coverage"] == "component"
        assert effective_scope["claims"] == [
            "native local-navigation acceptance with MuJoCo truth localization and synthetic ground coverage"
        ]
        assert prepared["manifest"]["acceptance_scope"] == effective_scope
    else:
        assert effective_scope == declared_scope


def test_preflight_rejects_mixed_native_boot_clock_platforms(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    if os.name != "nt":
        pytest.skip("Windows/WSL split clock contract applies on Windows hosts")
    from sim.scripts.mujoco import native_navigation_acceptance as native

    binaries = {
        "sensor_publisher": tmp_path / "sensor_publisher.exe",
        "traversability": tmp_path / "traversability.exe",
        "navigation": tmp_path / "navd.exe",
        "navigation_control": tmp_path / "navigation_control.exe",
        "driver_bridge": tmp_path / "lingtu_mujoco_driver_bridge",
    }
    manifest = {
        "slam_runtime": {"provider": "mujoco_navigation_fixture", "mode": "mapping"},
    }
    monkeypatch.setattr(native, "_load_manifest", lambda _path: dict(manifest))
    monkeypatch.setattr(
        native,
        "_preflight_map_free",
        lambda _manifest: (binaries, {}, [], {}),
    )
    monkeypatch.setattr(
        acceptance,
        "_teleop_product_contract_evidence",
        lambda _manifest: {"blockers": []},
    )
    monkeypatch.setattr(
        acceptance,
        "_prepare_teleop_scene_asset",
        lambda _manifest, _artifact_dir: {"ok": True},
    )
    monkeypatch.setattr(
        acceptance,
        "_binary_source_provenance",
        lambda _binaries: ({}, []),
    )
    args = build_parser().parse_args(
        [
            "--artifact-dir",
            str(tmp_path / "artifacts"),
            "--state-provider",
            "mujoco_navigation_fixture",
            "--preflight-only",
        ]
    )

    prepared = prepare_runtime(args)

    assert prepared["ok"] is False
    assert "native_driver_clock_platform_mismatch" in prepared["blockers"]


def test_typed_operator_motion_cli_owns_fail_closed_lifecycle() -> None:
    cli_source = Path("src/kernels/nav/nav_rt/src/bin/lingtu_nav_control.rs").read_text(encoding="utf-8")
    client_source = Path("src/kernels/nav/nav_rt/src/client.rs").read_text(encoding="utf-8")
    start = client_source.index("pub fn send_operator_motion(")
    implementation = client_source[start:]

    assert '"operator-motion" | "teleop"' in cli_source
    assert "client.send_operator_motion(" in cli_source
    assert "topics::OPERATOR_MOTION_CONTROL" in implementation
    assert "topics::OPERATOR_MOTION_SAMPLE" in implementation
    assert "topics::OPERATOR_MOTION_ACK" in implementation
    assert "enums::OperatorMotionAction::CLAIM" in implementation
    assert "enums::OperatorMotionAction::RELEASE" in implementation
    assert "deadman: true" in implementation
    assert "sendTeleop" not in cli_source
    assert "sendTeleop" not in implementation


def test_native_cleanup_stop_blockers_make_product_source_fail_closed() -> None:
    blockers = acceptance._native_cleanup_stop_blockers(
        product_gate_eligible=True,
        stop_result={"returncode": 0, "accepted": False, "acked": False},
        post_stop_zero_output={"zero_output_observed": False},
    )

    assert blockers == [
        "native_cleanup_stop_ack_missing",
        "native_cleanup_post_stop_zero_unproven",
    ]
    assert (
        acceptance._native_cleanup_stop_blockers(
            product_gate_eligible=True,
            stop_result={"returncode": 0, "accepted": True, "acked": True},
            post_stop_zero_output={"zero_output_observed": True},
        )
        == []
    )


def test_policy_runtime_preflight_fails_before_launch_when_onnxruntime_is_missing(
    monkeypatch,
) -> None:
    real_find_spec = acceptance.importlib.util.find_spec

    def find_spec(name: str):
        if name == "onnxruntime":
            return None
        return real_find_spec(name)

    monkeypatch.setattr(acceptance.importlib.util, "find_spec", find_spec)

    evidence = acceptance._policy_runtime_evidence(required=True)

    assert evidence["ok"] is False
    assert evidence["modules"]["onnxruntime"] is False
    assert evidence["blockers"] == ["python_runtime_dependency_missing:onnxruntime"]


def test_scan_teleop_preflight_does_not_require_cmu_path_library(
    tmp_path: Path,
    monkeypatch,
) -> None:
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    from sim.scripts.mujoco import native_navigation_acceptance as native

    world = tmp_path / "scene.xml"
    world.write_text("<mujoco><worldbody/></mujoco>", encoding="utf-8")
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text("{}", encoding="utf-8")
    manifest = {
        "world": str(world),
        "product_contract": {
            "product": "teleop_avoid",
            "source": "config/system/products/teleop_avoid.yaml",
            "native_control_mode": "teleop_avoid",
            "slam_mode": "mapping",
            "requires_map": False,
        },
        "slam_runtime": {"provider": "ltlio", "mode": "mapping"},
        "navigation_runtime": {"local_planner": "scan"},
        "asset_builder": {"kind": "scene_only"},
        "binaries": {},
    }
    binaries = {
        name: tmp_path / name
        for name in (
            "sensor_publisher",
            "mapd",
            "traversability",
            "navigation",
            "navigation_control",
            "driver_bridge",
        )
    }
    paths = {
        "world": world,
        "sensor_runner": tmp_path / "sensor.py",
        "policy": tmp_path / "policy.onnx",
    }
    monkeypatch.setattr(native, "_load_manifest", lambda _path: dict(manifest))
    monkeypatch.setattr(
        native,
        "_preflight_map_free",
        lambda _manifest: (
            binaries,
            paths,
            ["native_binary_missing:autonomy_only_tool"],
            {"map_contract": {"required": False}},
        ),
    )
    monkeypatch.setattr(
        acceptance,
        "_binary_source_provenance",
        lambda _binaries: ({}, []),
    )

    args = build_parser().parse_args(
        [
            "--manifest",
            str(manifest_path),
            "--state-provider",
            "mujoco_navigation_fixture",
            "--artifact-dir",
            str(tmp_path / "artifacts"),
            "--preflight-only",
        ]
    )
    prepared = prepare_runtime(args)

    assert prepared["ok"] is True
    assert "path_library" not in prepared["paths"]
    assert prepared["details"]["out_of_scope_preflight_findings"] == ["native_binary_missing:autonomy_only_tool"]


def test_product_preflight_requires_native_mapd_binary(
    tmp_path: Path,
    monkeypatch,
) -> None:
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    from sim.scripts.mujoco import native_navigation_acceptance as native

    world = tmp_path / "scene.xml"
    world.write_text("<mujoco><worldbody/></mujoco>", encoding="utf-8")
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text("{}", encoding="utf-8")
    manifest = {
        "world": str(world),
        "product_contract": {
            "product": "teleop_avoid",
            "source": "config/system/products/teleop_avoid.yaml",
            "native_control_mode": "teleop_avoid",
            "slam_mode": "mapping",
            "requires_map": False,
        },
        "slam_runtime": {"provider": "ltlio", "mode": "mapping"},
        "navigation_runtime": {"local_planner": "scan"},
        "asset_builder": {"kind": "scene_only"},
        "binaries": {},
    }
    binaries = {
        name: tmp_path / name
        for name in (
            "sensor_publisher",
            "slam",
            "traversability",
            "navigation",
            "navigation_control",
            "driver_bridge",
        )
    }
    paths = {
        "world": world,
        "slam_config": tmp_path / "slam.yaml",
        "sensor_runner": tmp_path / "sensor.py",
        "policy": tmp_path / "policy.onnx",
    }
    monkeypatch.setattr(native, "_load_manifest", lambda _path: dict(manifest))
    monkeypatch.setattr(
        native,
        "_preflight_map_free",
        lambda _manifest: (
            binaries,
            paths,
            [],
            {"map_contract": {"required": False}},
        ),
    )
    monkeypatch.setattr(
        acceptance,
        "_binary_source_provenance",
        lambda _binaries: ({}, []),
    )

    args = build_parser().parse_args(
        [
            "--manifest",
            str(manifest_path),
            "--artifact-dir",
            str(tmp_path / "artifacts"),
            "--preflight-only",
        ]
    )
    prepared = prepare_runtime(args)

    assert prepared["ok"] is False
    assert prepared["blockers"] == ["native_binary_missing:mapd"]


def test_direct_script_contract_adds_repo_root_before_runtime_import(
    tmp_path: Path,
) -> None:
    script = (
        Path(__file__).resolve().parents[2]
        / "sim"
        / "scripts"
        / "mujoco"
        / "teleop_avoid_native_acceptance.py"
    )
    code = (
        "import importlib, runpy; "
        f"runpy.run_path({str(script)!r}, run_name='teleop_acceptance_import'); "
        "importlib.import_module('sim.scripts.mujoco.native_navigation_acceptance')"
    )

    completed = subprocess.run(
        [sys.executable, "-c", code],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=False,
    )

    assert completed.returncode == 0, completed.stderr


def test_native_sensor_start_yaw_and_report_tail_remain_in_run_scope() -> None:
    from sim.scripts.mujoco import native_dds_sensors as sensors

    args = sensors._build_parser().parse_args(["--start-yaw-deg", "-90"])
    run_source = inspect.getsource(sensors.run)

    assert args.start_yaw_deg == -90.0
    assert 'report["cmd_vel"] = driver_bridge_stats' in run_source
    assert run_source.rstrip().endswith("return report")


def test_manifest_names_driver_state_without_velocity_ack():
    manifest = json.loads(acceptance.DEFAULT_MANIFEST.read_text(encoding="utf-8"))
    assert manifest["contracts"]["driver_state"] == "rt/driver/control_state"
    assert "driver_ack" not in manifest["contracts"]
