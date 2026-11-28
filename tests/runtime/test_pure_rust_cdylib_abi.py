"""End-to-end verification of pure-Rust cdylib drop-ins for Python ctypes adapters:
- `NativeInspectionStore` <-> pure-Rust `lingtu_inspection_core_rs` (ABI v2)
- `NativeInspectionEvidenceBridge` <-> pure-Rust `lingtu_nav_rt` (ABI v2)
- `NativeNavigationClient` / `NativeCommandSession` <-> pure-Rust `lingtu_nav_rt` (ABI v15)
  talking live over Zenoh to pure-Rust `navd` + `lingtu_motion_mock_dds`
- `MapClient.open_artifact()` over Zenoh Queryable (zero `mapd.sock`) against pure-Rust `mapd`
"""

from __future__ import annotations

import json
import os
import platform
import subprocess
import time
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
CARGO_TARGET = REPO_ROOT / "build" / "cargo-target"


def _find_artifact(stem: str, *, is_bin: bool) -> Path | None:
    is_win = platform.system() == "Windows"
    is_mac = platform.system() == "Darwin"
    if is_bin:
        names = [f"{stem}.exe"] if is_win else [stem]
    else:
        names = [f"{stem}.dll"] if is_win else [f"lib{stem}.dylib"] if is_mac else [f"lib{stem}.so"]
    for profile in ("debug", "release"):
        for name in names:
            cand = CARGO_TARGET / profile / name
            if cand.is_file():
                return cand
    return None


def _wait_file(path: Path, timeout_s: float = 6.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if path.is_file() and path.stat().st_size > 10:
            return True
        time.sleep(0.05)
    return False


def _stop_proc(proc: subprocess.Popen[bytes], stop_file: Path) -> None:
    try:
        stop_file.write_text("stop", encoding="utf-8")
        proc.wait(timeout=4.0)
    except Exception:
        proc.kill()
        proc.wait(timeout=3.0)


def test_pure_rust_inspection_store_abi_v2(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    lib_path = _find_artifact("lingtu_inspection_core_rs", is_bin=False)
    if lib_path is None:
        pytest.skip("lingtu_inspection_core_rs cdylib not built")

    monkeypatch.setenv("LINGTU_INSPECTION_LIBRARY", str(lib_path))
    from nav.adapters.native.inspection_store import NativeInspectionStore

    with NativeInspectionStore(tmp_path / "insp_data") as store:
        saved = store.put(
            {
                "id": "route_a",
                "name": "Patrol A",
                "map_id": "site1",
                "map_content_epoch": 1,
                "revision": 1,
                "loop_count": 1,
                "failure_policy": "stop",
                "max_retries": 0,
                "loop_interval_s": 0.0,
                "points": [
                    {
                        "id": "p1",
                        "x": 1.0,
                        "y": 2.0,
                        "z": 0.0,
                        "yaw": 0.5,
                        "position_tolerance_m": 0.35,
                        "yaw_tolerance_rad": 0.35,
                        "dwell_s": 0.0,
                        "action": "",
                        "enabled": True,
                    }
                ],
            }
        )
        assert saved["id"] == "route_a"
        assert saved["map_id"] == "site1"
        assert len(saved["points"]) == 1

        listed = store.list("site1")
        assert len(listed["routes"]) == 1
        assert listed["routes"][0]["id"] == "route_a"

        status = store.status()
        assert isinstance(status, dict)

        store.delete("site1", "route_a")
        listed_after = store.list("site1")
        assert listed_after["routes"] == []


def test_pure_rust_evidence_bridge_abi_v2(monkeypatch: pytest.MonkeyPatch) -> None:
    lib_path = _find_artifact("lingtu_nav_rt", is_bin=False)
    if lib_path is None:
        pytest.skip("lingtu_nav_rt cdylib not built")

    monkeypatch.setenv("LINGTU_INSPECTION_EVIDENCE_BRIDGE_LIBRARY", str(lib_path))
    from perception.inspection.native_bridge import NativeInspectionEvidenceBridge

    with NativeInspectionEvidenceBridge(domain_id=221) as bridge:
        assert bridge.take_request() is None
        bridge.write_result(
            request_id="ev-req-1",
            persisted=True,
            reason="ok",
            analysis_verdict="normal",
            result_at_s=time.time(),
        )


def test_pure_rust_nav_client_abi_v15_live_with_navd(tmp_path: Path) -> None:
    lib_path = _find_artifact("lingtu_nav_rt", is_bin=False)
    navd_bin = _find_artifact("navd", is_bin=True)
    mock_bin = _find_artifact("lingtu_motion_mock_dds", is_bin=True)
    if not (lib_path and navd_bin and mock_bin):
        pytest.skip("pure-Rust nav_rt binaries/cdylib not built")

    from nav.adapters.native.abi import NativeCommandSession
    from nav.adapters.native.commands import NativeNavigationClient
    from nav.adapters.native.operator_motion import NativeOperatorMotionClient

    domain = 222
    mock_status = tmp_path / "mock.json"
    mock_stop = tmp_path / "mock.stop"
    navd_status = tmp_path / "navd.json"
    navd_stop = tmp_path / "navd.stop"

    mock_proc = subprocess.Popen(
        [
            str(mock_bin),
            "--domain-id",
            str(domain),
            "--publish-hz",
            "30",
            "--status-file",
            str(mock_status),
            "--stop-file",
            str(mock_stop),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    navd_proc: subprocess.Popen[bytes] | None = None
    try:
        assert _wait_file(mock_status), "mock did not start"
        navd_proc = subprocess.Popen(
            [
                str(navd_bin),
                "--domain-id",
                str(domain),
                "--control-mode",
                "teleop_avoid",
                "--tick-hz",
                "30",
                "--max-speed-mps",
                "1.0",
                "--max-accel-mps2",
                "2.5",
                "--goal-reached-m",
                "0.25",
                "--status-file",
                str(navd_status),
                "--stop-file",
                str(navd_stop),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        assert _wait_file(navd_status), "navd did not start"

        session = NativeCommandSession(lib_path, domain_id=domain, timeout_ms=4000, goal_timeout_ms=5000)
        try:
            nav = NativeNavigationClient._from_session(session)
            op = NativeOperatorMotionClient._from_session(session)

            # Wait for navd to receive mock odometry.
            dl = time.monotonic() + 4.0
            while time.monotonic() < dl:
                data = json.loads(navd_status.read_text(encoding="utf-8"))
                if data.get("has_pose"):
                    break
                time.sleep(0.05)

            # 1. Operator motion claim + sample + release over ABI v15.
            claim = op.claim("py_pad", 1, 1, lease_ttl_ms=2000, request_id="py-claim-1")
            assert claim.accepted is True
            op.sample(
                "py_pad",
                1,
                2,
                0.4,
                0.0,
                0.0,
                deadman=True,
                manual_mode=False,
                freshness_budget_ms=500,
                request_id="py-s-1",
            )
            rel = op.release("py_pad", 1, 3, reason="done", request_id="py-rel-1")
            assert rel.accepted is True

            # 2. Switch mode to autonomy & preview plan.
            mode_ack = session.configure_navigation_mode(
                control_mode=1,
                teleop_local_planner=False,
                request_id="py-mode-1",
                reason="test_autonomy",
                timeout_ms=4000,
            )
            assert mode_ack["accepted"] is True

            plan = nav.preview_plan(1.2, 0.0, 0.0)
            assert plan["feasible"] is True
            assert len(plan["path"]) >= 2

            # 3. Start navigation task & verify goal reached + state snapshot.
            receipt = nav.start_task(1.2, 0.0, 0.0, 0.0, task_id="py_task_1", request_id="py_req_1")
            assert receipt.accepted is True

            reached = False
            dl = time.monotonic() + 8.0
            while time.monotonic() < dl:
                st = session.get_navigation_task_status("py_task_1")
                if st and st["state"] == 4:
                    reached = True
                    break
                time.sleep(0.05)
            assert reached, "navd did not report REACHED to Python NativeCommandSession"

            nav_state = session.read_navigation_state()
            assert nav_state is not None
            assert nav_state["control_mode"] == 1

            # 4. ESTOP + clear ESTOP via ABI v15.
            nav.estop(request_id="py-estop-1", reason="test")
            nav.clear_estop(request_id="py-clear-1", reason="test")
        finally:
            session.close()
    finally:
        if navd_proc is not None:
            _stop_proc(navd_proc, navd_stop)
        _stop_proc(mock_proc, mock_stop)


def test_pure_rust_mapd_zenoh_open_artifact_without_uds(tmp_path: Path) -> None:
    mapd_bin = _find_artifact("mapd", is_bin=True)
    if mapd_bin is None:
        pytest.skip("pure-Rust mapd binary not built")

    from runtime.endpoints.mapd import MapClient

    domain = 223
    maps_root = tmp_path / "maps"
    map_dir = maps_root / "demo_site"
    map_dir.mkdir(parents=True)
    pcd_bytes = b"# .PCD v0.7\nVERSION 0.7\nPOINTS 0\nDATA ascii\n"
    (map_dir / "map.pcd").write_bytes(pcd_bytes)
    (map_dir / "metadata.json").write_text(
        json.dumps({"map_id": "demo_site", "content_epoch": 1, "frame_id": "map"}),
        encoding="utf-8",
    )

    status_file = tmp_path / "mapd_status.json"
    stop_file = tmp_path / "mapd.stop"
    proc = subprocess.Popen(
        [
            str(mapd_bin),
            "--domain-id",
            str(domain),
            "--map-root",
            str(maps_root),
            "--status-file",
            str(status_file),
            "--stop-file",
            str(stop_file),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    try:
        assert _wait_file(status_file), "mapd did not start"
        # Pass an explicit nonexistent mapd.sock path (like mode_controller does)
        # to verify MapClient seamlessly uses Zenoh Queryable with zero UDS socket!
        client = MapClient(
            socket_path=tmp_path / "nonexistent-mapd.sock",
            timeout_s=3.0,
            domain_id=domain,
        )
        ping = client.ping()
        assert ping["success"] is True

        with client.open_artifact("demo_site", "pcd") as handle:
            assert handle.filename == "map.pcd"
            assert handle.size_bytes == len(pcd_bytes)
            assert b"".join(handle.iter_bytes()) == pcd_bytes

        # SaveCoordinator stores captured sources under .save_jobs/<job_id>/capture/map.pcd.
        job_dir = maps_root / ".save_jobs" / "save-job-42" / "capture"
        job_dir.mkdir(parents=True)
        (job_dir / "map.pcd").write_bytes(pcd_bytes)
        with client.open_save_source("save-job-42") as handle:
            assert handle.filename == "map.pcd"
            assert handle.size_bytes == len(pcd_bytes)
    finally:
        _stop_proc(proc, stop_file)


def test_pure_rust_readiness_contracts_and_mode_safety(tmp_path: Path) -> None:
    """Verify systemd CLI parity, sim/readiness.py schemas, and navd mode/stop safety."""
    lib_path = _find_artifact("lingtu_nav_rt", is_bin=False)
    navd_bin = _find_artifact("navd", is_bin=True)
    mock_bin = _find_artifact("lingtu_motion_mock_dds", is_bin=True)
    mapd_bin = _find_artifact("mapd", is_bin=True)
    trav_bin = _find_artifact("lingtu_traversability_dds", is_bin=True)
    exp_bin = _find_artifact("lingtu_explore_dds", is_bin=True)
    if not all((lib_path, navd_bin, mock_bin, mapd_bin, trav_bin, exp_bin)):
        pytest.skip("pure-Rust binaries not built")

    from lingtu.sim.readiness import (
        SimReadinessPending,
        load_typed_readiness,
        readiness_expectation_for_process,
    )
    from nav.adapters.native.abi import NativeCommandSession
    from nav.adapters.native.commands import NativeNavigationClient
    from nav.adapters.native.operator_motion import NativeOperatorMotionClient

    domain = 224
    session_root = tmp_path / "sim_session"
    session_root.mkdir()
    started_ns = time.time_ns() - 1_000_000_000
    product = "nav"
    product_session_id = "sess-audit-1"

    base_env = {
        **os.environ,
        "LINGTU_DDS_DOMAIN_ID": str(domain),
        "LINGTU_PRODUCT": product,
        "LINGTU_PRODUCT_SESSION_ID": product_session_id,
        "LINGTU_SESSION_ROOT": str(session_root),
    }

    mock_stop = tmp_path / "mock.stop"
    mock_status = tmp_path / "mock.json"
    navd_stop = tmp_path / "navd.stop"
    mapd_stop = tmp_path / "mapd.stop"
    trav_stop = tmp_path / "trav.stop"
    exp_stop = tmp_path / "exp.stop"
    maps_root = tmp_path / "maps"
    maps_root.mkdir()

    procs: list[tuple[subprocess.Popen[bytes], Path]] = []
    try:
        # 1. Start mock + navd (with LINGTU_SESSION_ROOT, no --status-file, matching sim.yaml).
        mock_p = subprocess.Popen(
            [str(mock_bin), "--domain-id", str(domain), "--publish-hz", "30",
             "--status-file", str(mock_status), "--stop-file", str(mock_stop)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        procs.append((mock_p, mock_stop))
        assert _wait_file(mock_status)

        navd_env = {
            **base_env,
            "LINGTU_NAV_STOP_FILE": str(navd_stop),
            "LINGTU_NAV_VEHICLE_LENGTH_M": "0.70",
            "LINGTU_NAV_VEHICLE_WIDTH_M": "0.42",
            "LINGTU_NAV_SENSOR_OFFSET_X_M": "0.22",
            "LINGTU_NAV_SENSOR_OFFSET_Y_M": "0.0",
            "LINGTU_NAV_SENSOR_OFFSET_Z_M": "0.35",
            "LINGTU_NAV_ODOM_MAX_AGE_S": "0.60",
            "LINGTU_NAV_CLOUD_MAX_AGE_S": "0.60",
        }
        navd_p = subprocess.Popen(
            [str(navd_bin), "--domain-id", str(domain), "--status-s", "0.1"],
            env=navd_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        procs.append((navd_p, navd_stop))
        nav_status_path = session_root / "nav.status.json"
        assert _wait_file(nav_status_path), "navd did not honor LINGTU_SESSION_ROOT/nav.status.json"

        # Wait until navd passes sim/readiness.py _validate_nav_status cleanly!
        nav_exp = readiness_expectation_for_process("nav_runtime", "nav.status.json")
        assert nav_exp is not None
        ready_summary = None
        dl = time.monotonic() + 5.0
        while time.monotonic() < dl:
            try:
                ready_summary = load_typed_readiness(
                    nav_status_path,
                    expectation=nav_exp,
                    product_session_id=product_session_id,
                    product=product,
                    process="nav_runtime",
                    started_wall_ns=started_ns,
                    expected_control_mode="teleop_avoid",
                )
                break
            except SimReadinessPending:
                time.sleep(0.05)
        assert ready_summary is not None and ready_summary["ready"] is True

        # Verify mode_controller safety invariants on live navd:
        # (a) STOP clears active teleop operator authority
        # (b) RESUME_AUTONOMY after CONFIGURE_MODE(teleop_avoid) does NOT hijack back to AUTONOMY
        # (c) CONFIGURE_MODE with empty map_path clears stale map_path/map_id
        session = NativeCommandSession(lib_path, domain_id=domain, timeout_ms=4000, goal_timeout_ms=5000)
        try:
            nav = NativeNavigationClient._from_session(session)
            op = NativeOperatorMotionClient._from_session(session)

            claim = op.claim("pad_safe", 1, 1, lease_ttl_ms=4000, request_id="c-safe-1")
            assert claim.accepted is True
            nav.stop(reason="safety_stop_check", request_id="stop-safe-1")
            time.sleep(0.15)
            op_st = session.read_operator_motion_status(max_age_ms=2000)
            assert op_st is not None and op_st["has_active_authority"] is False

            # Set a map in nav mode, then switch to teleop_avoid with empty map_path,
            # then call resume_autonomy_with_receipt (exact mode_controller sequence).
            ack1 = session.configure_navigation_mode(
                control_mode=1,
                teleop_local_planner=True,
                map_path=str(tmp_path / "fake.pcd"),
                map_id="site_old",
                map_content_epoch=7,
                map_frame="map",
                mode_name="nav",
                request_id="cfg-nav-1",
                reason="enter_nav",
                timeout_ms=4000,
            )
            assert ack1["accepted"] is True

            ack2 = session.configure_navigation_mode(
                control_mode=3,  # TELEOP_AVOID
                teleop_local_planner=True,
                map_path="",
                map_id="",
                map_content_epoch=0,
                map_frame="map",
                mode_name="teleop_avoid",
                request_id="cfg-ta-1",
                reason="enter_teleop_avoid",
                timeout_ms=4000,
            )
            assert ack2["accepted"] is True

            res_ack = nav.resume_autonomy_with_receipt(reason="mode_switch:teleop_avoid", request_id="res-ta-1")
            assert res_ack["accepted"] is True

            time.sleep(0.2)
            st = session.read_navigation_state()
            assert st is not None
            assert st["control_mode"] == 3, f"RESUME_AUTONOMY must not override TELEOP_AVOID, got {st['control_mode']}"
            assert st["map_id"] == "", f"stale map_id leaked after mode switch: {st['map_id']!r}"
            nav_json = json.loads(nav_status_path.read_text(encoding="utf-8"))
            assert nav_json["map_path"] == ""
        finally:
            session.close()

        # 2. mapd: systemd --query-socket flag + LINGTU_SESSION_ROOT/mapd.status.json + readiness schema.
        mapd_p = subprocess.Popen(
            [str(mapd_bin), "--domain-id", str(domain), "--map-root", str(maps_root),
             "--query-socket", str(tmp_path / "mapd.sock"), "--stop-file", str(mapd_stop)],
            env=base_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        procs.append((mapd_p, mapd_stop))
        mapd_status_path = session_root / "mapd.status.json"
        assert _wait_file(mapd_status_path), "mapd did not honor LINGTU_SESSION_ROOT/mapd.status.json"
        mapd_exp = readiness_expectation_for_process("map_runtime", "mapd.status.json")
        assert mapd_exp is not None
        # No SLAM observation yet -> must cleanly raise SimReadinessPending (NOT SimReadinessError!).
        with pytest.raises(SimReadinessPending):
            load_typed_readiness(
                mapd_status_path,
                expectation=mapd_exp,
                product_session_id=product_session_id,
                product=product,
                process="map_runtime",
                started_wall_ns=started_ns,
            )

        # 3. lingtu_traversability_dds: exact lt-terrain.service CLI flags + LINGTU_SESSION_ROOT schema.
        trav_p = subprocess.Popen(
            [
                str(trav_bin),
                "--domain-id", str(domain),
                "--publish-hz", "10", "--slow-hz", "4", "--tick-hz", "40",
                "--cloud-pose-max-gap-s", "0.25", "--resolution", "0.20", "--radius", "6.0",
                "--max-points", "12000", "--robot-radius", "0.35",
                "--observed-free-ttl-s", "0.60", "--observed-free-inflation-radius-m", "0.75",
                "--terrain-soft-height-m", "0.14", "--terrain-hard-height-m", "0.25",
                "--terrain-soft-slope-deg", "20", "--terrain-hard-slope-deg", "35",
                "--sensor-offset-x-m", "0.2", "--sensor-offset-y-m", "0.0", "--sensor-offset-z-m", "0.35",
                "--terrain-decay-s", "2.0", "--terrain-min-block-points", "5",
                "--terrain-cache-max-points", "50000", "--terrain-clear-dy-obs", "true",
                "--terrain-min-dy-obs-dis", "0.3", "--terrain-min-dy-obs-angle", "0.0",
                "--terrain-min-dy-obs-rel-z", "-0.5", "--terrain-abs-dy-obs-rel-z-thre", "0.2",
                "--terrain-min-dy-obs-vfov", "-16", "--terrain-max-dy-obs-vfov", "16",
                "--terrain-min-dy-obs-point-num", "1", "--terrain-no-data-obstacle", "false",
                "--terrain-no-data-block-skip-num", "0",
                "--dynamic-clear", "true", "--dynamic-clear-voxel-size", "0.20",
                "--dynamic-clear-weak-ttl-s", "0.8", "--dynamic-clear-static-ttl-s", "3.0",
                "--dynamic-clear-static-min-hits", "3", "--dynamic-clear-static-min-frames", "2",
                "--dynamic-clear-raycast", "true", "--dynamic-clear-raycast-min-frames", "2",
                "--dynamic-clear-raycast-max-range", "6.0",
                "--stop-file", str(trav_stop),
            ],
            env=base_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        procs.append((trav_p, trav_stop))
        trav_status_path = session_root / "traversability.status.json"
        assert _wait_file(trav_status_path), "traversability did not start with lt-terrain.service flags"
        trav_exp = readiness_expectation_for_process("traversability_runtime", "traversability.status.json")
        assert trav_exp is not None
        with pytest.raises(SimReadinessPending):
            load_typed_readiness(
                trav_status_path,
                expectation=trav_exp,
                product_session_id=product_session_id,
                product=product,
                process="traversability_runtime",
                started_wall_ns=started_ns,
            )

        # 4. lingtu_explore_dds: run_explore_dds.sh `--domain` flag + explore.status.json v2 schema.
        exp_p = subprocess.Popen(
            [str(exp_bin), "--domain", str(domain), "--stop-file", str(exp_stop)],
            env=base_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        procs.append((exp_p, exp_stop))
        exp_status_path = session_root / "explore.status.json"
        assert _wait_file(exp_status_path), "explore did not start with --domain flag"
        exp_exp = readiness_expectation_for_process("explore_runtime", "explore.status.json")
        assert exp_exp is not None
        with pytest.raises(SimReadinessPending):
            load_typed_readiness(
                exp_status_path,
                expectation=exp_exp,
                product_session_id=product_session_id,
                product=product,
                process="explore_runtime",
                started_wall_ns=started_ns,
                expected_explore_route="live",
            )
    finally:
        for proc, stop_file in reversed(procs):
            _stop_proc(proc, stop_file)
