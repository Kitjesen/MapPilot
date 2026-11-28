"""Real end-to-end verification of navd async PrewarmMap and cold vs prewarmed switch latency."""

from __future__ import annotations

import json
import os
import shutil
import struct
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

import pytest

from message.generated.enums import NavigationControlMode
from nav.adapters.native.commands import NativeNavigationClient
from runtime.msgs import NavigationCommandKind

ROOT = Path(__file__).resolve().parents[2]
BUILD_DIR = ROOT / "build" / "nav_endpoint"
NAVD_BIN = BUILD_DIR / ("navd.exe" if os.name == "nt" else "navd")
CLIENT_LIB = BUILD_DIR / (
    "lingtu_nav_client.dll" if os.name == "nt" else "liblingtu_nav_client.so"
)


def _write_synthetic_floor_pcd(path: Path, *, half_extent_m: float = 20.0, step_m: float = 0.2) -> int:
    """Write a binary XYZ PCD representing a multi-room floor with walls and pillars."""
    points: list[tuple[float, float, float]] = []
    n = int(round((2.0 * half_extent_m) / step_m)) + 1
    for ix in range(n):
        x = -half_extent_m + ix * step_m
        for iy in range(n):
            y = -half_extent_m + iy * step_m
            points.append((x, y, 0.0))
            if abs(x) >= half_extent_m - step_m * 0.5 or abs(y) >= half_extent_m - step_m * 0.5:
                for z in (0.4, 0.8, 1.2, 1.6):
                    points.append((x, y, z))
            elif (abs(x - 5.0) < 0.35 and -10.0 <= y <= 6.0) or (
                abs(x + 6.0) < 0.35 and -6.0 <= y <= 10.0
            ):
                for z in (0.4, 0.8, 1.2):
                    points.append((x, y, z))

    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {len(points)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\n"
        "DATA binary\n"
    ).encode("ascii")
    payload = bytearray(header)
    pack = struct.Struct("<3f").pack
    for pt in points:
        payload.extend(pack(*pt))
    path.write_bytes(payload)
    return len(points)


@pytest.mark.skipif(
    not (NAVD_BIN.is_file() and CLIENT_LIB.is_file()),
    reason="native nav_endpoint binaries not built in build/nav_endpoint",
)
def test_prewarm_map_builds_nav_cache_without_disrupting_mode_and_speeds_up_switch(
    tmp_path: Path,
) -> None:
    map_id = "prewarm_course"
    map_epoch = 3
    map_dir = tmp_path / map_id
    map_dir.mkdir()
    map_pcd = map_dir / "map.pcd"
    point_count = _write_synthetic_floor_pcd(map_pcd, half_extent_m=20.0, step_m=0.2)
    assert point_count > 40_000
    (map_dir / ".content_epoch").write_text(f"{map_epoch}\n", encoding="utf-8")

    domain_id = 190 + (os.getpid() % 30)
    status_file = tmp_path / "nav_status.json"
    nav_log = tmp_path / "navd.log"
    env = dict(os.environ)
    env["LINGTU_HOST_BOOT_ID"] = f"prewarm-test-{os.getpid()}"

    with ExitStack() as resources:
        if os.name == "nt":
            resources.enter_context(os.add_dll_directory(str(CLIENT_LIB.parent)))
        log_fp = resources.enter_context(nav_log.open("wb"))
        proc = subprocess.Popen(
            [
                str(NAVD_BIN),
                "--control-mode",
                "teleop_avoid",
                "--domain-id",
                str(domain_id),
                "--publish-cmd-vel",
                "true",
                "--status-file",
                str(status_file),
                "--estop-latch-file",
                str(tmp_path / "estop.json"),
            ],
            stdout=log_fp,
            stderr=subprocess.STDOUT,
            env=env,
        )
        client: NativeNavigationClient | None = None
        try:
            deadline = time.monotonic() + 10.0
            while not status_file.exists() and proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.05)
            assert status_file.exists(), nav_log.read_text(errors="replace")

            client = NativeNavigationClient(
                CLIENT_LIB,
                domain_id=domain_id,
                timeout_ms=5000,
                goal_timeout_ms=10000,
            )

            # 1. Invalid prewarm request fails cleanly.
            bad_receipt = client.prewarm_map(
                map_path=str(map_pcd),
                map_id=map_id,
                map_content_epoch=0,
                request_id="prewarm-invalid-epoch",
            )
            assert bad_receipt["accepted"] is False
            assert bad_receipt["kind"] == int(NavigationCommandKind.PREWARM_MAP)
            assert bad_receipt["reason"] == "invalid_map_identity"

            # 2. Valid prewarm queues asynchronously and ACKs immediately without changing mode.
            nav_cache_dir = map_dir / ".nav"
            assert not nav_cache_dir.exists()
            t_ack0 = time.perf_counter()
            receipt = client.prewarm_map(
                map_path=str(map_pcd),
                map_id=map_id,
                map_content_epoch=map_epoch,
                map_frame="map",
                reason="test_prewarm",
                request_id="prewarm-valid-1",
            )
            ack_ms = (time.perf_counter() - t_ack0) * 1000.0
            assert receipt["accepted"] is True, receipt
            assert receipt["kind"] == int(NavigationCommandKind.PREWARM_MAP)
            assert receipt["reason"] == "prewarm_queued"
            assert ack_ms < 2000.0

            # Active mode must remain teleop_avoid with no active map while prewarming.
            state = client._session.read_navigation_state()
            if state is not None:
                assert state["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)
                assert state["map_id"] == ""
            status_snapshot = json.loads(status_file.read_text(encoding="utf-8"))
            assert status_snapshot.get("control_mode") in {"teleop_avoid", None}

            # 3. Wait for background worker to create <map_dir>/.nav/profile-*.bin.
            cache_deadline = time.monotonic() + 30.0
            cache_files: list[Path] = []
            while time.monotonic() < cache_deadline:
                if nav_cache_dir.is_dir():
                    cache_files = list(nav_cache_dir.glob("profile-*.bin"))
                    if cache_files:
                        break
                time.sleep(0.05)
            assert cache_files, nav_log.read_text(errors="replace")

            # Wait briefly for navd prewarm completion log line to flush.
            log_deadline = time.monotonic() + 5.0
            while time.monotonic() < log_deadline:
                if "navd prewarm: completed" in nav_log.read_text(errors="replace"):
                    break
                time.sleep(0.05)
            assert "navd prewarm: completed" in nav_log.read_text(errors="replace")

            # Mode is still teleop_avoid after prewarm completes.
            state_after = client._session.read_navigation_state()
            if state_after is not None:
                assert state_after["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)
                assert state_after["map_id"] == ""

            # 4. Measure prewarmed ConfigureMode -> nav (AUTONOMY) latency.
            t_warm0 = time.perf_counter()
            warm_ack = client.configure_mode(
                control_mode=int(NavigationControlMode.AUTONOMY),
                teleop_local_planner=True,
                map_path=str(map_pcd),
                map_id=map_id,
                map_content_epoch=map_epoch,
                map_frame="map",
                mode_name="nav",
                reason="measure_warm",
                timeout_ms=30000,
                request_id="cfg-warm-1",
            )
            warm_ms = (time.perf_counter() - t_warm0) * 1000.0
            assert warm_ack["accepted"] is True, warm_ack
            assert "OctoPlanner3D restored prepared map:" in nav_log.read_text(errors="replace")

            # 5. Switch back to teleop_avoid, clear .nav/, and measure cold ConfigureMode -> nav latency.
            standby_ack = client.configure_mode(
                control_mode=int(NavigationControlMode.TELEOP_AVOID),
                teleop_local_planner=True,
                map_path="",
                map_id="",
                map_content_epoch=0,
                map_frame="map",
                mode_name="teleop_avoid",
                reason="reset_for_cold",
                timeout_ms=10000,
                request_id="cfg-standby-1",
            )
            assert standby_ack["accepted"] is True, standby_ack
            shutil.rmtree(nav_cache_dir)
            assert not nav_cache_dir.exists()

            t_cold0 = time.perf_counter()
            cold_ack = client.configure_mode(
                control_mode=int(NavigationControlMode.AUTONOMY),
                teleop_local_planner=True,
                map_path=str(map_pcd),
                map_id=map_id,
                map_content_epoch=map_epoch,
                map_frame="map",
                mode_name="nav",
                reason="measure_cold",
                timeout_ms=30000,
                request_id="cfg-cold-1",
            )
            cold_ms = (time.perf_counter() - t_cold0) * 1000.0
            assert cold_ack["accepted"] is True, cold_ack
            print(
                f"PREWARM_BENCH points={point_count} ack_ms={ack_ms:.1f} "
                f"warm_configure_ms={warm_ms:.1f} cold_configure_ms={cold_ms:.1f}"
            )
            assert warm_ms < cold_ms, (
                f"expected prewarmed ConfigureMode ({warm_ms:.1f} ms) < cold ({cold_ms:.1f} ms)"
            )
        finally:
            if client is not None:
                client.close()
            if proc.poll() is None:
                proc.terminate()
                try:
                    rc = proc.wait(timeout=10.0)
                except subprocess.TimeoutExpired as exc:
                    proc.kill()
                    proc.wait(timeout=5.0)
                    raise AssertionError("navd did not exit cleanly after SIGTERM") from exc
                assert rc == 0, f"navd exited with {rc}\n{nav_log.read_text(errors='replace')}"
