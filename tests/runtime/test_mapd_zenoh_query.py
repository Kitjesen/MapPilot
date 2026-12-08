"""Live Python <-> Zenoh Queryable/Get integration test for MapClient (rt/maps/query)."""

from __future__ import annotations

import json
import os
import struct
import subprocess
import time
from pathlib import Path

import pytest

from runtime.endpoints.mapd import MAPD_QUERY_ZENOH_KEY, MapClient
from transport.zenoh_client import ZenohBusUnavailableError, ZenohSession, load_zenoh_bus_lib

_ZENOH_UNAVAILABLE_REASON: str | None = None
try:
    load_zenoh_bus_lib()
except ZenohBusUnavailableError as exc:
    _ZENOH_UNAVAILABLE_REASON = str(exc)

pytestmark = pytest.mark.skipif(
    _ZENOH_UNAVAILABLE_REASON is not None,
    reason=_ZENOH_UNAVAILABLE_REASON or "",
)


def test_map_client_zenoh_queryable_roundtrip(tmp_path) -> None:
    domain = 188
    seen: list[dict] = []

    def handle(_key: str, raw: bytes) -> bytes:
        req = json.loads(raw.decode("utf-8")) if raw else {}
        seen.append(req)
        action = req.get("action")
        if action == "ping":
            resp = {"action": "ping", "success": True, "schema_version": "mapd.query.v2"}
        elif action == "list_maps":
            resp = {"action": "list_maps", "success": True, "maps": [{"map_id": "room903"}]}
        else:
            resp = {
                "action": str(action or "unknown"),
                "success": False,
                "reason_code": "map_not_found",
                "message": "map not found",
            }
        return json.dumps(resp, separators=(",", ":")).encode("utf-8")

    with ZenohSession(domain_id=domain) as server:
        with server.declare_queryable(MAPD_QUERY_ZENOH_KEY, handle):
            # Allow local seed-ring peer link handshake to settle.
            client = MapClient(transport="zenoh", domain_id=domain, timeout_s=2.0)
            time.sleep(0.1)

            assert client.ping() == {
                "action": "ping",
                "success": True,
                "schema_version": "mapd.query.v2",
            }
            assert client.service("list_maps") == {
                "action": "list_maps",
                "success": True,
                "maps": [{"map_id": "room903"}],
            }
            # Domain failure still returns the native JSON body rather than raising.
            assert client.service("delete_map", map_id="missing") == {
                "action": "delete_map",
                "success": False,
                "reason_code": "map_not_found",
                "message": "map not found",
            }

            # Auto mode with a missing Unix socket (Windows / remote host) routes cleanly to Zenoh.
            auto_client = MapClient(
                socket_path=tmp_path / "missing-mapd.sock",
                domain_id=domain,
                timeout_s=2.0,
            )
            assert auto_client.service("list_maps")["maps"] == [{"map_id": "room903"}]

    assert [req["action"] for req in seen] == ["ping", "list_maps", "delete_map", "list_maps"]


def _find_rust_mapd_bin() -> Path | None:
    root = Path(__file__).resolve().parents[2]
    suffix = ".exe" if os.name == "nt" else ""
    for profile in ("debug", "release"):
        candidate = root / "build" / "cargo-target" / profile / f"mapd{suffix}"
        if candidate.is_file():
            return candidate
    return None


def _write_binary_pcd(path: Path, points: list[tuple[float, float, float]]) -> None:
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
    payload = b"".join(struct.pack("<fff", x, y, z) for x, y, z in points)
    path.write_bytes(header + payload)


def test_map_client_live_rust_mapd_binary(tmp_path: Path) -> None:
    mapd_bin = _find_rust_mapd_bin()
    if mapd_bin is None:
        pytest.skip("pure-Rust mapd binary not built")

    domain = 189
    map_root = tmp_path / "maps"
    map_dir = map_root / "lab_floor"
    map_dir.mkdir(parents=True)
    _write_binary_pcd(map_dir / "map.pcd", [(1.0, 2.0, 0.0), (3.0, 4.0, 0.5)])
    (map_dir / ".content_epoch").write_text("101\n", encoding="utf-8")
    (map_dir / "metadata.json").write_text(
        json.dumps(
            {
                "frame_id": "map",
                "data_source": "pytest",
                "source_profile": "unit",
                "artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "map"}},
            }
        ),
        encoding="utf-8",
    )
    stop_file = tmp_path / "mapd.stop"
    status_file = tmp_path / "mapd.status.json"

    proc = subprocess.Popen(
        [
            str(mapd_bin),
            "--domain-id",
            str(domain),
            "--map-root",
            str(map_root),
            "--status-file",
            str(status_file),
            "--stop-file",
            str(stop_file),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    try:
        # Wait for mapd to bind its Zenoh Queryable before opening the client session.
        ready_dl = time.monotonic() + 6.0
        while time.monotonic() < ready_dl:
            if status_file.is_file() and status_file.stat().st_size > 10:
                break
            time.sleep(0.05)
        assert status_file.is_file(), "mapd did not write readiness status file"

        client = MapClient(transport="zenoh", domain_id=domain, timeout_s=2.0)
        deadline = time.monotonic() + 6.0
        pong = None
        while time.monotonic() < deadline:
            try:
                pong = client.ping()
                break
            except Exception:
                time.sleep(0.1)
        assert pong == {"action": "ping", "success": True, "schema_version": "mapd.query.v2"}

        listed = client.service("list_maps")
        assert listed["success"] is True
        assert [m["name"] for m in listed["maps"]] == ["lab_floor"]

        pts = client.service("get_map_points", map_id="lab_floor", max_points=50)
        assert pts["success"] is True
        assert pts["returned"] == 2

        ops = client.service("list_operations")
        assert ops["success"] is True
        assert ops["operations"] == []

        surf = client.service("get_surface_map", map_id="lab_floor")
        assert surf["success"] is True
        assert surf["schema"] == "lingtu.surface_map.v1"

        nogo_set = client.service(
            "set_no_go_region",
            map_id="lab_floor",
            region_id="zone_a",
            min_x=0.0,
            min_y=0.0,
            min_z=-0.5,
            max_x=1.0,
            max_y=1.0,
            max_z=1.5,
            region_label="Zone A",
            region_kind="no_go",
        )
        assert nogo_set["success"] is True
        nogo_list = client.service("get_no_go_regions", map_id="lab_floor")
        assert len(nogo_list["regions"]) == 1
        assert client.service(
            "delete_no_go_region", map_id="lab_floor", region_id="zone_a"
        )["success"] is True

        activated = client.service(
            "activate_map", operation="stage", map_id="lab_floor", caller="pytest"
        )
        assert activated["accepted"] is True
        assert activated["active"]["map_id"] == "lab_floor"

        active = client.service("get_active_map")
        assert active["success"] is True
        assert active["active"] == "lab_floor"

        cleared = client.service("activate_map", operation="clear", caller="pytest")
        assert cleared["accepted"] is True
        assert cleared["active"]["present"] is False
    finally:
        stop_file.write_text("stop\n", encoding="utf-8")
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)
        finally:
            if proc.stderr is not None:
                proc.stderr.close()
