"""Tests for Gateway map 3D scene asset endpoints (scene-assets, scene.glb, scene.splat, build-structure)."""

from __future__ import annotations

import struct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from fastapi import FastAPI
from fastapi.testclient import TestClient

from gateway.maps.routes import register_map_routes


def _make_client(monkeypatch, map_root: Path) -> TestClient:
    monkeypatch.setattr("gateway.maps.routes.nav_map_root", lambda: map_root)
    app = FastAPI()
    gw = SimpleNamespace(_cloud_viewer=SimpleNamespace(scene_identity=lambda: {}))
    register_map_routes(app, gw)
    return TestClient(app)


def _write_sample_pcd(path: Path) -> None:
    gx, gy = np.meshgrid(np.linspace(0.0, 3.0, 20), np.linspace(0.0, 2.0, 15))
    floor = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])
    wx, wz = np.meshgrid(np.linspace(0.0, 3.0, 25), np.linspace(0.2, 1.8, 12))
    wall = np.column_stack([wx.ravel(), np.zeros(wx.size), wz.ravel()])
    pts = np.concatenate([floor, wall], axis=0).astype("<f4")
    header = (
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n"
    ).encode("ascii")
    path.write_bytes(header + pts.tobytes())


def test_scene_assets_missing_and_invalid_map(monkeypatch, tmp_path: Path):
    client = _make_client(monkeypatch, tmp_path)

    r_missing = client.get("/api/v1/maps/no_such_map/scene-assets")
    assert r_missing.status_code == 404

    r_bad = client.get("/api/v1/maps/bad!name/scene-assets")
    assert r_bad.status_code == 400


def test_scene_assets_describe_stream_and_build(monkeypatch, tmp_path: Path):
    map_dir = tmp_path / "office_a"
    map_dir.mkdir()
    _write_sample_pcd(map_dir / "map.pcd")
    # Write one valid 32-byte splat record.
    splat_bytes = struct.pack("<6f4B4B", 1.0, 0.5, -2.0, 0.1, 0.1, 0.1, 200, 150, 100, 240, 255, 128, 128, 128)
    (map_dir / "scene.splat").write_bytes(splat_bytes)

    client = _make_client(monkeypatch, tmp_path)

    # Initial state: splat + pcd exist, mesh not built yet.
    resp = client.get("/api/v1/maps/office_a/scene-assets")
    assert resp.status_code == 200
    data = resp.json()
    assert data["ok"] is True
    assert data["has_pcd"] is True
    assert data["has_splat"] is True
    assert data["has_mesh"] is False
    assert data["mesh_url"] is None
    assert data["splat_url"].startswith("/api/v1/maps/office_a/scene.splat?v=")

    # Missing scene.glb returns 404.
    assert client.get("/api/v1/maps/office_a/scene.glb").status_code == 404

    # Stream scene.splat with immutable versioned cache header.
    splat_resp = client.get(data["splat_url"])
    assert splat_resp.status_code == 200
    assert splat_resp.headers["content-type"] == "application/octet-stream"
    assert "immutable" in splat_resp.headers["cache-control"]
    assert splat_resp.content == splat_bytes

    # Trigger CPU structural build from map.pcd.
    build_resp = client.post("/api/v1/maps/office_a/scene/build-structure")
    assert build_resp.status_code == 200
    built = build_resp.json()
    assert built["has_mesh"] is True
    assert built["mesh_size_bytes"] > 100
    assert built["manifest"]["mesh"]["file"] == "scene.glb"

    # Stream freshly built scene.glb.
    glb_resp = client.get(built["mesh_url"])
    assert glb_resp.status_code == 200
    assert glb_resp.headers["content-type"] == "model/gltf-binary"
    assert glb_resp.content[:4] == b"glTF"
