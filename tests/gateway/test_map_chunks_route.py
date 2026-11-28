"""Unit tests for the spatial chunk streaming reader backing GET /api/v1/maps/{name}/chunks."""

from __future__ import annotations

import struct
from pathlib import Path

import pytest

from gateway.maps import routes as map_routes


def _write_fake_chunks(map_dir: Path) -> None:
    chunks_dir = map_dir / ".chunks"
    chunks_dir.mkdir(parents=True, exist_ok=True)
    header_struct = struct.Struct("<8sIIQqQ7fI")
    tile_struct = struct.Struct("<iiII")
    point_struct = struct.Struct("<4f")

    tile_a_pts = [(float(i) * 0.5, 0.0, 0.2, 10.0) for i in range(20)]  # near (0, 0)
    tile_b_pts = [(100.0 + float(i) * 0.5, 100.0, 0.2, 20.0) for i in range(20)]  # near (100, 100)

    (chunks_dir / "c_0_0.bin").write_bytes(b"".join(point_struct.pack(*p) for p in tile_a_pts))
    (chunks_dir / "c_5_5.bin").write_bytes(b"".join(point_struct.pack(*p) for p in tile_b_pts))

    manifest = bytearray()
    manifest.extend(
        header_struct.pack(
            b"LTCHNK01",
            1,
            2,
            1024,
            123456789,
            len(tile_a_pts) + len(tile_b_pts),
            20.0,
            0.0,
            0.0,
            0.2,
            110.0,
            100.0,
            0.2,
            0,
        )
    )
    manifest.extend(tile_struct.pack(0, 0, len(tile_a_pts), 0))
    manifest.extend(tile_struct.pack(5, 5, len(tile_b_pts), 0))
    (chunks_dir / "manifest.bin").write_bytes(bytes(manifest))


def test_read_spatial_map_chunks_filters_local_tiles_binary_and_json(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(map_routes, "nav_map_root", lambda: tmp_path)
    _write_fake_chunks(tmp_path / "factory")

    bin_payload, bin_meta = map_routes._read_spatial_map_chunks(
        "factory", center_x=0.0, center_y=0.0, radius_m=15.0, max_points=100, binary=True
    )
    assert isinstance(bin_payload, bytes)
    assert bin_meta["tiles_loaded"] == 1
    assert bin_meta["count"] == 20
    assert len(bin_payload) == 20 * 16

    json_payload, json_meta = map_routes._read_spatial_map_chunks(
        "factory", center_x=100.0, center_y=100.0, radius_m=15.0, max_points=5, binary=False
    )
    assert isinstance(json_payload, list)
    assert json_meta["tiles_loaded"] == 1
    assert 1 <= len(json_payload) <= 5
    assert all(pt[0] >= 100.0 for pt in json_payload)


def test_read_spatial_map_chunks_raises_when_missing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(map_routes, "nav_map_root", lambda: tmp_path)
    (tmp_path / "small_map").mkdir()
    with pytest.raises(FileNotFoundError, match="chunks_not_available"):
        map_routes._read_spatial_map_chunks(
            "small_map", center_x=0.0, center_y=0.0, radius_m=20.0, max_points=1000, binary=True
        )
