"""Unit tests for terrain semantics codecs, RGB-D unprojection, and LiDAR Z-buffer gating."""

from __future__ import annotations

import math
from pathlib import Path
import struct

import numpy as np

from perception.terrain_semantics import (
    FILE_MAGIC,
    FILE_VERSION,
    OBS_MAGIC,
    TerrainSample,
    TerrainVoxelCell,
    decode_terrain_observation,
    encode_terrain_observation,
    project_semantic_lidar,
    project_semantic_rgbd,
    read_terrain_semantics_bin,
    write_terrain_semantics_bin,
)


def test_observation_wire_codec_roundtrip() -> None:
    samples = [
        TerrainSample(x=1.25, y=-0.5, z=0.05, risk=240, steppable=15, preferred=10, weight=210),
        TerrainSample(x=3.5, y=2.0, z=0.0, risk=12, steppable=250, preferred=245, weight=180),
    ]
    raw = encode_terrain_observation(samples, stamp_ns=123456789, voxel_size_m=0.15)
    assert len(raw) == 24 + 2 * 16
    magic, stamp, vox, count = struct.unpack_from("<8sqfI", raw, 0)
    assert magic == OBS_MAGIC
    assert stamp == 123456789
    assert math.isclose(vox, 0.15, rel_tol=1e-6)
    assert count == 2

    dec_stamp, dec_vox, dec_samples = decode_terrain_observation(raw)
    assert dec_stamp == 123456789
    assert math.isclose(dec_vox, 0.15, rel_tol=1e-6)
    assert len(dec_samples) == 2
    assert math.isclose(dec_samples[0].x, 1.25, rel_tol=1e-6)
    assert dec_samples[0].risk == 240
    assert dec_samples[0].weight == 210
    assert dec_samples[1].preferred == 245


def test_persistent_file_codec_roundtrip(tmp_path: Path) -> None:
    cells = [
        TerrainVoxelCell(ix=10, iy=-2, iz=0, risk=230, steppable=20, preferred=5, observed=220),
        TerrainVoxelCell(ix=3, iy=4, iz=0, risk=15, steppable=245, preferred=240, observed=190),
    ]
    out_path = write_terrain_semantics_bin(tmp_path / "terrain_semantics.bin", cells, resolution_m=0.15)
    raw = out_path.read_bytes()
    assert len(raw) == 24 + 2 * 16
    magic, ver, res, count, reserved = struct.unpack_from("<8sIfII", raw, 0)
    assert magic == FILE_MAGIC
    assert ver == FILE_VERSION
    assert math.isclose(res, 0.15, rel_tol=1e-6)
    assert count == 2
    assert reserved == 0

    dec_res, dec_cells = read_terrain_semantics_bin(out_path)
    assert math.isclose(dec_res, 0.15, rel_tol=1e-6)
    assert [c.ix for c in dec_cells] == [3, 10]
    assert dec_cells[1].risk == 230
    assert dec_cells[1].observed == 220


def test_project_semantic_rgbd_unprojects_to_expected_world_floor() -> None:
    h, w = 8, 8
    K = np.array([[100.0, 0.0, 4.0], [0.0, 100.0, 4.0], [0.0, 0.0, 1.0]])
    # Optical frame: +Z_cam points along +X_world, +X_cam -> -Y_world, +Y_cam -> -Z_world.
    cam_to_world = np.array(
        [
            [0.0, 0.0, 1.0, 1.0],
            [-1.0, 0.0, 0.0, 2.0],
            [0.0, -1.0, 0.0, 1.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    depth = np.full((h, w), np.nan, dtype=np.float64)
    depth[4, 4] = 3.0  # Optical center (u=4, v=4) -> cam=(0, 0, 3) -> world=(4.0, 2.0, 1.0)
    risk = np.zeros((h, w), dtype=np.uint8)
    step = np.full((h, w), 255, dtype=np.uint8)
    pref = np.full((h, w), 200, dtype=np.uint8)
    risk[4, 4] = 245

    samples = project_semantic_rgbd(risk, step, pref, depth, K, cam_to_world, stride=2)
    assert len(samples) == 1
    s = samples[0]
    assert math.isclose(s.x, 4.0, abs_tol=1e-5)
    assert math.isclose(s.y, 2.0, abs_tol=1e-5)
    assert math.isclose(s.z, 1.0, abs_tol=1e-5)
    assert s.risk == 245
    assert s.steppable == 255


def test_project_semantic_lidar_rejects_occluded_points() -> None:
    h, w = 10, 10
    K = np.array([[100.0, 0.0, 5.0], [0.0, 100.0, 5.0], [0.0, 0.0, 1.0]])
    world_to_cam = np.eye(4)

    risk = np.full((h, w), 230, dtype=np.uint8)
    step = np.full((h, w), 20, dtype=np.uint8)
    pref = np.full((h, w), 10, dtype=np.uint8)

    depth_buf = np.full((h, w), np.nan, dtype=np.float64)
    # Pixel (u=5, v=5) sees visible object at z=2.0 m; pixel (u=7, v=5) sees closer occluder at z=1.5 m.
    depth_buf[5, 5] = 2.0
    depth_buf[5, 7] = 1.5

    # Point 0 projects to (5, 5) at z=2.05 (visible within tol 0.25); Point 1 projects to (7, 5) at z=4.0 (occluded!).
    pts = np.array(
        [
            [0.0, 0.0, 2.05],
            [0.08, 0.0, 4.0],
        ]
    )
    samples = project_semantic_lidar(
        pts, risk, step, pref, K, world_to_cam, depth_buf=depth_buf, depth_tol_m=0.25
    )
    assert len(samples) == 1
    assert math.isclose(samples[0].z, 2.05, abs_tol=1e-6)
    assert samples[0].risk == 230
