"""Tests for CPU pointcloud-to-structural-GLB builder and Sim(3)+ICP alignment."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest

from perception.reconstruction.structural_mesh import (
    StructuralMeshConfig,
    build_structural_glb,
    build_structural_glb_from_pcd,
    load_pcd_xyz,
)
from perception.reconstruction.video_scene_pipeline import align_sim3_icp, umeyama_sim3


def _make_synthetic_room(rng: np.random.Generator) -> np.ndarray:
    """Create a 6m x 4m room with floor at z=0, 2.2m walls, a 0.75m desk, and speckle noise."""
    pts = []
    # Floor (dense grid)
    fx, fy = np.meshgrid(np.linspace(0.0, 6.0, 50), np.linspace(0.0, 4.0, 35))
    fz = rng.normal(0.0, 0.015, size=fx.size)
    pts.append(np.column_stack([fx.ravel(), fy.ravel(), fz]))

    # Four perimeter walls up to z=2.2m
    wx = np.linspace(0.0, 6.0, 55)
    wy = np.linspace(0.0, 4.0, 40)
    wz = np.linspace(0.15, 2.2, 18)
    for y_val in (0.0, 4.0):
        gx, gz = np.meshgrid(wx, wz)
        pts.append(np.column_stack([gx.ravel(), np.full(gx.size, y_val), gz.ravel()]))
    for x_val in (0.0, 6.0):
        gy, gz = np.meshgrid(wy, wz)
        pts.append(np.column_stack([np.full(gy.size, x_val), gy.ravel(), gz.ravel()]))

    # Mid-height desk in center (x in [2.4, 3.6], y in [1.6, 2.4], z in [0.15, 0.75])
    dx, dy, dz = np.meshgrid(
        np.linspace(2.4, 3.6, 10),
        np.linspace(1.6, 2.4, 8),
        np.linspace(0.15, 0.75, 6),
    )
    pts.append(np.column_stack([dx.ravel(), dy.ravel(), dz.ravel()]))

    # Isolated floating noise speckle (should be pruned)
    pts.append(np.array([[1.2, 1.2, 1.5], [4.8, 2.9, 1.8]], dtype=np.float32))
    return np.concatenate(pts, axis=0).astype(np.float32)


def _write_binary_pcd(path: Path, xyz: np.ndarray) -> Path:
    n = xyz.shape[0]
    header = (
        "# .PCD v0.7\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    path.write_bytes(header + np.ascontiguousarray(xyz, dtype="<f4").tobytes())
    return path


def _write_ascii_pcd(path: Path, xyz: np.ndarray) -> Path:
    n = xyz.shape[0]
    lines = [
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
        f"WIDTH {n}",
        "HEIGHT 1",
        f"POINTS {n}",
        "DATA ascii",
    ]
    for p in xyz:
        lines.append(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return path


def _parse_glb(path: Path) -> tuple[dict, bytes]:
    raw = path.read_bytes()
    magic, version, total_len = struct.unpack_from("<III", raw, 0)
    assert magic == 0x46546C67
    assert version == 2
    assert total_len == len(raw)

    json_len, json_type = struct.unpack_from("<II", raw, 12)
    assert json_type == 0x4E4F534A
    gltf = json.loads(raw[20 : 20 + json_len].decode("utf-8"))

    bin_off = 20 + json_len
    bin_len, bin_type = struct.unpack_from("<II", raw, bin_off)
    assert bin_type == 0x004E4942
    bin_blob = raw[bin_off + 8 : bin_off + 8 + bin_len]
    return gltf, bin_blob


def test_load_pcd_ascii_and_binary(tmp_path: Path):
    pts = np.array([[1.0, 2.0, 0.5], [-3.0, 4.5, 1.25], [0.0, 0.0, 0.0]], dtype=np.float32)
    b_path = _write_binary_pcd(tmp_path / "b.pcd", pts)
    a_path = _write_ascii_pcd(tmp_path / "a.pcd", pts)

    b_xyz, _ = load_pcd_xyz(b_path)
    a_xyz, _ = load_pcd_xyz(a_path)
    assert np.allclose(b_xyz, pts, atol=1e-4)
    assert np.allclose(a_xyz, pts, atol=1e-4)


def test_structural_glb_geometry_and_outward_winding(tmp_path: Path):
    rng = np.random.default_rng(42)
    room = _make_synthetic_room(rng)
    glb_path = tmp_path / "scene.glb"

    stats = build_structural_glb(room, glb_path, config=StructuralMeshConfig(cell_size_m=0.15))
    assert stats.output_path == glb_path
    assert stats.floor_blocks >= 1
    assert stats.structure_blocks >= 5
    assert abs(stats.floor_z_m) < 0.08
    assert stats.triangle_count > 0

    gltf, bin_blob = _parse_glb(glb_path)
    assert gltf["asset"]["version"] == "2.0"
    pos_acc, nrm_acc, col_acc, idx_acc = gltf["accessors"]
    bvs = gltf["bufferViews"]

    pos = np.frombuffer(
        bin_blob, dtype="<f4", count=pos_acc["count"] * 3, offset=bvs[0]["byteOffset"]
    ).reshape(-1, 3)
    nrm = np.frombuffer(
        bin_blob, dtype="<f4", count=nrm_acc["count"] * 3, offset=bvs[1]["byteOffset"]
    ).reshape(-1, 3)
    col = np.frombuffer(
        bin_blob, dtype="<f4", count=col_acc["count"] * 3, offset=bvs[2]["byteOffset"]
    ).reshape(-1, 3)
    idx = np.frombuffer(
        bin_blob, dtype="<u4", count=idx_acc["count"], offset=bvs[3]["byteOffset"]
    ).reshape(-1, 3)

    # Verify outward CCW winding matches vertex normals for every triangle.
    v0 = pos[idx[:, 0]]
    v1 = pos[idx[:, 1]]
    v2 = pos[idx[:, 2]]
    face_cross = np.cross(v1 - v0, v2 - v0)
    dots = np.sum(face_cross * nrm[idx[:, 0]], axis=1)
    assert np.all(dots > 0.0)
    assert np.all((col >= 0.0) & (col <= 1.0))

    # Verify glTF Y-up coordinate mapping: LingTu X in [0,6], Y in [0,4] -> glTF Z in [-4, 0].
    assert pos[:, 0].min() >= -0.2 and pos[:, 0].max() <= 6.3
    assert pos[:, 2].min() >= -4.3 and pos[:, 2].max() <= 0.2
    assert pos[:, 1].max() >= 1.8


def test_build_structural_glb_from_pcd_writes_manifest(tmp_path: Path):
    rng = np.random.default_rng(7)
    pcd_path = _write_binary_pcd(tmp_path / "map.pcd", _make_synthetic_room(rng))

    stats = build_structural_glb_from_pcd(pcd_path, tmp_path)
    assert (tmp_path / "scene.glb").is_file()
    manifest = json.loads((tmp_path / "scene_manifest.json").read_text(encoding="utf-8"))
    assert manifest["schema_version"] == 1
    assert manifest["coordinate_frame"] == "gltf_yup"
    assert manifest["mesh"]["file"] == "scene.glb"
    assert manifest["mesh"]["triangle_count"] == stats.triangle_count


def test_umeyama_and_sim3_icp_recover_metric_transform():
    rng = np.random.default_rng(123)
    # Asymmetric L-shaped room points in metric LingTu coordinates.
    leg1 = np.column_stack([rng.uniform(0.0, 5.0, 200), rng.uniform(0.0, 0.5, 200), rng.uniform(0.0, 2.0, 200)])
    leg2 = np.column_stack([rng.uniform(0.0, 0.6, 160), rng.uniform(0.5, 3.5, 160), rng.uniform(0.0, 1.6, 160)])
    dst = np.concatenate([leg1, leg2], axis=0)

    # Known forward Sim(3) from src -> dst: scale=1.65, yaw=18 deg, translation=[1.2, -0.8, 0.35].
    true_scale = 1.65
    ang = math.radians(18.0)
    true_r = np.array(
        [[math.cos(ang), -math.sin(ang), 0.0], [math.sin(ang), math.cos(ang), 0.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    true_t = np.array([1.2, -0.8, 0.35], dtype=np.float64)
    src = ((dst - true_t) / true_scale) @ true_r

    s_hat, r_hat, t_hat = umeyama_sim3(src, dst, estimate_scale=True)
    assert abs(s_hat - true_scale) < 1e-9
    assert np.allclose(r_hat, true_r, atol=1e-9)
    assert np.allclose(t_hat, true_t, atol=1e-9)

    # Test ICP with a perturbed initial matrix (no known correspondences).
    init = np.eye(4, dtype=np.float64)
    ang0 = math.radians(10.0)
    init[:3, :3] = 1.5 * np.array(
        [[math.cos(ang0), -math.sin(ang0), 0.0], [math.sin(ang0), math.cos(ang0), 0.0], [0.0, 0.0, 1.0]]
    )
    init[:3, 3] = np.array([0.9, -0.6, 0.25])

    res = align_sim3_icp(src, dst, init_matrix=init, estimate_scale=True, max_iters=40)
    assert res.rmse_m < 0.02
    assert abs(res.scale - true_scale) < 0.03
    assert np.allclose(np.asarray(res.translation), true_t, atol=0.05)


def test_real_field_pcd_builds_compact_glb(tmp_path: Path):
    repo_root = Path(__file__).resolve().parents[3]
    real_pcd = repo_root / "artifacts/maps/903-clean-20261110/maps/903room_v6_dufo_20261110/map.pcd"
    if not real_pcd.is_file():
        pytest.skip("real field PCD fixture not present")
    stats = build_structural_glb_from_pcd(real_pcd, tmp_path)
    assert stats.input_points > 1000
    assert stats.triangle_count > 100
    assert stats.size_bytes > 1024
    assert stats.elapsed_s < 10.0
