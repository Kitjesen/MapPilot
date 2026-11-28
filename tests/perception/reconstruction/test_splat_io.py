"""Tests for 3DGS .ply -> .splat packing, video_gs backend, and recon CLI."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

from perception.reconstruction.server.backends.base import Keyframe
from perception.reconstruction.server.backends.registry import get_backend, list_backends
from perception.reconstruction.splat_io import (
    SPLAT_RECORD_BYTES,
    load_3dgs_ply,
    ply_to_splat,
    read_splat_file,
    write_3dgs_ply_for_test,
)
from perception.reconstruction.video_scene_pipeline import (
    VideoReconOptions,
    export_aligned_scene_from_ply,
)


def test_ply_to_splat_roundtrip_and_yup_transform(tmp_path: Path):
    # One opaque splat at LingTu (1.0, 2.0, 3.0) and one transparent splat to be dropped.
    pos = np.array([[1.0, 2.0, 3.0], [5.0, 6.0, 7.0]], dtype=np.float32)
    scales = np.array([[0.10, 0.20, 0.30], [0.05, 0.05, 0.05]], dtype=np.float32)
    rgb = np.array([[0.8, 0.4, 0.2], [0.1, 0.9, 0.3]], dtype=np.float32)
    op_logits = np.array([3.0, -8.0], dtype=np.float32)  # sigmoid(3)=0.95, sigmoid(-8)=0.0003
    rot = np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]], dtype=np.float32)

    ply_path = write_3dgs_ply_for_test(tmp_path / "raw.ply", pos, scales, rgb, op_logits, rot)
    loaded = load_3dgs_ply(ply_path)
    assert loaded["positions"].shape == (2, 3)
    assert np.allclose(loaded["rgba"][0, :3], rgb[0], atol=1e-4)

    splat_path = tmp_path / "scene.splat"
    stats = ply_to_splat(ply_path, splat_path, convert_lingtu_to_gltf_yup=True, min_opacity=0.05)
    assert stats.input_splats == 2
    assert stats.exported_splats == 1
    assert stats.size_bytes == SPLAT_RECORD_BYTES
    assert stats.coordinate_frame == "gltf_yup"

    unpacked = read_splat_file(splat_path)
    # LingTu (1, 2, 3) -> glTF Y-up (1, 3, -2)
    assert np.allclose(unpacked["positions"][0], [1.0, 3.0, -2.0], atol=1e-5)
    assert np.allclose(unpacked["scales"][0], [0.10, 0.20, 0.30], atol=1e-5)
    assert np.allclose(unpacked["rgba"][0, :3], rgb[0], atol=1.5 / 255.0)
    # Identity quaternion rotated by Rx(-pi/2) -> (sqrt(0.5), -sqrt(0.5), 0, 0)
    expected_q = np.array([math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0], dtype=np.float32)
    assert abs(float(np.dot(unpacked["rotations"][0], expected_q))) > 0.995


def test_export_aligned_scene_from_ply_emits_dual_assets(tmp_path: Path):
    rng = np.random.default_rng(11)
    # 60 synthetic splats forming a small floor + wall
    gx, gy = np.meshgrid(np.linspace(0.0, 3.0, 10), np.linspace(0.0, 2.0, 6))
    floor = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])
    wx, wz = np.meshgrid(np.linspace(0.0, 3.0, 10), np.linspace(0.2, 1.8, 6))
    wall = np.column_stack([wx.ravel(), np.zeros(wx.size), wz.ravel()])
    pts = np.concatenate([floor, wall], axis=0).astype(np.float32)
    n = pts.shape[0]
    ply_path = write_3dgs_ply_for_test(
        tmp_path / "gs.ply",
        pts,
        np.full((n, 3), 0.08, dtype=np.float32),
        rng.uniform(0.3, 0.8, size=(n, 3)).astype(np.float32),
        np.full(n, 2.5, dtype=np.float32),
        np.tile(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32), (n, 1)),
    )

    out_dir = tmp_path / "map_out"
    splat_stats, mesh_path, alignment = export_aligned_scene_from_ply(
        ply_path,
        out_dir,
        reference_pcd_path=None,
        options=VideoReconOptions(max_splats=100),
    )
    assert alignment is None
    assert splat_stats.output_path == out_dir / "scene.splat"
    assert splat_stats.output_path.is_file()
    assert mesh_path == out_dir / "scene.glb"
    assert mesh_path.is_file()
    manifest = json.loads((out_dir / "scene_manifest.json").read_text(encoding="utf-8"))
    assert manifest["splat"]["file"] == "scene.splat"
    assert manifest["mesh"]["file"] == "scene.glb"


def test_video_gs_backend_registered_and_cpu_fallback(tmp_path: Path):
    assert "video_gs" in list_backends()
    backend_cls = get_backend("video_gs")
    backend = backend_cls()
    ok, _reason = backend.check_dependencies()
    assert ok

    # Provide a valid reference PCD so CPU fallback builds scene.glb without CUDA.
    pts = np.vstack(
        [
            np.column_stack([np.linspace(0, 2, 20), np.zeros(20), np.zeros(20)]),
            np.column_stack([np.linspace(0, 2, 20), np.ones(20), np.zeros(20)]),
            np.column_stack([np.linspace(0, 2, 20), np.zeros(20), np.full(20, 1.2)]),
        ]
    ).astype(np.float32)
    pcd = tmp_path / "map.pcd"
    header = (
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n"
    ).encode("ascii")
    pcd.write_bytes(header + pts.tobytes())

    kf = Keyframe(frame_idx=0, pose=np.eye(4, dtype=np.float64))
    out_dir = tmp_path / "out"
    res = backend.reconstruct([kf], out_dir, reference_pcd_path=pcd, allow_cpu_fallback=True)
    assert res.success
    assert (out_dir / "scene.glb").is_file()


def test_reconstruct_scene_cli_check_mode():
    repo_root = Path(__file__).resolve().parents[3]
    cli = repo_root / "tools/reconstruction/reconstruct_scene.py"
    proc = subprocess.run([sys.executable, str(cli), "--check"], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(proc.stdout)
    assert "video_gs_ready" in payload
    assert "ffmpeg" in payload
