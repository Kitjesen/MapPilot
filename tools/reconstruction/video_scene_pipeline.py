"""RTX 5090 / offline video & keyframe 1:1 scene reconstruction pipeline.

Produces BOTH visual artifacts directly inside a LingTu map directory:
  - ``scene.splat``         — 32-byte WebGL-ready 3D Gaussian Splatting scene
  - ``scene.glb``           — clean structured/colored glTF 2.0 scene mesh
  - ``scene_manifest.json`` — coordinate contract, asset stats, alignment RMSE

Supported workflows:
  1. Zero-GPU structural build from ``map.pcd`` alone (runs on CPU anywhere).
  2. Synced robot RGB-D keyframes with exact SLAM poses (zero scale drift).
  3. Handheld or robot ``video.mp4`` + optional ``map.pcd`` (extracts sharp
     frames -> COLMAP / nerfstudio poses -> 5090 3DGS ``splatfacto`` ->
     automatic Sim(3)+ICP alignment onto metric ``map.pcd``).
"""

from __future__ import annotations

import json
import logging
import shutil
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from perception.reconstruction.splat_io import (
    SplatExportStats,
    load_3dgs_ply,
    ply_to_splat,
    write_splat_file,
)
from perception.reconstruction.structural_mesh import (
    StructuralMeshConfig,
    build_structural_glb,
    build_structural_glb_from_pcd,
    load_pcd_xyz,
    update_scene_manifest,
)

logger = logging.getLogger(__name__)


@dataclass
class AlignmentResult:
    """Sim(3) or SE(3) alignment result mapping source coordinates into target."""

    scale: float
    rotation: list[list[float]]
    translation: list[float]
    matrix_4x4: list[list[float]]
    rmse_m: float
    inlier_ratio: float
    iterations: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "scale": round(self.scale, 6),
            "rotation": [[round(v, 6) for v in row] for row in self.rotation],
            "translation": [round(v, 6) for v in self.translation],
            "matrix_4x4": [[round(v, 6) for v in row] for row in self.matrix_4x4],
            "rmse_m": round(self.rmse_m, 5),
            "inlier_ratio": round(self.inlier_ratio, 4),
            "iterations": self.iterations,
        }


def umeyama_sim3(src: Any, dst: Any, *, estimate_scale: bool = True) -> tuple[float, Any, Any]:
    """Closed-form Umeyama least-squares Sim(3) transform mapping ``src -> dst``."""
    import numpy as np

    s_pts = np.asarray(src, dtype=np.float64).reshape(-1, 3)
    d_pts = np.asarray(dst, dtype=np.float64).reshape(-1, 3)
    if s_pts.shape != d_pts.shape or s_pts.shape[0] < 3:
        raise ValueError("Umeyama Sim(3) requires at least 3 matched 3D point pairs")

    mu_s = s_pts.mean(axis=0)
    mu_d = d_pts.mean(axis=0)
    x = s_pts - mu_s
    y = d_pts - mu_d
    cov = (y.T @ x) / float(s_pts.shape[0])
    u, singular, vt = np.linalg.svd(cov)
    diag = np.ones(3, dtype=np.float64)
    if float(np.linalg.det(u) * np.linalg.det(vt)) < 0.0:
        diag[2] = -1.0
    rot = u @ np.diag(diag) @ vt
    if estimate_scale:
        var_s = float(np.mean(np.sum(x * x, axis=1)))
        scale = float(np.sum(singular * diag) / var_s) if var_s > 1e-12 else 1.0
    else:
        scale = 1.0
    trans = mu_d - scale * (rot @ mu_s)
    return scale, rot, trans


def _nearest_neighbors(query: Any, target: Any) -> tuple[Any, Any]:
    import numpy as np

    try:
        from scipy.spatial import cKDTree  # type: ignore[import-untyped]

        tree = cKDTree(target)
        dists, indices = tree.query(query, k=1)
        return indices.astype(np.int64), (dists * dists).astype(np.float64)
    except ImportError:
        pass

    n_q = query.shape[0]
    indices = np.empty(n_q, dtype=np.int64)
    sq_dists = np.empty(n_q, dtype=np.float64)
    t_norm2 = np.sum(target * target, axis=1)[None, :]
    chunk = 512
    for start in range(0, n_q, chunk):
        q_blk = query[start : start + chunk]
        q_norm2 = np.sum(q_blk * q_blk, axis=1)[:, None]
        d2 = np.maximum(0.0, q_norm2 + t_norm2 - 2.0 * (q_blk @ target.T))
        idx = np.argmin(d2, axis=1)
        indices[start : start + chunk] = idx
        sq_dists[start : start + chunk] = d2[np.arange(q_blk.shape[0]), idx]
    return indices, sq_dists


def _subsample_points(pts: Any, max_points: int) -> Any:
    if pts.shape[0] <= max_points:
        return pts
    step = max(1, pts.shape[0] // max_points)
    return pts[::step][:max_points]


def align_sim3_icp(
    src_xyz: Any,
    dst_xyz: Any,
    *,
    init_matrix: Any | None = None,
    estimate_scale: bool = True,
    max_iters: int = 35,
    trim_ratio: float = 0.85,
    max_samples: int = 4000,
    tol: float = 1e-5,
) -> AlignmentResult:
    """Align ``src_xyz`` onto metric ``dst_xyz`` via trimmed Sim(3) Umeyama-ICP."""
    import numpy as np

    src = np.asarray(src_xyz, dtype=np.float64).reshape(-1, 3)
    dst = np.asarray(dst_xyz, dtype=np.float64).reshape(-1, 3)
    src = src[np.isfinite(src).all(axis=1)]
    dst = dst[np.isfinite(dst).all(axis=1)]
    if src.shape[0] < 3 or dst.shape[0] < 3:
        raise ValueError("Sim(3)-ICP requires at least 3 valid points in source and target")

    src_sub = _subsample_points(src, max_samples)
    dst_sub = _subsample_points(dst, max_samples * 2)

    if init_matrix is not None:
        mat = np.asarray(init_matrix, dtype=np.float64).reshape(4, 4)
        lin = mat[:3, :3]
        scale = float(np.cbrt(max(1e-12, abs(np.linalg.det(lin))))) if estimate_scale else 1.0
        rot = lin / max(scale, 1e-12)
        trans = mat[:3, 3].copy()
    else:
        mu_s = src_sub.mean(axis=0)
        mu_d = dst_sub.mean(axis=0)
        if estimate_scale:
            rad_s = float(np.sqrt(np.mean(np.sum((src_sub - mu_s) ** 2, axis=1))))
            rad_d = float(np.sqrt(np.mean(np.sum((dst_sub - mu_d) ** 2, axis=1))))
            scale = (rad_d / rad_s) if rad_s > 1e-9 else 1.0
        else:
            scale = 1.0
        rot = np.eye(3, dtype=np.float64)
        trans = mu_d - scale * mu_s

    prev_rmse = float("inf")
    inlier_ratio = 1.0
    iters_done = 0
    keep_ratio = max(0.3, min(1.0, float(trim_ratio)))

    for it in range(1, max(1, int(max_iters)) + 1):
        iters_done = it
        transformed = scale * (src_sub @ rot.T) + trans
        nn_idx, sq_dists = _nearest_neighbors(transformed, dst_sub)
        n_keep = max(3, int(round(src_sub.shape[0] * keep_ratio)))
        if n_keep < src_sub.shape[0]:
            keep_ids = np.argpartition(sq_dists, n_keep - 1)[:n_keep]
        else:
            keep_ids = np.arange(src_sub.shape[0])
        inlier_ratio = float(keep_ids.size) / float(src_sub.shape[0])
        rmse = float(np.sqrt(np.mean(sq_dists[keep_ids])))

        d_scale, d_rot, d_trans = umeyama_sim3(
            transformed[keep_ids],
            dst_sub[nn_idx[keep_ids]],
            estimate_scale=estimate_scale,
        )
        scale = scale * d_scale
        rot = d_rot @ rot
        trans = d_scale * (d_rot @ trans) + d_trans

        if abs(prev_rmse - rmse) < tol:
            prev_rmse = rmse
            break
        prev_rmse = rmse

    final_pts = scale * (src_sub @ rot.T) + trans
    _, final_sq = _nearest_neighbors(final_pts, dst_sub)
    n_keep = max(3, int(round(src_sub.shape[0] * keep_ratio)))
    keep_ids = (
        np.argpartition(final_sq, n_keep - 1)[:n_keep]
        if n_keep < src_sub.shape[0]
        else np.arange(src_sub.shape[0])
    )
    final_rmse = float(np.sqrt(np.mean(final_sq[keep_ids])))

    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = scale * rot
    matrix[:3, 3] = trans
    return AlignmentResult(
        scale=float(scale),
        rotation=rot.tolist(),
        translation=trans.tolist(),
        matrix_4x4=matrix.tolist(),
        rmse_m=final_rmse,
        inlier_ratio=inlier_ratio,
        iterations=iters_done,
    )


@dataclass
class ToolchainStatus:
    """Detected GPU and reconstruction binaries on the current machine."""

    gpu_name: str | None = None
    gpu_memory_mib: int | None = None
    ffmpeg: bool = False
    cv2: bool = False
    colmap: bool = False
    ns_train: bool = False
    ns_process_data: bool = False
    ns_export: bool = False
    gsplat: bool = False
    torch_cuda: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "gpu_name": self.gpu_name,
            "gpu_memory_mib": self.gpu_memory_mib,
            "ffmpeg": self.ffmpeg,
            "cv2": self.cv2,
            "colmap": self.colmap,
            "ns_train": self.ns_train,
            "ns_process_data": self.ns_process_data,
            "ns_export": self.ns_export,
            "gsplat": self.gsplat,
            "torch_cuda": self.torch_cuda,
            "video_gs_ready": bool(
                self.torch_cuda
                and self.ns_train
                and self.ns_export
                and (self.ffmpeg or self.cv2)
                and (self.colmap or self.ns_process_data)
            ),
        }


@dataclass
class VideoReconOptions:
    """Configuration for offline video / keyframe 1:1 scene reconstruction."""

    target_fps: float = 2.0
    max_frames: int = 240
    min_sharpness: float = 40.0
    max_iterations: int = 15000
    method: str = "splatfacto"
    max_splats: int = 500_000
    min_opacity: float = 0.02
    align_to_pcd: bool = True
    mesh_config: StructuralMeshConfig = field(default_factory=StructuralMeshConfig)


@dataclass
class VideoReconSummary:
    """Output summary from ``reconstruct_from_video`` or ``reconstruct_from_keyframes``."""

    output_dir: Path
    mesh_path: Path | None = None
    splat_path: Path | None = None
    manifest_path: Path | None = None
    alignment: AlignmentResult | None = None
    frames_extracted: int = 0
    elapsed_s: float = 0.0
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "output_dir": str(self.output_dir),
            "mesh_path": str(self.mesh_path) if self.mesh_path else None,
            "splat_path": str(self.splat_path) if self.splat_path else None,
            "manifest_path": str(self.manifest_path) if self.manifest_path else None,
            "alignment": self.alignment.to_dict() if self.alignment else None,
            "frames_extracted": self.frames_extracted,
            "elapsed_s": round(self.elapsed_s, 3),
            "notes": self.notes,
        }


def _has_module(name: str) -> bool:
    import importlib.util

    return importlib.util.find_spec(name) is not None


def probe_toolchain() -> ToolchainStatus:
    """Detect installed GPU and 3D reconstruction binaries without side effects."""
    status = ToolchainStatus(
        ffmpeg=shutil.which("ffmpeg") is not None,
        cv2=_has_module("cv2"),
        colmap=shutil.which("colmap") is not None,
        ns_train=shutil.which("ns-train") is not None,
        ns_process_data=shutil.which("ns-process-data") is not None,
        ns_export=shutil.which("ns-export") is not None,
        gsplat=_has_module("gsplat"),
    )
    if shutil.which("nvidia-smi") is not None:
        try:
            proc = subprocess.run(
                ["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader,nounits"],
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                first = proc.stdout.strip().splitlines()[0]
                parts = [p.strip() for p in first.split(",")]
                status.gpu_name = parts[0]
                if len(parts) > 1 and parts[1].isdigit():
                    status.gpu_memory_mib = int(parts[1])
        except OSError:
            pass
    if _has_module("torch"):
        try:
            import torch  # type: ignore[import-untyped]

            status.torch_cuda = bool(torch.cuda.is_available())
        except Exception:
            status.torch_cuda = False
    return status


def extract_sharp_frames(
    video_path: str | Path,
    frames_dir: str | Path,
    *,
    target_fps: float = 2.0,
    max_frames: int = 240,
    min_sharpness: float = 40.0,
) -> list[Path]:
    """Extract sharp non-blurry JPEG keyframes from a video via OpenCV or ffmpeg."""
    src = Path(video_path)
    if not src.is_file():
        raise FileNotFoundError(f"Video file not found: {src}")
    out_dir = Path(frames_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Prefer OpenCV when installed so we can reject motion-blurred frames.
    if _has_module("cv2"):
        import cv2  # type: ignore[import-untyped]

        cap = cv2.VideoCapture(str(src))
        if not cap.isOpened():
            raise RuntimeError(f"OpenCV failed to open video: {src}")
        fps = float(cap.get(cv2.CAP_PROP_FPS) or 30.0)
        stride = max(1, int(round(fps / max(0.1, float(target_fps)))))
        candidates: list[tuple[float, int, Any]] = []
        frame_idx = 0
        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                if frame_idx % stride == 0:
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
                    candidates.append((sharp, frame_idx, frame))
                frame_idx += 1
        finally:
            cap.release()

        if not candidates:
            raise RuntimeError(f"No frames decoded from video: {src}")
        sharp_filtered = [c for c in candidates if c[0] >= min_sharpness]
        chosen = sharp_filtered if len(sharp_filtered) >= min(12, len(candidates)) else candidates
        if len(chosen) > max_frames:
            step = len(chosen) / float(max_frames)
            chosen = [chosen[int(i * step)] for i in range(max_frames)]

        saved: list[Path] = []
        for idx, (_score, _src_i, frame) in enumerate(chosen):
            dst = out_dir / f"frame_{idx:05d}.jpg"
            cv2.imwrite(str(dst), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            saved.append(dst)
        return saved

    if shutil.which("ffmpeg") is None:
        raise RuntimeError("Neither OpenCV (cv2) nor ffmpeg is installed for video frame extraction")

    cmd = [
        "ffmpeg",
        "-y",
        "-i",
        str(src),
        "-vf",
        f"fps={max(0.1, float(target_fps)):.3f}",
        "-frames:v",
        str(max(1, int(max_frames))),
        "-q:v",
        "2",
        str(out_dir / "frame_%05d.jpg"),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg frame extraction failed: {proc.stderr[-400:]}")
    return sorted(out_dir.glob("frame_*.jpg"))


def write_nerfstudio_transforms(
    keyframes: list[Any],
    dataset_dir: Path,
) -> Path:
    """Write a nerfstudio ``transforms.json`` directly from LingTu synced robot keyframes.

    Uses OpenGL camera convention (+X right, +Y up, -Z forward) converted from
    standard OpenCV optical frame (+X right, +Y down, +Z forward).
    """
    import numpy as np

    dataset_dir.mkdir(parents=True, exist_ok=True)
    img_dir = dataset_dir / "images"
    img_dir.mkdir(parents=True, exist_ok=True)

    cv_to_gl = np.diag([1.0, -1.0, -1.0, 1.0])
    frames: list[dict[str, Any]] = []
    first = keyframes[0]
    for idx, kf in enumerate(keyframes):
        src_img = Path(kf.color_path)
        if not src_img.is_file():
            continue
        dst_name = f"frame_{idx:05d}{src_img.suffix or '.jpg'}"
        dst_img = img_dir / dst_name
        if not dst_img.exists():
            shutil.copy2(src_img, dst_img)
        c2w = np.asarray(kf.pose, dtype=np.float64).reshape(4, 4) @ cv_to_gl
        frames.append(
            {
                "file_path": f"images/{dst_name}",
                "transform_matrix": c2w.tolist(),
            }
        )
    if not frames:
        raise ValueError("No valid keyframe color images found to build transforms.json")

    payload = {
        "fl_x": float(first.fx),
        "fl_y": float(first.fy),
        "cx": float(first.cx),
        "cy": float(first.cy),
        "w": int(first.width),
        "h": int(first.height),
        "camera_model": "OPENCV",
        "frames": frames,
    }
    transforms_path = dataset_dir / "transforms.json"
    transforms_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return transforms_path


def _find_latest_config(work_dir: Path) -> Path | None:
    configs = sorted(work_dir.rglob("config.yml"), key=lambda p: p.stat().st_mtime, reverse=True)
    return configs[0] if configs else None


def _run_nerfstudio_splatfacto(
    dataset_dir: Path,
    work_dir: Path,
    *,
    method: str = "splatfacto",
    max_iterations: int = 15000,
) -> Path:
    """Train 3DGS via nerfstudio CLI and export raw Gaussian ``splat.ply``."""
    train_cmd = [
        "ns-train",
        method,
        "--data",
        str(dataset_dir),
        "--output-dir",
        str(work_dir / "ns_out"),
        "--max-num-iterations",
        str(max(500, int(max_iterations))),
        "--viewer.quit-on-train-completion",
        "True",
        "--vis",
        "viewer+tensorboard",
    ]
    proc = subprocess.run(train_cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"ns-train {method} failed: {proc.stderr[-500:]}")

    cfg = _find_latest_config(work_dir / "ns_out")
    if cfg is None:
        raise RuntimeError("ns-train completed without producing config.yml")

    export_dir = work_dir / "ns_export"
    export_dir.mkdir(parents=True, exist_ok=True)
    export_cmd = [
        "ns-export",
        "gaussian-splat",
        "--load-config",
        str(cfg),
        "--output-dir",
        str(export_dir),
    ]
    exp_proc = subprocess.run(export_cmd, capture_output=True, text=True, check=False)
    if exp_proc.returncode != 0:
        raise RuntimeError(f"ns-export gaussian-splat failed: {exp_proc.stderr[-500:]}")

    ply_candidates = sorted(export_dir.glob("*.ply"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not ply_candidates:
        raise RuntimeError("ns-export gaussian-splat produced no .ply file")
    return ply_candidates[0]


def export_aligned_scene_from_ply(
    raw_ply_path: str | Path,
    output_dir: str | Path,
    *,
    reference_pcd_path: str | Path | None = None,
    options: VideoReconOptions | None = None,
    already_metric_aligned: bool = False,
) -> tuple[SplatExportStats, Path, AlignmentResult | None]:
    """Align a reconstructed 3DGS ``.ply`` to ``map.pcd`` (if supplied) and emit both ``.splat`` and ``.glb``."""
    import numpy as np

    opts = options or VideoReconOptions()
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    if reference_pcd_path is not None and (already_metric_aligned or not opts.align_to_pcd):
        splat_stats = ply_to_splat(
            raw_ply_path,
            out_dir / "scene.splat",
            convert_lingtu_to_gltf_yup=True,
            min_opacity=opts.min_opacity,
            max_splats=opts.max_splats,
        )
        mesh_stats = build_structural_glb_from_pcd(
            reference_pcd_path,
            out_dir,
            config=opts.mesh_config,
            write_manifest=False,
        )
        update_scene_manifest(
            out_dir,
            mesh=mesh_stats.to_manifest_entry(),
            splat=splat_stats.to_manifest_entry(),
            alignment=None,
            bounds={"min": mesh_stats.bounds_min, "max": mesh_stats.bounds_max},
            source={"gaussian_ply": Path(raw_ply_path).name},
        )
        return splat_stats, out_dir / "scene.glb", None

    gs_data = load_3dgs_ply(raw_ply_path)
    alignment: AlignmentResult | None = None
    sim3_matrix = None

    if reference_pcd_path is not None and opts.align_to_pcd and not already_metric_aligned:
        ref_xyz, _ = load_pcd_xyz(reference_pcd_path)
        if ref_xyz.shape[0] >= 16 and gs_data["positions"].shape[0] >= 16:
            # Use opaque high-confidence Gaussian centers for Sim(3)+ICP registration.
            opaque = gs_data["rgba"][:, 3] >= max(0.2, opts.min_opacity)
            src_pts = gs_data["positions"][opaque] if int(opaque.sum()) >= 16 else gs_data["positions"]
            alignment = align_sim3_icp(src_pts, ref_xyz, estimate_scale=True)
            sim3_matrix = np.asarray(alignment.matrix_4x4, dtype=np.float64)

    splat_stats = ply_to_splat(
        raw_ply_path,
        out_dir / "scene.splat",
        sim3_matrix=sim3_matrix,
        convert_lingtu_to_gltf_yup=True,
        min_opacity=opts.min_opacity,
        max_splats=opts.max_splats,
    )

    # Build clean architectural scene.glb: prefer metric map.pcd geometry if available,
    # otherwise build directly from aligned colored Gaussian centers.
    if reference_pcd_path is not None:
        mesh_stats = build_structural_glb_from_pcd(
            reference_pcd_path,
            out_dir,
            config=opts.mesh_config,
            write_manifest=False,
        )
    else:
        aligned_xyz = gs_data["positions"].astype(np.float64)
        if sim3_matrix is not None:
            aligned_xyz = (aligned_xyz @ sim3_matrix[:3, :3].T) + sim3_matrix[:3, 3]
        mesh_stats = build_structural_glb(
            aligned_xyz.astype(np.float32),
            out_dir / "scene.glb",
            points_rgb=gs_data["rgba"][:, :3],
            config=opts.mesh_config,
        )

    update_scene_manifest(
        out_dir,
        mesh=mesh_stats.to_manifest_entry(),
        splat=splat_stats.to_manifest_entry(),
        alignment=alignment.to_dict() if alignment is not None else None,
        bounds={"min": mesh_stats.bounds_min, "max": mesh_stats.bounds_max},
        source={"gaussian_ply": Path(raw_ply_path).name},
    )
    return splat_stats, out_dir / "scene.glb", alignment


def reconstruct_from_video(
    video_path: str | Path,
    output_dir: str | Path,
    *,
    reference_pcd_path: str | Path | None = None,
    existing_ply_path: str | Path | None = None,
    options: VideoReconOptions | None = None,
) -> VideoReconSummary:
    """Run full 5090 video -> 1:1 aligned ``scene.splat`` + ``scene.glb`` reconstruction."""
    t0 = time.perf_counter()
    opts = options or VideoReconOptions()
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    work_dir = out_dir / ".recon_work"
    notes: list[str] = []

    if existing_ply_path is not None:
        splat_stats, mesh_path, alignment = export_aligned_scene_from_ply(
            existing_ply_path,
            out_dir,
            reference_pcd_path=reference_pcd_path,
            options=opts,
        )
        return VideoReconSummary(
            output_dir=out_dir,
            mesh_path=mesh_path,
            splat_path=splat_stats.output_path,
            manifest_path=out_dir / "scene_manifest.json",
            alignment=alignment,
            elapsed_s=time.perf_counter() - t0,
            notes=["exported directly from existing 3DGS PLY"],
        )

    tc = probe_toolchain()
    if not tc.to_dict()["video_gs_ready"]:
        missing = [
            name
            for name, ok in (
                ("CUDA torch", tc.torch_cuda),
                ("ns-train", tc.ns_train),
                ("ns-export", tc.ns_export),
                ("ffmpeg/cv2", tc.ffmpeg or tc.cv2),
                ("colmap/ns-process-data", tc.colmap or tc.ns_process_data),
            )
            if not ok
        ]
        raise RuntimeError(
            f"5090 video 3DGS toolchain incomplete (missing: {', '.join(missing)}). "
            "Install nerfstudio + colmap + ffmpeg on the GPU workstation, or pass --ply to convert an existing 3DGS PLY."
        )

    frames_dir = work_dir / "frames"
    frames = extract_sharp_frames(
        video_path,
        frames_dir,
        target_fps=opts.target_fps,
        max_frames=opts.max_frames,
        min_sharpness=opts.min_sharpness,
    )
    notes.append(f"extracted {len(frames)} sharp frames")

    dataset_dir = work_dir / "dataset"
    proc_cmd = [
        "ns-process-data",
        "images",
        "--data",
        str(frames_dir),
        "--output-dir",
        str(dataset_dir),
        "--matching-method",
        "sequential",
    ]
    proc = subprocess.run(proc_cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"ns-process-data failed: {proc.stderr[-500:]}")

    raw_ply = _run_nerfstudio_splatfacto(
        dataset_dir,
        work_dir,
        method=opts.method,
        max_iterations=opts.max_iterations,
    )
    splat_stats, mesh_path, alignment = export_aligned_scene_from_ply(
        raw_ply,
        out_dir,
        reference_pcd_path=reference_pcd_path,
        options=opts,
        already_metric_aligned=False,
    )
    return VideoReconSummary(
        output_dir=out_dir,
        mesh_path=mesh_path,
        splat_path=splat_stats.output_path,
        manifest_path=out_dir / "scene_manifest.json",
        alignment=alignment,
        frames_extracted=len(frames),
        elapsed_s=time.perf_counter() - t0,
        notes=notes,
    )


def reconstruct_from_keyframes(
    keyframes: list[Any],
    output_dir: str | Path,
    *,
    reference_pcd_path: str | Path | None = None,
    options: VideoReconOptions | None = None,
    allow_cpu_fallback: bool = True,
) -> VideoReconSummary:
    """Reconstruct ``scene.splat`` + ``scene.glb`` from pose-synced robot keyframes."""
    t0 = time.perf_counter()
    opts = options or VideoReconOptions()
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    tc = probe_toolchain()

    if tc.torch_cuda and tc.ns_train and tc.ns_export:
        work_dir = out_dir / ".recon_work"
        dataset_dir = work_dir / "dataset"
        write_nerfstudio_transforms(keyframes, dataset_dir)
        raw_ply = _run_nerfstudio_splatfacto(
            dataset_dir,
            work_dir,
            method=opts.method,
            max_iterations=opts.max_iterations,
        )
        splat_stats, mesh_path, alignment = export_aligned_scene_from_ply(
            raw_ply,
            out_dir,
            reference_pcd_path=reference_pcd_path,
            options=opts,
            already_metric_aligned=True,
        )
        return VideoReconSummary(
            output_dir=out_dir,
            mesh_path=mesh_path,
            splat_path=splat_stats.output_path,
            manifest_path=out_dir / "scene_manifest.json",
            alignment=alignment,
            frames_extracted=len(keyframes),
            elapsed_s=time.perf_counter() - t0,
            notes=["trained with synced SLAM poses on GPU"],
        )

    if not allow_cpu_fallback:
        raise RuntimeError("GPU 3DGS toolchain (torch CUDA + ns-train + ns-export) unavailable")

    if reference_pcd_path is not None:
        mesh_stats = build_structural_glb_from_pcd(reference_pcd_path, out_dir, config=opts.mesh_config)
        return VideoReconSummary(
            output_dir=out_dir,
            mesh_path=mesh_stats.output_path,
            manifest_path=out_dir / "scene_manifest.json",
            frames_extracted=len(keyframes),
            elapsed_s=time.perf_counter() - t0,
            notes=["GPU 3DGS unavailable; built CPU structural scene.glb from reference PCD"],
        )

    # Fallback: project keyframe depth maps into world points if available.
    import numpy as np

    all_xyz = []
    all_rgb = []
    try:
        from PIL import Image  # type: ignore[import-untyped]
    except ImportError:
        Image = None

    if Image is not None:
        for kf in keyframes:
            d_path = Path(kf.depth_path)
            if not d_path.is_file():
                continue
            depth = np.asarray(Image.open(d_path), dtype=np.float32) * 0.001
            h, w = depth.shape[:2]
            stride = max(1, min(h, w) // 80)
            ys, xs = np.mgrid[0:h:stride, 0:w:stride]
            z_cam = depth[ys, xs]
            valid = (z_cam > 0.25) & (z_cam < 8.0)
            if not np.any(valid):
                continue
            u = xs[valid].astype(np.float32)
            v = ys[valid].astype(np.float32)
            zc = z_cam[valid]
            xc = (u - float(kf.cx)) * zc / float(kf.fx)
            yc = (v - float(kf.cy)) * zc / float(kf.fy)
            cam_pts = np.stack([xc, yc, zc], axis=1)
            pose = np.asarray(kf.pose, dtype=np.float32).reshape(4, 4)
            w_pts = cam_pts @ pose[:3, :3].T + pose[:3, 3]
            all_xyz.append(w_pts)

            c_path = Path(kf.color_path)
            if c_path.is_file():
                rgb_img = np.asarray(Image.open(c_path).convert("RGB"), dtype=np.float32) / 255.0
                if rgb_img.shape[:2] == depth.shape[:2]:
                    all_rgb.append(rgb_img[ys, xs][valid])

    if not all_xyz:
        raise RuntimeError(
            "GPU 3DGS unavailable and no valid RGB-D depth maps or reference PCD provided for CPU fallback"
        )

    merged_xyz = np.concatenate(all_xyz, axis=0)
    merged_rgb = np.concatenate(all_rgb, axis=0) if len(all_rgb) == len(all_xyz) else None
    mesh_stats = build_structural_glb(
        merged_xyz,
        out_dir / "scene.glb",
        points_rgb=merged_rgb,
        config=opts.mesh_config,
    )
    update_scene_manifest(
        out_dir,
        mesh=mesh_stats.to_manifest_entry(),
        bounds={"min": mesh_stats.bounds_min, "max": mesh_stats.bounds_max},
        source={"keyframes": len(keyframes), "mode": "cpu_rgbd_structural"},
    )
    return VideoReconSummary(
        output_dir=out_dir,
        mesh_path=mesh_stats.output_path,
        manifest_path=out_dir / "scene_manifest.json",
        frames_extracted=len(keyframes),
        elapsed_s=time.perf_counter() - t0,
        notes=["built CPU structural scene.glb from RGB-D keyframes"],
    )
