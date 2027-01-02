"""TC-L5-06 Real-Robot Zero-Motion Extrinsic Reprojection Preflight Tool.

Projects 3D Mid-360 LiDAR points onto RGB frames and checks true physical alignment
against a surveyed 3D landmark (gt_world_xyz) + independent RGB pixel (rgb_uv):
  1. Reprojection residual: ||project(gt_world_xyz) - rgb_uv|| < max_reproj_px (15 px)
  2. 3D raycast metric error: ||raycast(rgb_uv) - gt_world_xyz|| < max_3d_err_m (0.50 m)
  3. LiDAR frustum coverage: >= 50 projected points in camera FOV

Usage:
  python tools/validate/pilot_dry_run_reproj.py \
      --exp-dir build/metropolis_rua_v11_5/exp_2d_vs_3d \
      --out-dir build/reproj_check
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from decision.pilot import (
    CameraIntrinsics,
    CameraView,
    LidarPixelRaycaster,
    ObservationTicket,
    Pose3D,
    RollingLidarVoxelMap,
    build_camera_extrinsic,
)


def project_world_points(
    view: CameraView,
    pts_world: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project Nx3 world points into image pixels (u_px, v_px, depth_z) within camera frustum."""
    t_inv = np.linalg.inv(view.T_world_cam)
    pts_c = pts_world @ t_inv[:3, :3].T + t_inv[:3, 3]
    z = pts_c[:, 2]
    in_front = z > 0.35
    pts_c = pts_c[in_front]
    z = z[in_front]
    if pts_c.shape[0] == 0:
        return np.empty(0), np.empty(0), np.empty(0)
    intr = view.intrinsics
    u = intr.cx + intr.fx * (pts_c[:, 0] / z)
    v = intr.cy + intr.fy * (pts_c[:, 1] / z)
    keep = (u >= 0) & (u < intr.width) & (v >= 0) & (v < intr.height)
    return u[keep], v[keep], z[keep]


def check_frame_reprojection(
    image_bgr: np.ndarray,
    lidar_world_xyz: np.ndarray,
    body_pose: Pose3D,
    *,
    intrinsics: CameraIntrinsics | None = None,
    t_world_cam: np.ndarray | None = None,
    mount_offset_body_m: tuple[float, float, float] = (0.28, 0.0, 0.12),
    camera_pitch_rad: float = 0.0,
    support_height_m: float = 0.42,
    gt_world_xyz: tuple[float, float, float],
    gt_rgb_uv: tuple[float, float],
    max_reproj_px: float = 15.0,
    max_3d_err_m: float = 0.50,
    overlay_path: Path | None = None,
) -> dict[str, Any]:
    """Run non-tautological extrinsic reprojection + 3D LiDAR metric error preflight gate."""
    h, w = image_bgr.shape[:2]
    intr = intrinsics or CameraIntrinsics.from_hfov(w, h, 90.0)
    T = (
        np.asarray(t_world_cam, dtype=np.float64)
        if t_world_cam is not None
        else build_camera_extrinsic(
            body_pose,
            mount_offset_body_m=mount_offset_body_m,
            view_yaw_rad=0.0,
            view_pitch_rad=camera_pitch_rad,
        )
    )
    view = CameraView(0, "front", image_bgr, intr, T)
    ticket = ObservationTicket("preflight_0", body_pose.stamp_s, body_pose, (view,))

    vmap = RollingLidarVoxelMap(voxel_size_m=0.14, max_radius_m=22.0)
    vmap.ingest_world_points(
        lidar_world_xyz[:, :3],
        robot_xyz=(body_pose.x, body_pose.y, body_pose.z),
        stamp_s=body_pose.stamp_s,
    )
    rc = LidarPixelRaycaster(vmap, support_height_m=support_height_m)

    us, vs, zs = project_world_points(view, lidar_world_xyz[:, :3])
    in_frustum = int(us.size)

    # Gate 1: project surveyed 3D landmark via T_world_cam and compare to independent RGB pixel.
    obs_u_px = float(gt_rgb_uv[0]) * (w - 1)
    obs_v_px = float(gt_rgb_uv[1]) * (h - 1)
    pu, pv, _ = project_world_points(view, np.array([gt_world_xyz], dtype=np.float64))
    reproj_px = float(math.hypot(float(pu[0]) - obs_u_px, float(pv[0]) - obs_v_px)) if pu.size == 1 else float("inf")

    # Gate 2: raycast from independent RGB pixel into Mid-360 voxels and measure true 3D metric error.
    rg = rc.project_pixel_to_3d(ticket, 0, float(gt_rgb_uv[0]), float(gt_rgb_uv[1]), standoff_m=0.0)
    err_3d_m = float(math.dist(rg.hit_xyz, gt_world_xyz)) if (rg.ok and rg.source == "lidar_voxel") else float("inf")

    gate_ok = (
        in_frustum >= 50
        and rg.ok
        and rg.source == "lidar_voxel"
        and reproj_px < max_reproj_px
        and err_3d_m < max_3d_err_m
    )

    if overlay_path is not None:
        vis = image_bgr.copy()
        if in_frustum > 0:
            z_norm = np.clip((zs - 0.5) / 12.0, 0.0, 1.0)
            for ui, vi, zn in zip(us[::2], vs[::2], z_norm[::2]):
                col = (int(255 * zn), int(255 * (1.0 - abs(zn - 0.5) * 2)), int(255 * (1.0 - zn)))
                cv2.circle(vis, (int(ui), int(vi)), 1, col, -1)
        # Green cross = independent RGB landmark pixel; orange circle = projected 3D landmark.
        cv2.drawMarker(vis, (int(obs_u_px), int(obs_v_px)), (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
        if pu.size == 1:
            cv2.circle(vis, (int(pu[0]), int(pv[0])), 6, (0, 180, 255), 2)
        overlay_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(overlay_path), vis)

    return {
        "go_nogo": "GO" if gate_ok else "NO_GO",
        "ok": gate_ok,
        "in_frustum_points": in_frustum,
        "ray_source": rg.source if rg.ok else rg.reason,
        "reproj_px": round(reproj_px, 2) if math.isfinite(reproj_px) else None,
        "err_3d_m": round(err_3d_m, 3) if math.isfinite(err_3d_m) else None,
        "threshold_px": max_reproj_px,
        "threshold_3d_m": max_3d_err_m,
    }


def _parse_vec3(raw: str) -> tuple[float, float, float]:
    parts = [float(x.strip()) for x in raw.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("expected 3 comma-separated floats (x,y,z)")
    return (parts[0], parts[1], parts[2])


def main() -> None:
    ap = argparse.ArgumentParser(description="NavPilot zero-motion camera-LiDAR reprojection preflight")
    ap.add_argument("--exp-dir", type=Path, required=True, help="Directory with *_cam.jpg, *_lidar_world.npy, *_meta.json")
    ap.add_argument("--cases", nargs="*", default=["C2_stair_mid", "C5_plaza_portal"], help="Case IDs to inspect")
    ap.add_argument("--mount-xyz", type=_parse_vec3, default=None, help="Override camera mount offset x,y,z in meters")
    ap.add_argument("--camera-pitch-deg", type=float, default=None, help="Override camera pitch in degrees")
    ap.add_argument("--support-height", type=float, default=0.46, help="Robot base support height in meters")
    ap.add_argument("--max-px", type=float, default=15.0, help="Go/No-Go pixel reprojection threshold")
    ap.add_argument("--max-3d-m", type=float, default=0.50, help="Go/No-Go 3D LiDAR metric error threshold")
    ap.add_argument("--out-dir", type=Path, default=None, help="Optional directory to write overlay PNGs")
    args = ap.parse_args()

    results: list[dict[str, Any]] = []
    for cid in args.cases:
        img_path = args.exp_dir / f"{cid}_cam.jpg"
        img = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
        if img is None:
            raise FileNotFoundError(f"Failed to read camera image: {img_path}")
        pts = np.load(str(args.exp_dir / f"{cid}_lidar_world.npy"))
        meta = json.loads((args.exp_dir / f"{cid}_meta.json").read_text(encoding="utf-8"))
        rx, ry, rz = meta["robot_xyz"]
        pose = Pose3D.from_xyz_rpy(
            1.0,
            rx,
            ry,
            rz,
            roll=math.radians(float(meta.get("robot_roll_deg", 0.0))),
            pitch=math.radians(float(meta.get("robot_pitch_deg", 0.0))),
            yaw=math.radians(float(meta.get("robot_yaw_deg", 0.0))),
        )
        intr_meta = meta.get("intrinsics")
        intr = (
            CameraIntrinsics(
                width=int(intr_meta["width"]),
                height=int(intr_meta["height"]),
                fx=float(intr_meta["fx"]),
                fy=float(intr_meta["fy"]),
                cx=float(intr_meta["cx"]),
                cy=float(intr_meta["cy"]),
            )
            if isinstance(intr_meta, dict)
            else None
        )
        t_wc = None
        if args.mount_xyz is None and args.camera_pitch_deg is None and "T_world_cam" in meta:
            t_wc = np.asarray(meta["T_world_cam"], dtype=np.float64)
        gt_xyz = tuple(float(v) for v in meta["gt_xyz"])
        raw_uv = meta.get("rgb_uv") or meta.get("gt_uv")
        if raw_uv is None:
            raise ValueError(f"Case {cid} meta missing rgb_uv/gt_uv landmark pixel")
        gt_uv = (float(raw_uv[0]), float(raw_uv[1]))
        out_img = (args.out_dir / f"{cid}_reproj.png") if args.out_dir is not None else None
        res = check_frame_reprojection(
            img,
            pts,
            pose,
            intrinsics=intr,
            t_world_cam=t_wc,
            mount_offset_body_m=args.mount_xyz or (0.0, 0.0, 0.54),
            camera_pitch_rad=math.radians(args.camera_pitch_deg or 0.0),
            support_height_m=args.support_height,
            gt_world_xyz=gt_xyz,
            gt_rgb_uv=gt_uv,
            max_reproj_px=args.max_px,
            max_3d_err_m=args.max_3d_m,
            overlay_path=out_img,
        )
        results.append({"case_id": cid, **res})

    summary = {"all_go": all(r["ok"] for r in results), "results": results}
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if not summary["all_go"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
