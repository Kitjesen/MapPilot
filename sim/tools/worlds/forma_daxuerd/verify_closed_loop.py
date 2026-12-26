"""Verify 3-track parity & live MID-360 ray-mapping inside daxuerd_forma@1.0.0.

Gates:
  1. Official CatalogResolver resolves thunderv4_daxuerd_forma session (6 plan files).
  2. Static 3-track parity across Forma GLB, MuJoCo 4.1 MJCF, Semantic JSON & Nav-Truth grid.
  3. Real Thunder V4 ONNX policy drive along right-hand Eastbound bike lane with live MID-360.
  4. Vectorized 3D ray-carved occupancy map vs Nav-Truth grid consistency + 3-panel overlay PNG.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / "src"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from drivers.sim.mujoco.runtime import build_engine
from sim.catalog.resolver import CatalogResolver
from sim.compat.engine.core.engine import VelocityCommand

from .layout import WORLD_ID, WORLD_VERSION, build_world_spec, check_zero_interpenetration

SESSION_REL = Path("sim/sessions/examples/thunderv4_daxuerd_forma/session.yaml")
EXPECTED_PLANS = (
    "physics.plan.json",
    "visual.plan.json",
    "sensor.plan.json",
    "control.plan.json",
    "scenario.plan.json",
    "transport.intent.json",
)


def _parse_glb_aabbs(glb_path: Path) -> tuple[dict[str, tuple[np.ndarray, np.ndarray]], np.ndarray, np.ndarray]:
    """Read glTF 2.0 binary mesh node world AABBs converted back from Y-up to RH Z-up."""
    raw = glb_path.read_bytes()
    json_len = struct.unpack_from("<I", raw, 12)[0]
    gltf = json.loads(raw[20 : 20 + json_len].decode("utf-8"))
    accessors = gltf["accessors"]
    nodes = gltf.get("nodes", [])
    meshes = gltf.get("meshes", [])

    def _yup_to_zup(v: list[float]) -> np.ndarray:
        return np.asarray([float(v[0]), -float(v[2]), float(v[1])], dtype=np.float64)

    part_aabbs: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    all_min = np.full(3, np.inf)
    all_max = np.full(3, -np.inf)

    def _visit(idx: int, parent_t: np.ndarray) -> None:
        nonlocal all_min, all_max
        node = nodes[idx]
        t = parent_t.copy()
        if "matrix" in node:
            m = np.asarray(node["matrix"], dtype=np.float64).reshape(4, 4).T
            t = t @ m
        else:
            local = np.eye(4, dtype=np.float64)
            if "scale" in node:
                sx, sy, sz = node["scale"]
                local[0, 0], local[1, 1], local[2, 2] = sx, sy, sz
            if "rotation" in node:
                qx, qy, qz, qw = node["rotation"]
                r = np.asarray(
                    [
                        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
                    ],
                    dtype=np.float64,
                )
                local[:3, :3] = r @ local[:3, :3]
            if "translation" in node:
                local[:3, 3] = node["translation"]
            t = t @ local

        if "mesh" in node:
            mesh = meshes[node["mesh"]]
            nmin = np.full(3, np.inf)
            nmax = np.full(3, -np.inf)
            for prim in mesh.get("primitives", []):
                acc = accessors[prim["attributes"]["POSITION"]]
                b0, b1 = acc["min"], acc["max"]
                corners = np.asarray(
                    [[x, y, z, 1.0] for x in (b0[0], b1[0]) for y in (b0[1], b1[1]) for z in (b0[2], b1[2])],
                    dtype=np.float64,
                )
                world_y = (t @ corners.T).T[:, :3]
                world_z = np.stack([world_y[:, 0], -world_y[:, 2], world_y[:, 1]], axis=1)
                nmin = np.minimum(nmin, world_z.min(axis=0))
                nmax = np.maximum(nmax, world_z.max(axis=0))
            if np.isfinite(nmin).all():
                nm = node.get("name", f"node_{idx}")
                part_aabbs[nm] = (nmin, nmax)
                all_min = np.minimum(all_min, nmin)
                all_max = np.maximum(all_max, nmax)
        for ch in node.get("children", []):
            _visit(ch, t)

    scene_idx = gltf.get("scene", 0)
    for root_idx in gltf["scenes"][scene_idx]["nodes"]:
        _visit(root_idx, np.eye(4, dtype=np.float64))
    _ = _yup_to_zup
    return part_aabbs, all_min, all_max


def _yaw_from_quat_xyzw(q: np.ndarray) -> float:
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _gate1_catalog(repo_root: Path, out_dir: Path) -> dict[str, Any]:
    bundle_dir = out_dir / "resolved_bundle"
    resolver = CatalogResolver.from_repository(repo_root)
    resolved = resolver.resolve(repo_root / SESSION_REL)
    resolved.write_bundle(bundle_dir)
    missing = [name for name in EXPECTED_PLANS if not (bundle_dir / name).is_file()]
    if missing:
        raise RuntimeError(f"Resolved bundle missing plans: {missing}")
    mismatched: list[str] = []
    for name in EXPECTED_PLANS:
        doc = json.loads((bundle_dir / name).read_text(encoding="utf-8"))
        if doc.get("session_id") != "thunderv4_daxuerd_forma":
            mismatched.append(name)
    if mismatched:
        raise RuntimeError(f"Session ID mismatch in plans: {mismatched}")
    return {
        "ok": True,
        "session_id": "thunderv4_daxuerd_forma",
        "bundle_dir": str(bundle_dir),
        "plans_verified": list(EXPECTED_PLANS),
    }


def _gate2_static_parity(repo_root: Path) -> dict[str, Any]:
    pkg_dir = repo_root / "sim" / "packages" / "worlds" / WORLD_ID / WORLD_VERSION
    spec = build_world_spec()
    check_zero_interpenetration(spec, eps_m=1e-4)

    sem = json.loads((pkg_dir / "generated" / "semantic-entities.json").read_text(encoding="utf-8"))
    sem_map = {e["id"]: e for e in sem["entities"]}
    model = mujoco.MjModel.from_xml_path(str(pkg_dir / "physics" / f"{WORLD_ID}.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    glb_parts, glb_min, glb_max = _parse_glb_aabbs(pkg_dir / "visual" / f"{WORLD_ID}.glb")
    mj_min = np.full(3, np.inf)
    mj_max = np.full(3, -np.inf)
    max_part_err = 0.0
    max_pos_err = 0.0
    max_size_err = 0.0
    matched_col = 0
    missing_glb: list[str] = []

    for e in spec["entities"]:
        eid = e["id"]
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, eid)
        if gid < 0 or eid not in sem_map:
            raise RuntimeError(f"Entity missing from MJCF or semantic JSON: {eid}")
        se = sem_map[eid]
        max_pos_err = max(max_pos_err, float(np.max(np.abs(np.asarray(data.geom_xpos[gid]) - np.asarray(se["position_m"])))))
        if e["shape"] == "box":
            exp_half = 0.5 * np.asarray(se["size_m"])
            max_size_err = max(max_size_err, float(np.max(np.abs(model.geom_size[gid] - exp_half))))
            eh = exp_half
        else:
            max_size_err = max(max_size_err, abs(float(model.geom_size[gid][0]) - float(se["radius_m"])))
            max_size_err = max(max_size_err, abs(float(model.geom_size[gid][1]) - 0.5 * float(se["height_m"])))
            eh = np.asarray([se["radius_m"], se["radius_m"], 0.5 * se["height_m"]])
        gpos = np.asarray(data.geom_xpos[gid])
        mj_min = np.minimum(mj_min, gpos - eh)
        mj_max = np.maximum(mj_max, gpos + eh)
        if e["collision"]:
            if eid not in glb_parts:
                missing_glb.append(eid)
            else:
                b0, b1 = glb_parts[eid]
                max_part_err = max(
                    max_part_err,
                    float(np.max(np.abs(b0 - (gpos - eh)))),
                    float(np.max(np.abs(b1 - (gpos + eh)))),
                )
            matched_col += 1

    bbox_err = float(max(np.max(np.abs(glb_min - mj_min)), np.max(np.abs(glb_max - mj_max))))
    ok = (not missing_glb) and max_pos_err <= 1e-4 and max_size_err <= 1e-4 and max_part_err <= 0.005 and bbox_err <= 0.01
    return {
        "ok": ok,
        "zero_interpenetration_pairs": 0,
        "collision_entities_matched": matched_col,
        "missing_glb_collision_parts": missing_glb,
        "max_mjcf_vs_semantic_pos_err_m": round(max_pos_err, 6),
        "max_mjcf_vs_semantic_size_err_m": round(max_size_err, 6),
        "max_glb_vs_mjcf_part_aabb_err_m": round(max_part_err, 6),
        "max_world_bbox_err_m": round(bbox_err, 6),
        "glb_world_bbox": {"min": glb_min.round(4).tolist(), "max": glb_max.round(4).tolist()},
    }


def _draw_scan_overlay(scene: Any, scan: np.ndarray, max_points: int = 2400) -> None:
    if scan is None or len(scan) == 0:
        return
    xyz = np.asarray(scan[:, :3], dtype=np.float64)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if len(xyz) > max_points:
        xyz = xyz[np.linspace(0, len(xyz) - 1, max_points).astype(np.int64)]
    rgba = np.asarray([1.0, 0.08, 0.06, 0.72], dtype=np.float32)
    eye = np.eye(3, dtype=np.float64).reshape(-1)
    sz = np.asarray([0.018, 0.018, 0.018], dtype=np.float64)
    for pt in xyz:
        if int(scene.ngeom) >= int(scene.maxgeom):
            break
        geom = scene.geoms[int(scene.ngeom)]
        scene.ngeom += 1
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE, sz, pt, eye, rgba)


def _gate3_policy_drive(
    repo_root: Path,
    out_dir: Path,
) -> tuple[dict[str, Any], list[tuple[np.ndarray, np.ndarray]], np.ndarray]:
    mjcf_path = repo_root / "sim" / "packages" / "worlds" / WORLD_ID / WORLD_VERSION / "physics" / f"{WORLD_ID}.xml"
    engine = build_engine(
        world=mjcf_path,
        drive_mode="policy",
        start=[26.0, -4.50, 0.46],
        mujoco_memory="128M",
        mid360_samples_per_frame=20000,
        lidar_backend="mujoco_lidar",
        mujoco_lidar_backend="cpu",
        require_product_lidar_backend=True,
        initial_keyframe="v4_board_stand",
    )
    model = engine.model
    data = engine.data
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "lidar1_link_site")
    if site_id < 0:
        site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "lidar_site")

    control_dt = float(getattr(engine, "control_dt", 0.02))
    renderer = mujoco.Renderer(model, height=720, width=1280, max_geom=30000)
    scene_opt = mujoco.MjvOption()
    scene_opt.geomgroup[:] = 1
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    for _ in range(int(round(1.0 / control_dt))):
        engine.step(VelocityCommand(0.0, 0.0, 0.0))

    start_pos = np.asarray(engine.get_robot_state().position, dtype=np.float64).copy()
    traj: list[np.ndarray] = [start_pos.copy()]
    scans: list[tuple[np.ndarray, np.ndarray]] = []
    base_zs: list[float] = []
    lat_errs: list[float] = []
    contacts: list[int] = []
    frames_saved: dict[str, str] = {}

    total_steps = int(round(10.0 / control_dt))
    sample_stride = max(1, int(round(0.10 / control_dt)))
    capture_steps = {0: "mujoco_first_frame.png", total_steps // 2: "mujoco_mid_frame.png", total_steps - 1: "mujoco_end_frame.png"}

    try:
        for step in range(total_steps):
            st = engine.get_robot_state()
            pos = np.asarray(st.position, dtype=np.float64)
            yaw = _yaw_from_quat_xyzw(np.asarray(st.orientation, dtype=np.float64))
            # Pure-pursuit lateral + yaw hold keeping Thunder V4 centered inside the 1.80 m Eastbound bike lane.
            err_y = -4.50 - float(pos[1])
            desired_yaw = float(np.clip(0.55 * err_y, -0.45, 0.45))
            yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
            wz = float(np.clip(1.6 * yaw_err, -0.8, 0.8))
            engine.step(VelocityCommand(0.85, 0.0, wz))

            if step % sample_stride == 0 or step in capture_steps:
                st = engine.get_robot_state()
                pos = np.asarray(st.position, dtype=np.float64)
                traj.append(pos.copy())
                base_zs.append(float(pos[2]))
                lat_errs.append(abs(float(pos[1] - (-4.50))))
                contacts.append(int(data.ncon))
                scan = np.asarray(engine.get_lidar_points(), dtype=np.float64)
                origin = (
                    np.asarray(data.site_xpos[site_id], dtype=np.float64).copy()
                    if site_id >= 0
                    else pos + np.asarray([0.40, 0.0, 0.06], dtype=np.float64)
                )
                scans.append((origin, scan[:, :3].copy() if scan.ndim == 2 and scan.shape[1] >= 3 else np.zeros((0, 3))))

                if step in capture_steps:
                    cam.lookat[:] = [float(pos[0]) + 1.2, float(pos[1]) + 0.3, 0.45]
                    cam.distance = 4.6
                    cam.azimuth = 22.0
                    cam.elevation = -16.0
                    renderer.update_scene(data, camera=cam, scene_option=scene_opt)
                    cz = float(renderer.scene.camera[0].pos[2])
                    if cz < 0.8:
                        cam.elevation = -cam.elevation
                        renderer.update_scene(data, camera=cam, scene_option=scene_opt)
                    _draw_scan_overlay(renderer.scene, scans[-1][1])
                    rgb = renderer.render()
                    fp = out_dir / capture_steps[step]
                    cv2.imwrite(str(fp), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                    frames_saved[capture_steps[step]] = str(fp)
    finally:
        renderer.close()

    traj_arr = np.asarray(traj, dtype=np.float64)
    xy_disp = float(np.linalg.norm(traj_arr[-1, :2] - start_pos[:2]))
    total_pts = int(sum(len(pts) for _, pts in scans))
    backend_rep = engine.get_lidar_backend_report()
    ok = (
        bool(engine.has_policy)
        and xy_disp >= 5.0
        and min(base_zs) >= 0.30
        and max(lat_errs) <= 0.45
        and len(scans) >= 90
        and total_pts > 100_000
    )
    metrics = {
        "ok": ok,
        "policy_used": bool(engine.has_policy),
        "policy_class": type(engine._policy).__name__ if engine._policy else None,
        "lidar_backend": backend_rep.get("backend"),
        "start_xyz": start_pos.round(4).tolist(),
        "end_xyz": traj_arr[-1].round(4).tolist(),
        "xy_motion_m": round(xy_disp, 4),
        "base_z_min_m": round(min(base_zs), 4),
        "base_z_max_m": round(max(base_zs), 4),
        "max_abs_lat_err_m": round(max(lat_errs), 4),
        "contacts_min": min(contacts),
        "contacts_max": max(contacts),
        "scan_count": len(scans),
        "total_lidar_hits": total_pts,
        "frames": frames_saved,
    }
    return metrics, scans, traj_arr


def _gate4_raymap_consistency(
    repo_root: Path,
    out_dir: Path,
    scans: list[tuple[np.ndarray, np.ndarray]],
    traj_arr: np.ndarray,
) -> dict[str, Any]:
    grid_path = repo_root / "sim" / "packages" / "worlds" / WORLD_ID / WORLD_VERSION / "generated" / "nav_truth_grid.npz"
    zdata = np.load(grid_path)
    truth_occ = zdata["occupied"].astype(bool)
    origin = zdata["origin_m"].astype(np.float64)
    vs = float(zdata["voxel_size_m"][0])
    nx, ny, nz = truth_occ.shape

    occ_hits = np.zeros((nx, ny, nz), dtype=np.uint16)
    free_hits = np.zeros((nx, ny, nz), dtype=np.uint16)
    ground_errs: list[np.ndarray] = []

    # Subsample rays deterministically across all scans to keep carving crisp & fast.
    for s_orig, pts in scans:
        if len(pts) == 0:
            continue
        valid = np.isfinite(pts).all(axis=1)
        p = pts[valid]
        dv = p - s_orig[None, :]
        dist = np.linalg.norm(dv, axis=1)
        keep = (dist >= 0.45) & (dist <= 28.0)
        p = p[keep]
        dist = dist[keep]
        if len(p) == 0:
            continue

        # Ground Z MAE for road & bike lane hits (|y| < 5.3, z near 0).
        gm = (np.abs(p[:, 1]) < 5.3) & (np.abs(p[:, 2]) < 0.08)
        if np.any(gm):
            ground_errs.append(np.abs(p[gm, 2]))

        # Endpoint occupancy accumulation.
        idx = np.floor((p - origin[None, :]) / vs).astype(np.int32)
        inb = (idx[:, 0] >= 0) & (idx[:, 0] < nx) & (idx[:, 1] >= 0) & (idx[:, 1] < ny) & (idx[:, 2] >= 0) & (idx[:, 2] < nz)
        idx = idx[inb]
        if len(idx):
            np.add.at(occ_hits, (idx[:, 0], idx[:, 1], idx[:, 2]), 1)

        # Free-space ray carving on strided subset of rays (8 samples per ray).
        stride = max(1, len(p) // 1600)
        ps = p[::stride]
        ds = dist[::stride]
        ts = np.asarray([0.12, 0.25, 0.38, 0.50, 0.62, 0.74, 0.85, 0.92], dtype=np.float64)
        samples = s_orig[None, None, :] + (ps - s_orig[None, :])[:, None, :] * ts[None, :, None]
        # Exclude points within 0.20 m of the hit endpoint.
        ok_d = (ds[:, None] * (1.0 - ts[None, :])) >= 0.20
        samples = samples[ok_d]
        fidx = np.floor((samples - origin[None, :]) / vs).astype(np.int32)
        finb = (fidx[:, 0] >= 0) & (fidx[:, 0] < nx) & (fidx[:, 1] >= 0) & (fidx[:, 1] < ny) & (fidx[:, 2] >= 0) & (fidx[:, 2] < nz)
        fidx = fidx[finb]
        if len(fidx):
            np.add.at(free_hits, (fidx[:, 0], fidx[:, 1], fidx[:, 2]), 1)

    mapped_occ = (occ_hits >= 2) & (occ_hits.astype(np.float32) > 0.35 * free_hits.astype(np.float32))
    mapped_free = (free_hits >= 2) & (~mapped_occ)

    # 1-voxel dilation of truth_occ (+/- 1 cell in x,y,z) for quantization-fair precision check.
    truth_dil = truth_occ.copy()
    for axis in (0, 1, 2):
        prev = truth_dil.copy()
        a0 = [slice(None)] * 3
        a1 = [slice(None)] * 3
        a0[axis] = slice(1, None)
        a1[axis] = slice(None, -1)
        truth_dil[tuple(a0)] |= prev[tuple(a1)]
        truth_dil[tuple(a1)] |= prev[tuple(a0)]

    # Evaluate z >= 0.0 (indices iz >= 1) and z <= 3.8 m (indices iz < 39).
    z_lo, z_hi = 1, min(nz, 39)
    m_occ_sl = mapped_occ[:, :, z_lo:z_hi]
    occ_total = int(m_occ_sl.sum())
    occ_match = int((m_occ_sl & truth_dil[:, :, z_lo:z_hi]).sum())
    precision_pct = 100.0 * occ_match / max(1, occ_total)

    # Free corridor agreement in navigable height z ∈ [0.20, 1.50] (iz 3..16).
    mf_sl = mapped_free[:, :, 3:16]
    free_total = int(mf_sl.sum())
    free_match = int((mf_sl & (~truth_occ[:, :, 3:16])).sum())
    free_agree_pct = 100.0 * free_match / max(1, free_total)

    # Obstacle recall along the robot's traversed x-span (+/- 12 m lateral, z ∈ [0.20, 2.20]).
    x0_i = max(0, int(math.floor((float(traj_arr[:, 0].min()) - 2.0 - origin[0]) / vs)))
    x1_i = min(nx, int(math.ceil((float(traj_arr[:, 0].max()) + 12.0 - origin[0]) / vs)))
    y0_i = max(0, int(math.floor((-12.5 - origin[1]) / vs)))
    y1_i = min(ny, int(math.ceil((12.5 - origin[1]) / vs)))
    t_sub = truth_occ[x0_i:x1_i, y0_i:y1_i, 3:23]
    # Surface voxels only (adjacent to at least one empty voxel in XY).
    empty_sub = ~t_sub
    surf_sub = np.zeros_like(t_sub)
    surf_sub[1:-1, 1:-1, :] = t_sub[1:-1, 1:-1, :] & (
        empty_sub[:-2, 1:-1, :] | empty_sub[2:, 1:-1, :] | empty_sub[1:-1, :-2, :] | empty_sub[1:-1, 2:, :]
    )
    m_dil_sub = mapped_occ[x0_i:x1_i, y0_i:y1_i, 3:23].copy()
    for axis in (0, 1, 2):
        prev = m_dil_sub.copy()
        a0, a1 = [slice(None)] * 3, [slice(None)] * 3
        a0[axis], a1[axis] = slice(1, None), slice(None, -1)
        m_dil_sub[tuple(a0)] |= prev[tuple(a1)]
        m_dil_sub[tuple(a1)] |= prev[tuple(a0)]
    surf_total = int(surf_sub.sum())
    surf_hit = int((surf_sub & m_dil_sub).sum())
    recall_pct = 100.0 * surf_hit / max(1, surf_total)

    all_ge = np.concatenate(ground_errs) if ground_errs else np.zeros((1,), dtype=np.float64)
    gz_mae = float(np.mean(all_ge))

    # Render crisp 3-panel top-down diagnostic overlay (x ∈ [18, 66], y ∈ [-15, 15]).
    px0 = max(0, int((18.0 - origin[0]) / vs))
    px1 = min(nx, int((66.0 - origin[0]) / vs))
    truth_2d = truth_occ[px0:px1, :, 3:23].any(axis=2).T[::-1]
    lidar_2d = mapped_occ[px0:px1, :, 3:23].any(axis=2).T[::-1]
    free_2d = mapped_free[px0:px1, :, 3:16].any(axis=2).T[::-1]
    h, w = truth_2d.shape
    scale = 3
    panel_w, panel_h = w * scale, h * scale

    def _to_rgb(mask_a: np.ndarray, col_a: tuple[int, int, int], mask_b: np.ndarray | None = None, col_b: tuple[int, int, int] = (0, 0, 0)) -> Image.Image:
        arr = np.full((h, w, 3), (18, 22, 28), dtype=np.uint8)
        arr[free_2d] = (34, 46, 56)
        arr[mask_a] = col_a
        if mask_b is not None:
            arr[mask_b] = col_b
        return Image.fromarray(arr).resize((panel_w, panel_h), Image.Resampling.NEAREST)

    p1 = _to_rgb(truth_2d, (92, 168, 224))
    p2 = _to_rgb(lidar_2d, (244, 128, 64))
    both = truth_2d & lidar_2d
    diff_img = np.full((h, w, 3), (18, 22, 28), dtype=np.uint8)
    diff_img[free_2d] = (30, 44, 48)
    diff_img[truth_2d & (~lidar_2d)] = (66, 98, 138)
    diff_img[lidar_2d & (~truth_2d)] = (232, 68, 68)
    diff_img[both] = (72, 220, 128)
    p3 = Image.fromarray(diff_img).resize((panel_w, panel_h), Image.Resampling.NEAREST)

    # Overlay Thunder V4 path in gold on panel 3.
    dr3 = ImageDraw.Draw(p3)
    pts_px = [
        (int((pt[0] - 18.0) / vs * scale), int((h - 1 - (pt[1] - origin[1]) / vs) * scale))
        for pt in traj_arr
    ]
    if len(pts_px) >= 2:
        dr3.line(pts_px, fill=(255, 214, 72), width=3)

    canvas = Image.new("RGB", (panel_w, panel_h * 3 + 120), (12, 15, 20))
    dr = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype(r"C:\Windows\Fonts\msyhbd.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    panels = (
        (p1, "01 Nav-Truth 0.10 m 占据真值 (z=0.2..2.2 m)"),
        (p2, f"02 真实 MID-360 射线雕刻地图 ({occ_total:,} 占据体素)"),
        (p3, f"03 三轨重合对照  精度={precision_pct:.2f}%  自由走廊={free_agree_pct:.2f}%  地面MAE={gz_mae*1000:.1f}mm"),
    )
    for i, (im, lbl) in enumerate(panels):
        y0 = i * (panel_h + 40)
        dr.rectangle([0, y0, panel_w, y0 + 38], fill=(14, 18, 24))
        dr.text((16, y0 + 6), lbl, fill=(242, 245, 248), font=font)
        canvas.paste(im, (0, y0 + 40))

    overlay_path = out_dir / "topdown_3track_overlay.png"
    canvas.save(overlay_path)

    ok = precision_pct >= 97.0 and free_agree_pct >= 99.0 and gz_mae <= 0.015
    return {
        "ok": ok,
        "mapped_occupied_voxels": occ_total,
        "mapped_free_voxels": free_total,
        "lidar_surface_precision_pct": round(precision_pct, 3),
        "lidar_free_corridor_agreement_pct": round(free_agree_pct, 3),
        "ground_z_mae_m": round(gz_mae, 5),
        "ground_samples": int(len(all_ge)),
        "obstacle_surface_recall_pct": round(recall_pct, 3),
        "overlay_png": str(overlay_path),
    }


def run_verification(repo_root: Path) -> dict[str, Any]:
    repo_root = Path(repo_root).resolve()
    out_dir = repo_root / "sim" / "output" / "daxuerd_forma_closed_loop"
    out_dir.mkdir(parents=True, exist_ok=True)

    g1 = _gate1_catalog(repo_root, out_dir)
    g2 = _gate2_static_parity(repo_root)
    g3, scans, traj = _gate3_policy_drive(repo_root, out_dir)
    g4 = _gate4_raymap_consistency(repo_root, out_dir, scans, traj)

    report = {
        "world": f"{WORLD_ID}@{WORLD_VERSION}",
        "all_gates_passed": bool(g1["ok"] and g2["ok"] and g3["ok"] and g4["ok"]),
        "gate1_catalog": g1,
        "gate2_static_3track_parity": g2,
        "gate3_mujoco_policy_drive": g3,
        "gate4_mid360_raymap_consistency": g4,
        "simulation_only": True,
    }
    rep_path = out_dir / "closed_loop_report.json"
    rep_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Verify Forma Daxue Rd 3-track parity & MID-360 closed loop.")
    parser.add_argument("--repo-root", type=Path, default=ROOT)
    args = parser.parse_args()
    report = run_verification(args.repo_root)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["all_gates_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
