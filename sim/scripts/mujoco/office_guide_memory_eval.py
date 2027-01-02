#!/usr/bin/env python3
"""Full-stack MuJoCo 4.1 guide + SceneMemory + continuous waypoints eval in office_floor_3000m2.

Wires real ThunderV4 RL quadruped physics + Mid-360 raycast LiDAR (`native_dds_sensors.py`)
<-> Zenoh <-> native Rust `navd` (TopoNav3D + MPPI-3D + SCAN + waypoints)
<-> native Rust `lingtu_gateway` <-> HTTP `LingTuClient.navigation`
<-> `GuideController` + `OnlineSceneMemory` + `TemporalMemoryModule` (SQLite).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import secrets
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

import numpy as np
from sim.catalog import resolve_robot_default_policy

from decision.semantic_navigation.agentic_harness import (
    LocalNavigationScout,
    bbox_to_map_coords,
    camera_pose_from_robot,
)
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from lingtu.sdk.client import LingTuClient
from memory.modules.temporal import TemporalMemoryModule

WORLD_DIR = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2"
BASE_XML = WORLD_DIR / "physics" / "office_floor_3000m2.xml"
META_JSON = WORLD_DIR / "layout_metadata.json"
SENSOR_RUNNER = ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py"

_DEFAULT_BIN_DIRS = (
    ROOT / "build" / "cargo-target" / "release",
    Path(r"D:\inovxio\brain\lingtu-multipoint\build\cargo-target\release"),
    Path(r"D:\inovxio\brain\lingtu\build\cargo-target\release"),
    Path(r"D:\inovxio\brain\lingtu\build\cargo-target\debug"),
    Path(r"D:\inovxio\brain\lingtu\build\windows-native-dds-adapter\Release"),
    Path(r"D:\inovxio\brain\lingtu\build\mujoco_native_dds\Release"),
)


def _find_binary(name: str, fallback_dir: Path | None = None) -> Path:
    ext = ".exe" if os.name == "nt" else ""
    dirs: list[Path] = []
    if fallback_dir is not None:
        dirs.append(fallback_dir)
    dirs.extend(_DEFAULT_BIN_DIRS)
    seen: set[Path] = set()
    for base in dirs:
        if base in seen:
            continue
        seen.add(base)
        cand = base / f"{name}{ext}"
        if cand.is_file():
            return cand
    raise FileNotFoundError(f"Required native binary '{name}{ext}' not found in {dirs}")


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _http_get_json(url: str, timeout_s: float = 2.0) -> tuple[int, dict[str, Any]]:
    req = urllib.request.Request(url, method="GET")
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return resp.status, (json.loads(raw) if raw.strip() else {})
    except urllib.error.HTTPError as exc:
        return exc.code, {}


def _wait_gateway_ready(base_url: str, timeout_s: float = 30.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            code, data = _http_get_json(f"{base_url}/api/v1/health", timeout_s=2.0)
            if code == 200 and data:
                return
        except Exception:
            pass
        time.sleep(0.25)
    raise RuntimeError(f"lingtu_gateway did not become ready at {base_url} within {timeout_s}s")


def _wait_nav_ready(
    nav_status_path: Path,
    timeout_s: float = 90.0,
    procs: list[tuple[str, subprocess.Popen[Any], Any]] = (),
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        for label, proc, _ in procs:
            rc = proc.poll()
            if rc is not None:
                raise RuntimeError(f"Child process '{label}' exited early with return code {rc}")
        if nav_status_path.is_file():
            try:
                last = json.loads(nav_status_path.read_text(encoding="utf-8"))
                if (last.get("input_gate") or {}).get("ready") is True:
                    return last
            except Exception:
                pass
        time.sleep(0.25)
    raise RuntimeError(f"navd input_gate did not become ready within {timeout_s}s; last={last.get('input_gate')}")


def _build_scene_xml(scenario: str, out_xml: Path) -> Path:
    xml = BASE_XML.read_text(encoding="utf-8")
    pkg_abs = BASE_XML.parent.parent.resolve().as_posix()
    assets_abs = (BASE_XML.parent.parent / "assets").resolve().as_posix()
    xml = xml.replace('meshdir="../assets"', f'meshdir="{assets_abs}"')
    xml = xml.replace('texturedir=".."', f'texturedir="{pkg_abs}"')
    xml = xml.replace('texturedir="../textures"', f'texturedir="{pkg_abs}/textures"')
    if scenario == "blocked_skip_guide":
        barricade = (
            '    <geom name="nova_door_barricade" type="box" pos="36.0 13.5 0.70" '
            'size="1.45 0.30 0.70" rgba="0.86 0.22 0.14 1" contype="1" conaffinity="1" condim="3"/>\n'
            "  </worldbody>"
        )
        xml = xml.replace("  </worldbody>", barricade, 1)
    out_xml.write_text(xml, encoding="utf-8")
    return out_xml


def _latest_pose(motion_log_path: Path, fallback: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    if not motion_log_path.is_file():
        return fallback
    try:
        lines = motion_log_path.read_text(encoding="utf-8", errors="replace").splitlines()
        for raw in reversed(lines):
            if not raw.strip():
                continue
            row = json.loads(raw)
            yaw = float(row.get("yaw", row.get("yaw_rad", fallback[3])))
            return (float(row["x"]), float(row["y"]), float(row["z"]), yaw)
    except Exception:
        pass
    return fallback


def _motion_metrics(motion_log_path: Path) -> dict[str, Any]:
    if not motion_log_path.is_file():
        return {"samples": 0, "acceptance_contacts": 999, "total_path_xy_m": 0.0, "max_z_m": 0.0}
    rows = [json.loads(line) for line in motion_log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        return {"samples": 0, "acceptance_contacts": 999, "total_path_xy_m": 0.0, "max_z_m": 0.0}
    dist = 0.0
    contacts = 0
    contact_geoms: list[str] = []
    max_z = -999.0
    prev_xy: tuple[float, float] | None = None
    for r in rows:
        x, y, z = float(r["x"]), float(r["y"]), float(r["z"])
        max_z = max(max_z, z)
        if prev_xy is not None:
            dist += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)
        ac = r.get("acceptance_contacts") or []
        if ac:
            contacts += len(ac)
            for c in ac:
                g = str(c.get("geom") or c) if isinstance(c, dict) else str(c)
                if g not in contact_geoms:
                    contact_geoms.append(g)
    last = rows[-1]
    return {
        "samples": len(rows),
        "sim_duration_s": round(float(last.get("sim_time_s") or 0.0), 2),
        "total_path_xy_m": round(dist, 2),
        "max_z_m": round(max_z, 3),
        "end_pos": [round(float(last["x"]), 2), round(float(last["y"]), 2), round(float(last["z"]), 2)],
        "acceptance_contacts": contacts,
        "contact_geoms": contact_geoms[:10],
    }


def _camera_intrinsics(model: Any, width: int = 640, height: int = 480) -> np.ndarray:
    fovy = float(getattr(model.vis.global_, "fovy", 45.0) or 45.0)
    fy = (0.5 * height) / math.tan(math.radians(fovy * 0.5))
    return np.array(
        [[fy, 0.0, 0.5 * (width - 1)], [0.0, fy, 0.5 * (height - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


def _render_rgbd_pose(
    renderer: Any,
    data: Any,
    pose: tuple[float, float, float, float],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Render one offscreen MuJoCo 4.1 RGB-D frame and OpenCV cam_to_world matrix."""
    import cv2

    import mujoco

    x, y, z, yaw = (float(v) for v in pose[:4])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    look_dist = 3.2
    cam.lookat[:] = [x + look_dist * math.cos(yaw), y + look_dist * math.sin(yaw), max(0.55, z + 0.15)]
    cam.distance = look_dist
    cam.azimuth = math.degrees(yaw)
    cam.elevation = -8.0

    renderer.disable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    bgr = cv2.cvtColor(renderer.render().copy(), cv2.COLOR_RGB2BGR)

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    depth = renderer.render().copy()
    renderer.disable_depth_rendering()

    cam_T = camera_pose_from_robot(
        (x, y, z, yaw),
        cam_offset=(0.0, 0.0, max(0.25, 0.55 - z)),
        pitch_rad=math.radians(-8.0),
    )
    if hasattr(renderer.scene, "camera") and len(renderer.scene.camera) > 0:
        gl_cam = renderer.scene.camera[0]
        fwd = np.asarray(gl_cam.forward, dtype=np.float64)
        up_w = np.asarray(gl_cam.up, dtype=np.float64)
        fn = float(np.linalg.norm(fwd))
        if fn > 1e-6:
            fwd /= fn
            right = np.cross(fwd, up_w)
            rn = float(np.linalg.norm(right))
            if rn > 1e-6:
                right /= rn
                cam_down = np.cross(fwd, right)
                cam_down /= max(1e-8, float(np.linalg.norm(cam_down)))
                cam_T = np.eye(4, dtype=np.float64)
                cam_T[:3, :3] = np.stack([right, cam_down, fwd], axis=1)
                cam_T[:3, 3] = np.asarray(gl_cam.pos, dtype=np.float64)
    return bgr, depth, cam_T


def _find_stop_bbox(depth: np.ndarray) -> tuple[list[int], float]:
    """Select a 2D foreground object/structure bbox from a rendered stop depth map."""
    h, w = depth.shape[:2]
    x0, x1 = int(0.15 * w), int(0.85 * w)
    for y_lo, y_hi in ((0.15, 0.55), (0.22, 0.75)):
        y0, y1 = int(y_lo * h), int(y_hi * h)
        band = depth[y0:y1, x0:x1]
        fg_mask = np.isfinite(band) & (band >= 0.65) & (band <= 8.0)
        if int(np.count_nonzero(fg_mask)) >= 16:
            vals = band[fg_mask]
            d_p10 = float(np.percentile(vals, 10.0))
            ys, xs = np.nonzero(fg_mask)
            best_i = int(np.argmin(np.abs(vals - d_p10)))
            cu = x0 + int(xs[best_i])
            cv = y0 + int(ys[best_i])
            half = 60
            bx0 = max(0, min(w - 2 * half, cu - half))
            by0 = max(0, min(h - 2 * half, cv - half))
            return [bx0, by0, bx0 + 2 * half, by0 + 2 * half], d_p10
    return [w // 3, h // 3, (2 * w) // 3, (2 * h) // 3], float(np.nanmedian(depth[np.isfinite(depth)]))


def _verify_stop_bbox(frames: list[dict[str, Any]], K: np.ndarray) -> dict[str, Any]:
    """Verify bbox_to_map_coords projection on a rendered stop frame."""
    if not frames:
        return {"ok": False, "error": "no_stop_frames"}
    chosen = frames[0]
    for item in frames:
        d = item["depth"]
        h, w = d.shape[:2]
        band = d[int(0.15 * h) : int(0.55 * h), int(0.15 * w) : int(0.85 * w)]
        if int(np.count_nonzero(np.isfinite(band) & (band >= 0.65) & (band <= 8.0))) >= 16:
            chosen = item
            break

    depth = chosen["depth"]
    cam_T = chosen["cam_T"]
    pose = chosen["pose"]
    label = str(chosen["label"])
    bbox_px, _ = _find_stop_bbox(depth)
    res = bbox_to_map_coords(
        bbox_px,
        depth,
        K,
        cam_T,
        label=f"stop_{label}",
        standoff_m=0.85,
        robot_xy=(float(pose[0]), float(pose[1])),
    )
    if not res.get("ok"):
        return {"ok": False, "stop_label": label, "error": res.get("error", "projection_failed")}

    mx, my, mz = (float(v) for v in res["map_xyz"])
    gx, gy = (float(v) for v in res["goal_xy"])
    in_bounds = -2.0 <= mx <= 62.0 and -2.0 <= my <= 52.0 and -0.5 <= mz <= 4.0
    ray_d = math.dist((mx, my, mz), tuple(float(v) for v in cam_T[:3, 3]))
    fg_d = float(res["depth_m"])
    ray_ok = abs(ray_d - fg_d) <= max(0.35, 0.25 * fg_d)
    planar = math.hypot(mx - float(pose[0]), my - float(pose[1]))
    standoff_ok = (abs(math.hypot(mx - gx, my - gy) - 0.85) <= 0.05) if planar >= 0.85 else True
    return {
        "ok": bool(res.get("frame_id") == "map" and in_bounds and ray_ok and standoff_ok),
        "stop_label": label,
        "frame_id": res.get("frame_id"),
        "bbox_px": res.get("bbox_px"),
        "map_xyz": res.get("map_xyz"),
        "depth_m": res.get("depth_m"),
        "extent_m": res.get("extent_m"),
        "confidence": res.get("confidence"),
        "foreground_pixels": res.get("foreground_pixels"),
        "valid_pixels": res.get("valid_pixels"),
        "goal_xy": res.get("goal_xy"),
        "goal_yaw": res.get("goal_yaw"),
        "in_office_bounds": in_bounds,
        "ray_consistent": ray_ok,
        "standoff_ok": standoff_ok,
    }


def _render_snapshot(
    scene_xml: Path,
    poses: list[tuple[str, tuple[float, float, float, float]]],
    mem: OnlineSceneMemory,
    out_dir: Path,
    *,
    renderer: Any | None = None,
    data: Any | None = None,
    K: np.ndarray | None = None,
    ts_start: float = 1797480250.0,
    seq_start: int = 1,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Render MuJoCo 4.1 offscreen RGB-D office snapshots, surfels, and bbox/recollect checks."""
    saved: list[dict[str, Any]] = []
    if not poses:
        return saved, {"scout": {}, "bbox_to_map_check": {"ok": False}, "novel_recollection": {"ok": False}}
    import cv2

    import mujoco

    owns_renderer = renderer is None or data is None or K is None
    if owns_renderer:
        model = mujoco.MjModel.from_xml_path(str(scene_xml))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        K = _camera_intrinsics(model, width=640, height=480)
        renderer = mujoco.Renderer(model, height=480, width=640)

    scout = LocalNavigationScout(min_think_interval_s=0.5, max_think_interval_s=30.0)
    stop_frames: list[dict[str, Any]] = []
    try:
        for idx, (label, pose) in enumerate(poses):
            x, y, z, yaw = (float(v) for v in pose[:4])
            bgr, depth, cam_T = _render_rgbd_pose(renderer, data, (x, y, z, yaw))
            img_path = out_dir / f"stop_{idx + 1}.png"
            ok, buf = cv2.imencode(".png", bgr)
            if ok:
                img_path.write_bytes(buf.tobytes())
            ts_val = float(ts_start) + idx * 2.0
            snap = mem.record_snapshot(
                bgr,
                x,
                y,
                z,
                yaw,
                labels=(label,),
                ts=ts_val,
                sequence=int(seq_start) + idx,
                changed=True,
                keep_full=True,
                depth=depth,
                K=K,
                cam_to_world=cam_T,
            )
            pkt = scout.observe(
                bgr,
                depth,
                K,
                cam_T,
                robot_xy=(x, y),
                robot_z=z,
                ts=ts_val,
            )
            stop_frames.append({"label": label, "pose": (x, y, z, yaw), "depth": depth, "cam_T": cam_T})
            saved.append(
                {
                    "label": label,
                    "snapshot_id": snap.snapshot_id if snap is not None else "",
                    "image": str(img_path),
                    "depth_median_m": round(float(np.nanmedian(depth[np.isfinite(depth)])), 3),
                    "scout_should_think": pkt.should_think,
                    "scout_markers": len(pkt.markers),
                }
            )
    finally:
        if owns_renderer:
            renderer.close()

    bbox_check = _verify_stop_bbox(stop_frames, K)
    recollect_meta: dict[str, Any] = {"ok": False}
    target_site = mem._last_zone_id
    if target_site:
        novel_bgr, recollect_meta = mem.recollect_site_view(
            target_site,
            azimuth_rad=0.45,
            elevation_rad=0.35,
            distance_m=2.0,
            size=(320, 240),
        )
        if novel_bgr is not None:
            ok, buf = cv2.imencode(".png", novel_bgr)
            if ok:
                (out_dir / "recollect_novel_view.png").write_bytes(buf.tobytes())
    return saved, {
        "scout": scout.stats(),
        "bbox_to_map_check": bbox_check,
        "novel_recollection": recollect_meta,
    }


def _scenario_config(scenario: str) -> dict[str, Any]:
    if scenario == "quick_guide":
        return {
            "duration_s": 210.0,
            "start": [4.0, 4.5, 0.48],
            "start_yaw_deg": 30.0,
            "stops": [
                {"destination": "前台广场", "pass_through": True, "max_speed_mps": 1.05},
                {"destination": "咖啡茶水间", "dwell_s": 1.5, "pass_through": False, "max_speed_mps": 1.05},
                {"destination": "天际会议室", "pass_through": False, "max_speed_mps": 1.05},
            ],
            "loop_mode": "once",
            "failure_policy": "skip",
            "optimize_order": False,
            "append_stop": "研发办公区",
            "test_escort_pause_resume": True,
            "min_completed": 4,
            "expect_skipped_min": 0,
        }
    if scenario == "grand_guide":
        return {
            "duration_s": 300.0,
            "start": [4.0, 4.5, 0.48],
            "start_yaw_deg": 30.0,
            "stops": [
                {"destination": "前台广场", "pass_through": True},
                {"destination": "咖啡茶水间", "pass_through": True},
                {"destination": "研发办公区", "pass_through": True},
                {"destination": "机房坡道口", "pass_through": True},
                {"destination": "机房巡检道", "dwell_s": 2.0, "pass_through": False, "max_speed_mps": 0.75},
                {"destination": "硬件设计坊", "pass_through": True},
                {"destination": "展厅快充区", "pass_through": True},
                {"destination": "天际会议室", "pass_through": True},
            ],
            "loop_mode": "return_home",
            "failure_policy": "stop",
            "optimize_order": False,
            "append_stop": "",
            "test_escort_pause_resume": False,
            "min_completed": 9,
            "expect_skipped_min": 0,
        }
    if scenario == "blocked_skip_guide":
        return {
            "duration_s": 170.0,
            "start": [12.2, 8.8, 0.48],
            "start_yaw_deg": 0.0,
            "stops": [
                {"destination": "静思阅览室", "pass_through": False},
                {"destination": "新星会议室", "pass_through": False},
                {"destination": "天际会议室", "pass_through": True},
                {"destination": "咖啡茶水间", "pass_through": True},
            ],
            "loop_mode": "once",
            "failure_policy": "skip",
            "optimize_order": True,
            "append_stop": "",
            "test_escort_pause_resume": False,
            "min_completed": 3,
            "expect_skipped_min": 1,
        }
    raise ValueError(f"Unknown scenario: {scenario}")


def run_eval(
    scenario: str,
    *,
    map_pcd: Path,
    out_dir: Path,
    domain_id: int,
    fallback_bin_dir: Path | None,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    mem_dir = out_dir / "memory_db"
    if mem_dir.exists():
        shutil.rmtree(mem_dir, ignore_errors=True)
    mem_dir.mkdir(parents=True, exist_ok=True)
    cfg = _scenario_config(scenario)

    navd_bin = _find_binary("navd", fallback_bin_dir)
    gateway_bin = _find_binary("lingtu_gateway", fallback_bin_dir)
    publisher_bin = _find_binary("lingtu_mujoco_sensor_publisher", fallback_bin_dir)
    driver_bridge_bin = _find_binary("lingtu_mujoco_driver_bridge", fallback_bin_dir)
    policy_path = resolve_robot_default_policy(ROOT, "thunderv4@1.0.3")["artifact"]

    scene_xml = _build_scene_xml(scenario, out_dir / f"{scenario}_scene.xml")
    nav_status_path = out_dir / "nav_status.json"
    motion_log_path = out_dir / "motion.jsonl"
    sensor_report_path = out_dir / "sensor_report.json"
    complete_marker = out_dir / "motion_complete.marker"
    for p in (nav_status_path, motion_log_path, sensor_report_path, complete_marker):
        p.unlink(missing_ok=True)

    port = _free_tcp_port()
    base_url = f"http://127.0.0.1:{port}"
    boot_id = secrets.token_hex(12)
    map_dir = map_pcd.resolve().parent
    epoch_file = map_dir / ".content_epoch"
    content_epoch = int(epoch_file.read_text(encoding="utf-8").strip()) if epoch_file.is_file() else 1
    map_id = map_dir.name

    env = dict(os.environ)
    env.update(
        {
            "PYTHONUNBUFFERED": "1",
            "LINGTU_ENV": "sim",
            "LINGTU_PRODUCT": "nav",
            "LINGTU_HOST_BOOT_ID": boot_id,
            "LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan",
            "LINGTU_MAP_ID": map_id,
            "LINGTU_MAP_CONTENT_EPOCH": str(content_epoch),
            "LINGTU_MAP_FRAME": "map",
            "LINGTU_PRODUCT_SESSION_ID": f"office-guide-{scenario}-{domain_id}",
            "LINGTU_SESSION_ROOT": str(out_dir.resolve()),
        }
    )

    temporal = TemporalMemoryModule(save_dir=str(mem_dir))
    temporal.start()
    mem = OnlineSceneMemory()
    mem.use_history(temporal, f"guide-eval-{scenario}")
    mem.bind_context((boot_id, map_id, content_epoch))
    seed_stats = mem.seed_layout_metadata(META_JSON, ts=1797480000.0)

    client = LingTuClient(base_url=base_url, timeout=30.0)
    router = NarrationRouter(min_interval_s=0.0, min_move_m=0.0)
    guide = GuideController(narration_router=router, waypoints_client=client.navigation)

    import mujoco

    mj_model = mujoco.MjModel.from_xml_path(str(scene_xml))
    mj_data = mujoco.MjData(mj_model)
    mujoco.mj_forward(mj_model, mj_data)
    mj_K = _camera_intrinsics(mj_model, width=640, height=480)
    mj_renderer = mujoco.Renderer(mj_model, height=480, width=640)

    procs: list[tuple[str, subprocess.Popen[Any], Any]] = []
    captured_stop_poses: list[tuple[str, tuple[float, float, float, float]]] = []
    escort_results: dict[str, Any] = {
        "pause_accepted": False,
        "resume_accepted": False,
        "append_accepted": False,
        "reactive_qa_preserved": False,
        "qa_answers": [],
        "paused_state_observed": "",
    }
    final_mission: dict[str, Any] = {}
    dispatch_receipt: dict[str, Any] = {}
    snapshot_info: list[dict[str, Any]] = []
    online_rgbd_frames = 0
    online_snapshots_kept = 0
    online_scout_stats: dict[str, Any] = {}
    base_ts = 1797480005.0
    last_live_ts = base_ts

    def spawn(label: str, cmd: list[str], log_name: str) -> subprocess.Popen[Any]:
        fh = (out_dir / log_name).open("w", encoding="utf-8")
        proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env, cwd=str(ROOT))
        procs.append((label, proc, fh))
        return proc

    try:
        spawn(
            "navd",
            [
                str(navd_bin),
                "--control-mode", "autonomy",
                "--local-planner", "scan",
                "--domain-id", str(domain_id),
                "--map", str(map_pcd.resolve()),
                "--collision-cylinder-radius-m", "0.32",
                "--collision-cylinder-offset-m", "0.0",
                "--topo-max-iterations", "400000",
                "--topo-ground-support", "true",
                "--topo-support-height-m", "0.45",
                "--topo-support-height-tolerance-m", "0.14",
                "--topo-support-depth-cells", "2",
                "--topo-max-step-height-m", "0.25",
                "--topo-terminal-goal-xy-tolerance-m", "0.55",
                "--topo-terminal-goal-z-tolerance-m", "0.75",
                "--max-speed-mps", "1.15",
                "--max-accel-mps2", "1.2",
                "--tick-hz", "100",
                "--publish-cmd-vel", "true",
                "--check-obstacle", "true",
                "--use-traversability-cost", "false",
                "--odom-max-age-s", "0.8",
                "--tf-max-age-s", "0.8",
                "--cloud-max-age-s", "0.8",
                "--localization-health-max-age-s", "0.8",
                "--status-file", str(nav_status_path),
                "--status-s", "0.1",
            ],
            "navd.log",
        )
        spawn(
            "gateway",
            [
                str(gateway_bin),
                "--host", "127.0.0.1",
                "--port", str(port),
                "--domain-id", str(domain_id),
                "--web-dist", "-",
            ],
            "gateway.log",
        )
        sx, sy, sz = cfg["start"]
        sensor_proc = spawn(
            "sensor",
            [
                sys.executable,
                str(SENSOR_RUNNER),
                "--world", str(scene_xml),
                "--start", f"{sx},{sy},{sz}",
                "--start-yaw-deg", str(cfg["start_yaw_deg"]),
                "--start-anchor", "off",
                "--duration", str(cfg["duration_s"]),
                "--settle-s", "1.0",
                "--warmup-s", "2.0",
                "--drive-ramp-s", "0",
                "--drive-mode", "policy",
                "--policy-path", str(policy_path),
                "--command-source", "dds",
                "--driver-bridge-bin", str(driver_bridge_bin),
                "--driver-expected-host-boot-id", boot_id,
                "--driver-max-linear-mps", "1.6",
                "--driver-max-angular-rps", "2.0",
                "--driver-command-timeout-ms", "1500",
                "--driver-heartbeat-timeout-ms", "10000",
                "--driver-apply-timeout-ms", "30000",
                "--publisher-bin", str(publisher_bin),
                "--domain-id", str(domain_id),
                "--navigation-fixture",
                "--publish-odom-prior",
                "--scan-time-profile", "instantaneous",
                "--publish-hz", "10.0",
                "--imu-hz", "200.0",
                "--mid360-samples-per-frame", "3000",
                "--sim-hardware-realtime-factor", "1.0",
                "--lidar-body-name", "lidar_link",
                "--lidar-site-name", "lidar_site",
                "--mujoco-memory", "128M",
                "--motion-log", str(motion_log_path),
                "--motion-log-hz", "10.0",
                "--motion-log-lidar-points", "320",
                "--nav-status-json", str(nav_status_path),
                "--motion-complete-marker", str(complete_marker),
                "--json-out", str(sensor_report_path),
            ],
            "sensor.log",
        )

        print(f"[{scenario}] Waiting for gateway ({base_url}) & navd input_gate...", flush=True)
        _wait_gateway_ready(base_url, timeout_s=30.0)
        _wait_nav_ready(nav_status_path, timeout_s=90.0, procs=procs)
        time.sleep(3.5)

        start_pose = (float(sx), float(sy), float(sz), math.radians(float(cfg["start_yaw_deg"])))
        gstate = guide.start_tour(
            cfg["stops"],
            mem,
            start_pose,
            mode="escort",
            narration=True,
            loop_mode=cfg["loop_mode"],
            failure_policy=cfg["failure_policy"],
            optimize_order=cfg["optimize_order"],
            ts=1797480005.0,
        )
        print(f"[{scenario}] Seeded PlaceForest={seed_stats}; tour stops={len(gstate.waypoints)}", flush=True)
        dispatch_receipt = guide.dispatch_waypoints(
            body_z_offset=0.45,
            acceptance_radius_m=0.50,
            max_speed_mps=1.05,
            preview=True,
            client_id="guide_eval",
        )
        print(
            f"[{scenario}] Guide dispatch accepted={dispatch_receipt.get('accepted')} "
            f"task_id={dispatch_receipt.get('task_id')} "
            f"preview_feasible={(dispatch_receipt.get('preview') or {}).get('feasible')}",
            flush=True,
        )
        if not dispatch_receipt.get("accepted"):
            raise RuntimeError(f"Guide waypoint dispatch rejected: {dispatch_receipt}")

        did_pause_qa_resume = not bool(cfg["test_escort_pause_resume"])
        did_append = not bool(cfg["append_stop"])
        prev_completed = 0
        last_log_t = 0.0
        last_rgbd_t = -10.0
        rgbd_interval_s = 3.0
        t_start = time.monotonic()

        while sensor_proc.poll() is None:
            time.sleep(0.4)
            elapsed = time.monotonic() - t_start
            now_ts = max(last_live_ts + 0.05, base_ts + elapsed)
            last_live_ts = now_ts
            try:
                status_resp = client.navigation.waypoints_status()
            except Exception:
                continue
            mission = status_resp.get("mission") or {}
            if not mission:
                continue
            final_mission = mission
            live_pose = _latest_pose(motion_log_path, start_pose)
            prev_wp = (
                gstate.waypoints[gstate.waypoint_idx]
                if (gstate.waypoints and 0 <= gstate.waypoint_idx < len(gstate.waypoints))
                else None
            )
            guide.sync_waypoint_status(mission, robot_pose=live_pose, ts=now_ts)

            bgr = depth = cam_T = None
            cur_K = None
            if (elapsed - last_rgbd_t) >= rgbd_interval_s:
                last_rgbd_t = elapsed
                bgr, depth, cam_T = _render_rgbd_pose(mj_renderer, mj_data, live_pose)
                cur_K = mj_K
                online_rgbd_frames += 1
                active_wp = (
                    gstate.waypoints[gstate.waypoint_idx]
                    if (gstate.waypoints and 0 <= gstate.waypoint_idx < len(gstate.waypoints))
                    else None
                )
                active_lbl = (active_wp.label,) if active_wp is not None else ()
                snap = mem.record_snapshot(
                    bgr,
                    live_pose[0],
                    live_pose[1],
                    live_pose[2],
                    live_pose[3],
                    labels=active_lbl,
                    ts=now_ts,
                    sequence=online_rgbd_frames,
                    changed=False,
                    keep_full=False,
                    depth=depth,
                    K=mj_K,
                    cam_to_world=cam_T,
                )
                if snap is not None:
                    online_snapshots_kept += 1

            guide.step_escort(
                live_pose,
                ts=now_ts,
                memory=mem,
                bgr=bgr,
                depth=depth,
                K=cur_K,
                cam_to_world=cam_T,
            )

            m_state = str(mission.get("state") or "").upper()
            comp = int(mission.get("completed_waypoints") or 0)
            skip = int(mission.get("skipped_waypoints") or 0)
            if comp > prev_completed:
                stop_idx = min(len(gstate.waypoints) - 1, max(0, comp + skip - 1))
                stop_lbl = (
                    prev_wp.label
                    if prev_wp is not None
                    else (gstate.waypoints[stop_idx].label if gstate.waypoints else f"stop_{comp}")
                )
                captured_stop_poses.append((stop_lbl, live_pose))
                prev_completed = comp

            if elapsed - last_log_t >= 5.0:
                last_log_t = elapsed
                print(
                    f"[{scenario}] t={elapsed:5.1f}s state={m_state:10s} done={comp}/{mission.get('waypoint_count')} "
                    f"skip={skip} cur={mission.get('current_waypoint_id')} "
                    f"rem={float(mission.get('remaining_distance_m') or 0.0):.1f}m cues={len(gstate.cues)}",
                    flush=True,
                )

            if not did_pause_qa_resume and comp >= 1 and m_state in {"EXECUTING", "RUNNING"}:
                did_pause_qa_resume = True
                r_pause = guide.step_escort(
                    live_pose,
                    ts=now_ts + 0.1,
                    memory=mem,
                    companion_distance_m=3.8,
                )
                escort_results["pause_accepted"] = r_pause.get("pacing_action") == "pause_navigation"
                time.sleep(2.0)
                paused_resp = client.navigation.waypoints_status()
                paused_state = str((paused_resp.get("mission") or {}).get("state") or "").upper()
                escort_results["paused_state_observed"] = paused_state
                qa1 = guide.handle_reactive_qa("咖啡茶水间在哪里？", memory=mem)
                qa2 = guide.handle_reactive_qa("机房巡检道在哪里？", memory=mem)
                escort_results["qa_answers"] = [qa1.get("answer", ""), qa2.get("answer", "")]
                escort_results["reactive_qa_preserved"] = (
                    bool(qa1.get("active_task_preserved"))
                    and bool(qa2.get("active_task_preserved"))
                    and paused_state == "PAUSED"
                )
                r_resume = guide.step_escort(
                    live_pose,
                    ts=now_ts + 2.2,
                    memory=mem,
                    companion_distance_m=1.2,
                )
                last_live_ts = now_ts + 2.2
                escort_results["resume_accepted"] = r_resume.get("pacing_action") == "resume_navigation"
                print(
                    f"[{scenario}] Escort pause={escort_results['pause_accepted']} paused_state={paused_state} "
                    f"qa_ok={escort_results['reactive_qa_preserved']} resume={escort_results['resume_accepted']}",
                    flush=True,
                )

            elif not did_append and did_pause_qa_resume and comp >= 1 and m_state in {"EXECUTING", "RUNNING"}:
                did_append = True
                app_res = guide.append_stop(
                    cfg["append_stop"],
                    mem,
                    live_pose,
                    dwell_s=0.0,
                    pass_through=False,
                    body_z_offset=0.45,
                    acceptance_radius_m=0.50,
                    max_speed_mps=1.05,
                    client_id="guide_eval",
                )
                escort_results["append_accepted"] = bool(app_res.get("accepted"))
                print(
                    f"[{scenario}] Dynamic append '{cfg['append_stop']}' accepted={escort_results['append_accepted']}",
                    flush=True,
                )

            if m_state in {"SUCCEEDED", "FAILED", "CANCELLED"}:
                print(f"[{scenario}] Terminal state={m_state} done={comp} skip={skip} cues={len(gstate.cues)}", flush=True)
                time.sleep(1.2)
                complete_marker.write_text(json.dumps({"state": m_state, "completed": comp}), encoding="utf-8")
                break
            if elapsed > cfg["duration_s"] + 15.0:
                print(f"[{scenario}] Wall timeout reached ({elapsed:.1f}s)", flush=True)
                break

        online_scout_stats = guide.scout.stats()

        try:
            sensor_proc.wait(timeout=15.0)
        except subprocess.TimeoutExpired:
            sensor_proc.terminate()
            sensor_proc.wait(timeout=5.0)

        # Capture real MuJoCo 4.1 RGB-D snapshots and bbox_to_map check at visited guide stops.
        if not captured_stop_poses:
            captured_stop_poses.append(("前台广场", start_pose))
        snapshot_info, visual_2026 = _render_snapshot(
            scene_xml,
            captured_stop_poses[:4],
            mem,
            out_dir,
            renderer=mj_renderer,
            data=mj_data,
            K=mj_K,
            ts_start=last_live_ts + 2.0,
            seq_start=online_rgbd_frames + 1,
        )
        visual_2026["online_rgbd_frames"] = online_rgbd_frames
        visual_2026["online_snapshots_kept"] = online_snapshots_kept
        visual_2026["online_scout"] = online_scout_stats
        mem.finish_visit()
    finally:
        mj_renderer.close()
        for _, proc, fh in reversed(procs):
            if proc.poll() is None:
                try:
                    proc.terminate()
                    proc.wait(timeout=4.0)
                except Exception:
                    try:
                        proc.kill()
                    except Exception:
                        pass
            try:
                fh.close()
            except Exception:
                pass
        temporal.stop()

    # Cross-restart SQLite recall verification with fresh memory instance.
    temporal2 = TemporalMemoryModule(save_dir=str(mem_dir))
    temporal2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(temporal2, "guide-eval-restart")
        mem2.bind_context(("restart-boot", map_id, content_epoch))
        q_board = mem2.query_places("天际会议室", limit=1)
        q_cafe = mem2.query_places("咖啡茶水间", limit=1)
        q_srv = mem2.query_places("机房巡检道", limit=1)
        saved_views = temporal2.store.load_views(map_id, content_epoch, limit=16)
        saved_zone_obs = temporal2.store.load_zone_observations(map_id, content_epoch)
        saved_events = temporal2.store.load_episodic_events(map_id, content_epoch)
        recall_cafe = mem2.recall("咖啡茶水间")
        restart_ok = (
            bool(q_board and q_board[0]["name"] == "天际会议室")
            and bool(q_cafe and q_cafe[0]["name"] == "咖啡茶水间")
            and bool(q_srv and abs(float(q_srv[0].get("z", 0.0)) - 0.12) < 1e-3)
            and len(saved_views) >= 1
            and len(saved_zone_obs) >= 1
            and len(saved_events) >= 1
        )
        restart_check = {
            "ok": restart_ok,
            "boardroom_hit": bool(q_board),
            "cafe_hit": bool(q_cafe),
            "server_aisle_z": float(q_srv[0].get("z", -1.0)) if q_srv else None,
            "persisted_snapshots": len(saved_views),
            "persisted_zone_observations": len(saved_zone_obs),
            "persisted_episodic_events": len(saved_events),
            "recall_cafe_views": len(recall_cafe.get("views") or ()),
        }
    finally:
        temporal2.stop()

    motion = _motion_metrics(motion_log_path)
    m_state = str(final_mission.get("state") or "").upper()
    comp = int(final_mission.get("completed_waypoints") or 0)
    skip = int(final_mission.get("skipped_waypoints") or 0)
    narration_cues = [c.to_dict() for c in gstate.cues]
    escort_gate = (
        (
            escort_results["pause_accepted"]
            and escort_results["resume_accepted"]
            and escort_results["reactive_qa_preserved"]
        )
        if cfg["test_escort_pause_resume"]
        else True
    )
    append_gate = escort_results["append_accepted"] if cfg["append_stop"] else True
    false_receding_alerts = sum(1 for a in gstate.critic_alerts if a.kind == "target_receding")
    receding_gate = false_receding_alerts == 0
    bbox_check = visual_2026.get("bbox_to_map_check") or {}
    passed = (
        m_state == "SUCCEEDED"
        and comp >= int(cfg["min_completed"])
        and skip >= int(cfg["expect_skipped_min"])
        and int(motion.get("acceptance_contacts", 999)) == 0
        and escort_gate
        and append_gate
        and receding_gate
        and len(narration_cues) >= 2
        and len(snapshot_info) >= 1
        and online_rgbd_frames >= 1
        and int(online_scout_stats.get("steps", 0)) >= 1
        and bool(bbox_check.get("ok"))
        and bool((visual_2026.get("novel_recollection") or {}).get("ok"))
        and bool(restart_check["ok"])
    )
    report = {
        "scenario": scenario,
        "passed": passed,
        "mission_state": m_state,
        "completed_waypoints": comp,
        "skipped_waypoints": skip,
        "false_receding_alerts": false_receding_alerts,
        "online_rgbd_frames": online_rgbd_frames,
        "online_snapshots_kept": online_snapshots_kept,
        "online_scout": online_scout_stats,
        "bbox_to_map_check": bbox_check,
        "seed_stats": seed_stats,
        "dispatch_preview_feasible": (dispatch_receipt.get("preview") or {}).get("feasible"),
        "escort": escort_results,
        "metacognition_stats": guide.metacognition.stats(now_ts=max(last_live_ts + 20.0, 1797480200.0)),
        "frontier_2026": visual_2026,
        "narration_count": len(narration_cues),
        "narration_cues": narration_cues,
        "rgb_snapshots_ingested": len(snapshot_info),
        "snapshots": snapshot_info,
        "post_restart_recall_ok": bool(restart_check["ok"]),
        "post_restart_check": restart_check,
        "motion": motion,
    }
    (out_dir / "guide_eval_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=["quick_guide", "grand_guide", "blocked_skip_guide"],
        default="quick_guide",
    )
    parser.add_argument("--map-pcd", type=Path, required=True)
    parser.add_argument("--out-root", type=Path, required=True)
    parser.add_argument("--domain-id", type=int, default=231)
    parser.add_argument("--fallback-bin-dir", type=Path, default=None)
    args = parser.parse_args()

    res = run_eval(
        args.scenario,
        map_pcd=args.map_pcd,
        out_dir=args.out_root / args.scenario,
        domain_id=args.domain_id,
        fallback_bin_dir=args.fallback_bin_dir,
    )
    print(
        f"=== GUIDE EVAL {args.scenario}: passed={res['passed']} state={res['mission_state']} "
        f"done={res['completed_waypoints']} skip={res['skipped_waypoints']} "
        f"contacts={res['motion'].get('acceptance_contacts')} cues={res['narration_count']} "
        f"snaps={res['rgb_snapshots_ingested']} restart_ok={res['post_restart_recall_ok']} ===",
        flush=True,
    )
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
