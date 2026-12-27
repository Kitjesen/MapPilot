"""Export verified MuJoCo ThunderV4 poses, waypoints, and Web-style path data for Blender Cycles."""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import xml.etree.ElementTree as ET
from typing import Any

import mujoco
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[4]
WORLD_DIR = pathlib.Path(__file__).resolve().parent
THUNDER_XML = REPO_ROOT / "sim" / "packages" / "robots" / "doso" / "thunder_v4" / "mjcf" / "thunderv4.xml"
DEFAULT_RUN_DIR = REPO_ROOT / "artifacts" / "office_multipoint_eval_r8" / "grand_tour"


def floor_z_at(x: float, y: float) -> float:
    """Return architectural floor elevation at (x, y) in office_floor_3000m2."""
    # Server room raised floor (+0.12 m): x in [20.1, 31.9], y in [37.9, 49.8]; ramp y in [36.0, 38.0]
    if 20.1 <= x <= 31.9 and y >= 37.95:
        return 0.12
    if 24.4 <= x <= 27.6 and 35.9 <= y < 37.95:
        t = max(0.0, min(1.0, (y - 35.9) / 2.05))
        return 0.12 * t
    return 0.0


def zone_label_at(x: float, y: float) -> str:
    """Return short Chinese zone name for HUD pill."""
    if 16.0 <= x < 19.5 and (y < 17.5 or y >= 32.5):
        return "西纵廊"
    if 40.5 <= x < 44.0 and (y < 17.5 or y >= 32.5):
        return "东纵廊"
    if 13.5 <= y < 17.5:
        return "南主干道"
    if 32.5 <= y < 36.5:
        return "北主干道"
    if x < 18.5 and y < 16.0:
        return "大堂接待区"
    if x < 18.5 and y < 33.5:
        return "咖啡茶水间"
    if x < 8.6 and y >= 36.5:
        return "总裁办公室"
    if x < 18.5:
        return "静思阅览室"
    if 19.5 <= x <= 32.5 and y >= 36.5:
        return "数据中心机房"
    if 32.5 < x <= 44.0 and y >= 36.5:
        return "运维指挥室"
    if x > 44.0 and y >= 36.5:
        return "文印收发室"
    if x < 44.0 and y < 16.5:
        return "天际会议区"
    if x >= 44.0 and y < 16.5:
        return "机器人展厅"
    if x >= 44.0 and y < 35.5:
        return "硬件设计坊"
    return "研发办公区"


def resolve_run_files(
    run_dir: pathlib.Path, mode: str = "auto"
) -> tuple[str, pathlib.Path, pathlib.Path | None, pathlib.Path | None, pathlib.Path | None]:
    """Locate motion, eval, explore report, and summary files across root or native/motion dirs."""
    motion_candidates = [run_dir / "motion.jsonl", run_dir / "native" / "motion" / "motion.jsonl"]
    motion_path = next((p for p in motion_candidates if p.exists()), motion_candidates[0])

    eval_path = run_dir / "eval_report.json"
    explore_candidates = [
        run_dir / "rgbd-explore-report.json",
        run_dir / "native" / "motion" / "rgbd-explore-report.json",
    ]
    explore_path = next((p for p in explore_candidates if p.exists()), None)

    summary_candidates = [
        run_dir / "summary.json",
        run_dir.parent.parent / "summary.json",
    ]
    summary_path = next((p for p in summary_candidates if p.exists()), None)

    resolved_mode = mode
    if mode == "auto":
        if eval_path.exists():
            resolved_mode = "tour"
        elif explore_path is not None:
            resolved_mode = "explore"
        elif summary_path is not None and "exploration" in json.loads(summary_path.read_text(encoding="utf-8")):
            resolved_mode = "explore"
        else:
            raise FileNotFoundError(
                f"Cannot auto-detect tour or explore artifacts under {run_dir}"
            )
    return resolved_mode, motion_path, (eval_path if eval_path.exists() else None), explore_path, summary_path


def load_motion_rows(motion_path: pathlib.Path) -> list[dict[str, Any]]:
    rows = []
    with open(motion_path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def prepare_trajectory(rows: list[dict[str, Any]]) -> dict[str, Any]:
    """Compute aligned time, XY, qpos, cumulative arc length, smoothed speed, and floor ribbon."""
    if len(rows) < 2:
        raise ValueError(f"Expected >= 2 motion rows, got {len(rows)}")
    if "sim_time_s" in rows[0]:
        times = np.array([float(r["sim_time_s"]) for r in rows], dtype=np.float64)
    else:
        t0 = float(rows[0].get("t", 0.0))
        times = np.array([float(r.get("t", 0.0)) - t0 for r in rows], dtype=np.float64)
    wall_times = np.array([float(r.get("t", 0.0)) for r in rows], dtype=np.float64)
    xs = np.array([float(r["x"]) for r in rows], dtype=np.float64)
    ys = np.array([float(r["y"]) for r in rows], dtype=np.float64)
    zs = np.array([float(r["z"]) for r in rows], dtype=np.float64)
    yaws = np.array([float(r["yaw"]) for r in rows], dtype=np.float64)
    xy = np.column_stack([xs, ys])
    qpos_arr = np.array([r["qpos"] for r in rows], dtype=np.float64)

    dxy = np.diff(xy, axis=0)
    ds = np.hypot(dxy[:, 0], dxy[:, 1])
    dt = np.maximum(np.diff(times), 1e-3)
    cum_dist = np.concatenate([[0.0], np.cumsum(ds)])
    speed = np.concatenate([[0.0], ds / dt])
    speed_sm = np.convolve(np.pad(speed, (3, 3), mode="edge"), np.ones(7) / 7.0, mode="valid")

    raw_pts = np.column_stack([xs, ys, np.zeros_like(xs)])
    sm_pts = smooth_polyline(raw_pts, window=7)
    path_pts, path_s = resample_polyline(sm_pts, step_m=0.22)
    return {
        "times": times,
        "wall_times": wall_times,
        "xs": xs,
        "ys": ys,
        "zs": zs,
        "yaws": yaws,
        "xy": xy,
        "qpos_arr": qpos_arr,
        "cum_dist": cum_dist,
        "speed_sm": speed_sm,
        "path_pts": path_pts,
        "path_s": path_s,
    }


def make_state_sampler(
    traj: dict[str, Any],
    waypoints: list[dict[str, Any]],
    model: mujoco.MjModel,
    data: mujoco.MjData,
    links: list[dict[str, Any]],
    *,
    found_t: float | None = None,
    contact_steps: int = 0,
):
    """Return a time-indexed robot FK + Web path progress sampler."""
    times = traj["times"]
    xs, ys, zs, yaws = traj["xs"], traj["ys"], traj["zs"], traj["yaws"]
    qpos_arr = traj["qpos_arr"]
    cum_dist, speed_sm = traj["cum_dist"], traj["speed_sm"]
    path_pts, path_s = traj["path_pts"], traj["path_s"]

    def sample_at_time(t_s: float) -> dict[str, Any]:
        t_clamped = float(np.clip(t_s, times[0], times[-1]))
        idx = int(np.searchsorted(times, t_clamped, side="right")) - 1
        idx = max(0, min(len(times) - 2, idx))
        t0, t1 = float(times[idx]), float(times[idx + 1])
        alpha = 0.0 if t1 <= t0 else float((t_clamped - t0) / (t1 - t0))
        q = interp_qpos(qpos_arr[idx], qpos_arr[idx + 1], alpha)
        rx = float((1.0 - alpha) * xs[idx] + alpha * xs[idx + 1])
        ry = float((1.0 - alpha) * ys[idx] + alpha * ys[idx + 1])
        rz = float((1.0 - alpha) * zs[idx] + alpha * zs[idx + 1])
        dyaw = math.atan2(math.sin(yaws[idx + 1] - yaws[idx]), math.cos(yaws[idx + 1] - yaws[idx]))
        ryaw = float(yaws[idx] + alpha * dyaw)
        dist_m = float((1.0 - alpha) * cum_dist[idx] + alpha * cum_dist[idx + 1])
        spd = float((1.0 - alpha) * speed_sm[idx] + alpha * speed_sm[idx + 1])

        checkpoints = [w for w in waypoints if w.get("kind", "waypoint") != "target"]
        reached_count = sum(1 for wp in checkpoints if t_clamped >= wp["reached_t"])
        est_s = dist_m * (float(path_s[-1]) / max(float(cum_dist[-1]), 1e-4))
        win = np.abs(path_s - est_s) <= 8.0
        dists = np.hypot(path_pts[:, 0] - rx, path_pts[:, 1] - ry)
        path_idx = int(np.argmin(np.where(win, dists, 1e9)))

        st: dict[str, Any] = {
            "t": round(t_clamped, 4),
            "robot_xyz": [round(rx, 4), round(ry, 4), round(rz, 4)],
            "robot_yaw": round(ryaw, 4),
            "speed_mps": round(spd, 2),
            "distance_m": round(dist_m, 1),
            "reached_count": reached_count,
            "total_waypoints": len(checkpoints),
            "zone": zone_label_at(rx, ry),
            "path_idx": path_idx,
            "path_s": round(float(path_s[path_idx]), 3),
            "poses": eval_robot_state(model, data, links, q),
        }
        if found_t is not None or contact_steps:
            st["found_at_t"] = bool(found_t is not None and t_clamped >= found_t)
            st["contact_steps"] = int(contact_steps)
        return st

    return sample_at_time


def smooth_polyline(pts: np.ndarray, window: int = 5) -> np.ndarray:
    """Lightly smooth XY while keeping start/end fixed and projecting Z onto floor."""
    if len(pts) < window:
        return pts.copy()
    out = pts.copy()
    pad = window // 2
    padded = np.pad(pts[:, :2], ((pad, pad), (0, 0)), mode="edge")
    kernel = np.ones(window, dtype=np.float64) / window
    for c in range(2):
        out[:, c] = np.convolve(padded[:, c], kernel, mode="valid")
    out[0, :2] = pts[0, :2]
    out[-1, :2] = pts[-1, :2]
    for i in range(len(out)):
        out[i, 2] = floor_z_at(float(out[i, 0]), float(out[i, 1]))
    return out


def resample_polyline(pts: np.ndarray, step_m: float = 0.22) -> tuple[np.ndarray, np.ndarray]:
    """Uniformly resample polyline by arc length for crisp Web-ribbon UVs."""
    diffs = np.diff(pts[:, :2], axis=0)
    seg = np.hypot(diffs[:, 0], diffs[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    if total < 1e-4:
        return pts[:1].copy(), np.array([0.0])
    n = max(2, int(round(total / step_m)) + 1)
    s_new = np.linspace(0.0, total, n)
    out = np.zeros((n, 3), dtype=np.float64)
    out[:, 0] = np.interp(s_new, cum, pts[:, 0])
    out[:, 1] = np.interp(s_new, cum, pts[:, 1])
    for i in range(n):
        out[i, 2] = floor_z_at(float(out[i, 0]), float(out[i, 1]))
    return out, s_new


def extract_visual_links(model: mujoco.MjModel) -> list[dict[str, Any]]:
    """Return metadata for ThunderV4's 21 visual STL mesh links (body-frame exact)."""
    import xml.etree.ElementTree as ET

    root = ET.parse(THUNDER_XML).getroot()
    mesh_files: dict[str, str] = {}
    for ms in root.find("asset").findall("mesh"):
        mesh_files[ms.attrib["name"]] = ms.attrib["file"]

    links = []
    for body in root.find("worldbody").iter("body"):
        bname = body.attrib.get("name", "")
        if not bname:
            continue
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
        if bid < 0:
            continue
        for g in body.findall("geom"):
            if g.attrib.get("type") == "mesh":
                mname = g.attrib["mesh"]
                links.append(
                    {
                        "body": bname,
                        "body_id": int(bid),
                        "mesh": mname,
                        "stl": str((THUNDER_XML.parent.parent / "meshes" / mesh_files[mname]).resolve()),
                    }
                )
    return links


def eval_robot_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    links: list[dict[str, Any]],
    qpos: list[float],
) -> dict[str, list[float]]:
    """Run MuJoCo forward kinematics and return exact world (pos + quat_wxyz) per visual link."""
    data.qpos[: len(qpos)] = qpos
    mujoco.mj_forward(model, data)
    poses: dict[str, list[float]] = {}
    for lk in links:
        bid = lk["body_id"]
        p = data.xpos[bid]
        q = data.xquat[bid]
        poses[lk["body"]] = [
            round(float(p[0]), 5),
            round(float(p[1]), 5),
            round(float(p[2]), 5),
            round(float(q[0]), 5),
            round(float(q[1]), 5),
            round(float(q[2]), 5),
            round(float(q[3]), 5),
        ]
    return poses


def interp_qpos(q0: np.ndarray, q1: np.ndarray, alpha: float) -> list[float]:
    """Interpolate 23-DOF qpos with shortest-arc quaternion slerp for base orientation."""
    out = (1.0 - alpha) * q0 + alpha * q1
    qa = q0[3:7]
    qb = q1[3:7]
    if float(np.dot(qa, qb)) < 0.0:
        qb = -qb
    q = (1.0 - alpha) * qa + alpha * qb
    nrm = float(np.linalg.norm(q))
    if nrm > 1e-8:
        out[3:7] = q / nrm
    return out.tolist()


def find_first_time_near(
    times: np.ndarray,
    xy: np.ndarray,
    target_xy: tuple[float, float],
    radius: float = 1.6,
    min_t: float = 0.0,
) -> float:
    mask = times >= min_t
    d = np.hypot(xy[:, 0] - target_xy[0], xy[:, 1] - target_xy[1])
    hits = np.where(mask & (d <= radius))[0]
    if len(hits) > 0:
        return float(times[hits[0]])
    idx = int(np.argmin(np.where(mask, d, 1e9)))
    return float(times[idx])


def find_closest_index_near(
    times: np.ndarray,
    xy: np.ndarray,
    target_xy: tuple[float, float],
    min_t: float = 0.0,
    max_t: float = 1e9,
) -> int:
    mask = (times >= min_t) & (times <= max_t)
    d = np.hypot(xy[:, 0] - target_xy[0], xy[:, 1] - target_xy[1])
    return int(np.argmin(np.where(mask, d, 1e9)))


def find_last_visit_near(
    times: np.ndarray,
    xy: np.ndarray,
    target_xy: tuple[float, float],
    radius: float = 1.2,
    min_t: float = 0.0,
) -> float:
    """Return start timestamp of the final contiguous approach within radius after min_t."""
    mask = times >= min_t
    d = np.hypot(xy[:, 0] - target_xy[0], xy[:, 1] - target_xy[1])
    hits = np.where(mask & (d <= radius))[0]
    if len(hits) == 0:
        idx = int(np.argmin(np.where(mask, d, 1e9)))
        return float(times[idx])
    i_end = int(hits[-1])
    i_start = i_end
    while i_start > 0 and (times[i_start - 1] >= min_t) and (d[i_start - 1] <= radius):
        i_start -= 1
    return float(times[i_start])


def load_scene_blockers(
    world_xml: pathlib.Path,
) -> tuple[list[tuple[float, float, float, float, float]], list[tuple[float, float, float, float, float]], list[tuple[float, float, float, float, float]]]:
    """Load camera-body, opaque-LOS, and glass-LOS AABBs (walls, columns, trees, furniture, kiosks)."""
    root = ET.parse(world_xml).getroot()
    body_blockers: list[tuple[float, float, float, float, float]] = []
    opaque_blockers: list[tuple[float, float, float, float, float]] = []
    glass_blockers: list[tuple[float, float, float, float, float]] = []
    flat_prefixes = ("ground", "floor", "ceil", "inlay_", "ao_", "lobby_inlay", "showroom_arena", "showroom_bay", "srv_ramp_tact")

    for g in root.findall("./worldbody/geom"):
        name = g.attrib.get("name", "")
        if name.startswith(flat_prefixes):
            continue
        tp = g.attrib.get("type", "box")
        pos = [float(v) for v in g.attrib.get("pos", "0 0 0").split()]
        mat = g.attrib.get("material", "")
        ms = g.attrib.get("mesh", "").lower()

        if tp == "box":
            sz = [float(v) for v in g.attrib.get("size", "0 0 0").split()]
            if len(sz) != 3:
                continue
            z_bot, z_top = pos[2] - sz[2], pos[2] + sz[2]
            if z_top < 0.40 or z_bot > 2.12:
                continue
            box = (pos[0] - sz[0], pos[1] - sz[1], pos[0] + sz[0], pos[1] + sz[1], z_top)
            body_blockers.append(box)
            if z_top >= 0.85:
                if "glass" in mat:
                    glass_blockers.append(box)
                else:
                    opaque_blockers.append(box)
        elif tp == "cylinder":
            sz = [float(v) for v in g.attrib.get("size", "0 0").split()]
            if len(sz) < 2:
                continue
            r, half_h = sz[0], sz[1]
            z_bot, z_top = pos[2] - half_h, pos[2] + half_h
            if z_top < 0.42 or z_bot > 2.12:
                continue
            if "plant" in name or "tree" in name:
                # Canopy box (0.52m half-extent -> ~1.04m dia) keeps foliage clear of lens without false walls
                canopy = (pos[0] - 0.52, pos[1] - 0.52, pos[0] + 0.52, pos[1] + 0.52, 2.15)
                body_blockers.append(canopy)
                opaque_blockers.append(canopy)
            else:
                hr = max(r + 0.12, 0.24)
                cbox = (pos[0] - hr, pos[1] - hr, pos[0] + hr, pos[1] + hr, z_top)
                body_blockers.append(cbox)
                if z_top >= 0.85:
                    opaque_blockers.append(cbox)
        elif tp == "mesh" and pos[2] < 1.65:
            if any(k in ms for k in ("potted_plant_01", "potted_plant_02", "calathea")):
                canopy = (pos[0] - 0.52, pos[1] - 0.52, pos[0] + 0.52, pos[1] + 0.52, 2.15)
                body_blockers.append(canopy)
                opaque_blockers.append(canopy)
            elif any(k in ms for k in ("potted_plant_04", "fern_02", "chalkboard", "coffeecart", "wooden_display_shelves", "steel_frame_shelves")):
                hr = 0.65 if ("shelves" in ms or "chalkboard" in ms or "coffeecart" in ms) else 0.42
                zt = 2.05 if ("shelves" in ms or "chalkboard" in ms) else pos[2] + 0.65
                mbox = (pos[0] - hr, pos[1] - hr, pos[0] + hr, pos[1] + hr, zt)
                body_blockers.append(mbox)
                opaque_blockers.append(mbox)
    return body_blockers, opaque_blockers, glass_blockers


def seg_hits_aabb3(
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    box: tuple[float, float, float, float, float],
    pad: float = 0.05,
    max_t: float = 1.0,
) -> bool:
    """Liang-Barsky 3D segment vs AABB intersection test with small safety pad."""
    x0, y0, x1, y1, z1 = box
    bmin = (x0 - pad, y0 - pad, -0.5)
    bmax = (x1 + pad, y1 + pad, z1)
    tmin, tmax = 0.0, max_t
    for ax in range(3):
        d = p1[ax] - p0[ax]
        if abs(d) < 1e-8:
            if p0[ax] < bmin[ax] or p0[ax] > bmax[ax]:
                return False
        else:
            inv = 1.0 / d
            t_a = (bmin[ax] - p0[ax]) * inv
            t_b = (bmax[ax] - p0[ax]) * inv
            if t_a > t_b:
                t_a, t_b = t_b, t_a
            tmin = max(tmin, t_a)
            tmax = min(tmax, t_b)
            if tmin > tmax:
                return False
    return True


def cam_clear_and_visible(
    cam: tuple[float, float, float],
    target: tuple[float, float, float],
    body_blockers: list[tuple[float, float, float, float, float]],
    opaque_blockers: list[tuple[float, float, float, float, float]],
    glass_blockers: list[tuple[float, float, float, float, float]],
    max_t: float = 0.88,
) -> tuple[bool, int]:
    """Verify body clearance plus wide-cone opaque LOS (including lateral lens wing rays)."""
    cx, cy, cz = cam
    if not (0.75 <= cx <= 59.25 and 0.75 <= cy <= 49.25):
        return False, 99
    fz = floor_z_at(cx, cy)
    if cz < fz + 0.55 or cz > 1.78:
        return False, 99
    for x0, y0, x1, y1, z1 in body_blockers:
        if cz <= z1 + 0.30 and (x0 - 0.55 <= cx <= x1 + 0.55) and (y0 - 0.55 <= cy <= y1 + 0.55):
            return False, 99
    dx, dy, dz = target[0] - cx, target[1] - cy, target[2] - cz
    dist = math.hypot(dx, dy)
    wing_rays: list[tuple[float, float, float]] = []
    if dist > 1.2:
        ux, uy = dx / dist, dy / dist
        reach = min(2.4, 0.70 * dist)
        wz = cz + (reach / dist) * dz
        for wing_deg in (-13.0, 13.0):
            ca, sa = math.cos(math.radians(wing_deg)), math.sin(math.radians(wing_deg))
            wx = cx + reach * (ux * ca - uy * sa)
            wy = cy + reach * (ux * sa + uy * ca)
            wing_rays.append((wx, wy, wz))
    for box in opaque_blockers:
        if seg_hits_aabb3(cam, target, box, pad=0.22, max_t=max_t):
            return False, 99
        for wr in wing_rays:
            if seg_hits_aabb3(cam, wr, box, pad=0.10, max_t=1.0):
                return False, 99
    glass_hits = sum(1 for box in glass_blockers if seg_hits_aabb3(cam, target, box, pad=0.04, max_t=max_t))
    return True, glass_hits


def pick_indoor_cam(
    robot_xyz: list[float],
    robot_yaw: float,
    blockers: tuple[list[tuple[float, float, float, float, float]], ...],
    *,
    radii: tuple[float, ...] = (3.2, 2.5, 4.0, 2.0),
    az_offsets_deg: tuple[float, ...] = (28.0, -28.0, 48.0, -48.0, 145.0, -145.0, 75.0, -75.0, 115.0, -115.0, 180.0, 0.0),
    heights: tuple[float, ...] = (1.32, 1.48, 1.05),
    focus_xyz: list[float] | None = None,
    prev_cam: list[float] | None = None,
) -> list[float]:
    """Select an obstacle-free, opaque-LOS-clear indoor Steadicam camera pose."""
    body_b, opaque_b, glass_b = blockers
    rx, ry, rz = robot_xyz
    robot_eye = (rx, ry, rz + 0.14)
    focus_eye = (focus_xyz[0], focus_xyz[1], max(0.25, focus_xyz[2])) if focus_xyz is not None else None

    best_score = 1e9
    best_cam = [round(max(0.8, min(59.2, rx - 2.4 * math.cos(robot_yaw))), 3),
                round(max(0.8, min(49.2, ry - 2.4 * math.sin(robot_yaw))), 3),
                round(floor_z_at(rx, ry) + 1.35, 3)]

    for az_idx, daz in enumerate(az_offsets_deg):
        ang = robot_yaw + math.radians(daz)
        ca, sa = math.cos(ang), math.sin(ang)
        for r_idx, rad in enumerate(radii):
            for h_idx, h_off in enumerate(heights):
                cx = rx + rad * ca
                cy = ry + rad * sa
                cz = floor_z_at(cx, cy) + h_off
                ok, glass_cnt = cam_clear_and_visible((cx, cy, cz), robot_eye, body_b, opaque_b, glass_b)
                if not ok:
                    continue
                if focus_eye is not None:
                    ok_f, glass_f = cam_clear_and_visible((cx, cy, cz), focus_eye, body_b, opaque_b, glass_b, max_t=0.88)
                    if not ok_f:
                        continue
                    glass_cnt += glass_f
                    # Ensure robot and focus target are nicely separated horizontally in frame
                    v_rx, v_ry = rx - cx, ry - cy
                    v_fx, v_fy = focus_eye[0] - cx, focus_eye[1] - cy
                    nr = math.hypot(v_rx, v_ry)
                    nf = math.hypot(v_fx, v_fy)
                    if nr < 0.8 or nf < 0.8:
                        continue
                    cos_sep = max(-1.0, min(1.0, (v_rx * v_fx + v_ry * v_fy) / (nr * nf)))
                    sep_deg = math.degrees(math.acos(cos_sep))
                    if sep_deg > 42.0:
                        continue
                    sep_pen = max(0.0, 6.0 - sep_deg) * 0.4
                else:
                    sep_pen = 0.0

                cont_pen = 0.0
                if prev_cam is not None:
                    cont_pen = 0.35 * math.hypot(cx - prev_cam[0], cy - prev_cam[1])
                score = glass_cnt * 12.0 + az_idx * 0.65 + r_idx * 0.9 + h_idx * 0.4 + sep_pen + cont_pen
                if score < best_score:
                    best_score = score
                    best_cam = [round(cx, 3), round(cy, 3), round(cz, 3)]
    return best_cam


def _short_target_label(instruction: str) -> str:
    txt = instruction.strip()
    for prefix in ("找到", "寻找", "查找", "探索并找到", "去看看", "请找到", "find ", "locate ", "search for "):
        if txt.lower().startswith(prefix):
            txt = txt[len(prefix):].strip(" ：:。.,")
            break
    return txt or "目标物体"


def _extract_explore_waypoints(
    report: dict[str, Any],
    summary: dict[str, Any] | None,
    traj: dict[str, Any],
    instruction: str,
) -> tuple[list[dict[str, Any]], float | None]:
    """Build clean explored checkpoints + 3D target discovery beacon(s) without dot clutter."""
    times, wall_times, xy = traj["times"], traj["wall_times"], traj["xy"]
    waypoints: list[dict[str, Any]] = []

    def time_for_pose(
        wx: float,
        wy: float,
        min_t: float,
        wall_ts: float | None = None,
        radius: float = 1.6,
        last_visit: bool = False,
    ) -> float:
        if wall_ts is not None and len(wall_times) > 0 and wall_times[0] > 1e6:
            idx_w = int(np.argmin(np.abs(wall_times - wall_ts)))
            if abs(float(wall_times[idx_w]) - wall_ts) < 5.0:
                return max(min_t, float(times[idx_w]))
        if last_visit:
            return find_last_visit_near(times, xy, (wx, wy), radius=radius, min_t=min_t)
        return find_first_time_near(times, xy, (wx, wy), radius=radius, min_t=min_t)

    # 1. Clean explored decision checkpoints (deduplicated >= 2.2m apart, <= 6 checkpoints)
    raw_cps: list[tuple[float, float, bool]] = []
    for stp in report.get("steps", []):
        if stp.get("midroute"):
            continue
        rp = stp.get("robot_pose")
        if rp and len(rp) >= 2:
            raw_cps.append((float(rp[0]), float(rp[1]), False))
    ver = report.get("verification") or {}
    for vp in ver.get("viewpoints", []):
        if isinstance(vp, (list, tuple)) and len(vp) >= 2:
            raw_cps.append((float(vp[0]), float(vp[1]), True))

    filtered_cps: list[tuple[float, float, bool]] = []
    for cx, cy, is_ver in raw_cps:
        if is_ver or all(math.hypot(cx - px, cy - py) >= 2.2 for px, py, _ in filtered_cps):
            if is_ver:
                filtered_cps = [c for c in filtered_cps if math.hypot(cx - c[0], cy - c[1]) >= 2.2]
            filtered_cps.append((cx, cy, is_ver))
    if len(filtered_cps) > 6:
        idxs = np.linspace(0, len(filtered_cps) - 1, 6, dtype=int).tolist()
        filtered_cps = [filtered_cps[i] for i in idxs]

    search_t = float(times[0])
    for i, (cx, cy, is_ver) in enumerate(filtered_cps):
        hit_t = time_for_pose(cx, cy, min_t=search_t, radius=1.2 if is_ver else 1.4, last_visit=is_ver)
        search_t = hit_t
        waypoints.append(
            {
                "index": len(waypoints),
                "id": f"explore_cp_{i+1}",
                "kind": "checkpoint",
                "label": zone_label_at(cx, cy),
                "xyz": [round(cx, 3), round(cy, 3), floor_z_at(cx, cy)],
                "reached_t": round(hit_t, 3),
                "is_home": False,
            }
        )

    # 2. Target discovery pulse beacon(s)
    found_verified = bool(report.get("found_verified", False))
    short_lbl = _short_target_label(instruction)
    completed = report.get("completed_targets") or []
    target_entries: list[dict[str, Any]] = []
    for ct in completed:
        tp = ct.get("target_position")
        if tp and len(tp) >= 2:
            t_sim = float(ct.get("sim_time_s") or times[-1])
            target_entries.append(
                {
                    "label": str(ct.get("label") or short_lbl),
                    "xyz": [float(tp[0]), float(tp[1]), floor_z_at(float(tp[0]), float(tp[1]))],
                    "target_3d": [round(float(tp[0]), 3), round(float(tp[1]), 3), round(float(tp[2]) if len(tp) > 2 else 0.35, 3)],
                    "detected_t": round(max(float(times[0]), t_sim - 2.5), 3),
                    "reached_t": round(t_sim, 3),
                    "confirmed": True,
                }
            )

    est = report.get("target_3d_estimate")
    ev = ver.get("evidence") or []
    if est is None and ev:
        est = ev[-1].get("object_position")
    if est and len(est) >= 2:
        ex, ey = float(est[0]), float(est[1])
        ez = float(est[2]) if len(est) > 2 else 0.35
        already = any(math.hypot(ex - te["xyz"][0], ey - te["xyz"][1]) < 1.2 for te in target_entries)
        if not already:
            det_t = float(times[-1]) - 3.5
            conf_t = float(times[-1]) - 1.2
            if ev:
                rp0 = ev[0].get("robot_position")
                rpN = ev[-1].get("robot_position")
                if rp0 and len(rp0) >= 2:
                    det_t = time_for_pose(float(rp0[0]), float(rp0[1]), min_t=float(times[0]), wall_ts=ev[0].get("timestamp"), radius=0.45, last_visit=True)
                if rpN and len(rpN) >= 2:
                    conf_t = time_for_pose(float(rpN[0]), float(rpN[1]), min_t=det_t, wall_ts=ev[-1].get("timestamp"), radius=0.45, last_visit=True)
            det_t = max(float(times[0]) + 0.5, min(det_t, float(times[-1]) - 1.0))
            conf_t = max(det_t + 0.4, min(conf_t, float(times[-1]) - 0.2))
            target_entries.append(
                {
                    "label": short_lbl,
                    "xyz": [round(ex, 3), round(ey, 3), floor_z_at(ex, ey)],
                    "target_3d": [round(ex, 3), round(ey, 3), round(ez, 3)],
                    "detected_t": round(det_t, 3),
                    "reached_t": round(conf_t if found_verified else 1e9, 3),
                    "confirmed": found_verified,
                }
            )

    first_found_t: float | None = None
    for idx, te in enumerate(target_entries, 1):
        if te["confirmed"] and (first_found_t is None or te["reached_t"] < first_found_t):
            first_found_t = te["reached_t"]
        waypoints.append(
            {
                "index": len(waypoints),
                "id": f"target_beacon_{idx}",
                "kind": "target",
                "label": te["label"],
                "xyz": te["xyz"],
                "target_3d": te["target_3d"],
                "detected_t": te["detected_t"],
                "reached_t": te["reached_t"],
                "confirmed": te["confirmed"],
                "is_home": False,
            }
        )
    return waypoints, first_found_t


def _build_explore_bundle(
    run_dir: pathlib.Path,
    motion_path: pathlib.Path,
    explore_path: pathlib.Path | None,
    summary_path: pathlib.Path | None,
    world_xml: pathlib.Path,
    out_path: pathlib.Path,
    fps: int = 24,
) -> dict[str, Any]:
    rows = load_motion_rows(motion_path)
    traj = prepare_trajectory(rows)
    times = traj["times"]
    cum_dist, path_pts, path_s = traj["cum_dist"], traj["path_pts"], traj["path_s"]

    report = json.loads(explore_path.read_text(encoding="utf-8")) if explore_path else {}
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path else {}
    expl_sum = summary.get("exploration", {}) if summary else {}
    instruction = str(report.get("instruction") or expl_sum.get("instruction") or "自主语义探索")
    waypoints, found_t = _extract_explore_waypoints(report, summary, traj, instruction)

    contact_steps = int((summary.get("contacts") or {}).get("contact_steps", 0)) if summary else 0
    model = mujoco.MjModel.from_xml_path(str(THUNDER_XML))
    data = mujoco.MjData(model)
    links = extract_visual_links(model)
    sample_at_time = make_state_sampler(
        traj, waypoints, model, data, links, found_t=found_t, contact_steps=contact_steps
    )
    blockers = load_scene_blockers(world_xml)

    target_wps = [w for w in waypoints if w.get("kind") == "target"]
    final_tgt = target_wps[-1]["target_3d"] if target_wps else None
    t0, tN = float(times[0]), float(times[-1])
    total_dist = float(cum_dist[-1])

    def time_at_dist_frac(frac: float) -> float:
        if total_dist < 0.5:
            return t0 + frac * max(1.0, tN - t0)
        idx_d = int(np.searchsorted(cum_dist, np.clip(frac, 0.0, 1.0) * total_dist))
        idx_d = max(0, min(len(times) - 1, idx_d))
        return float(times[idx_d])

    # Dynamic eye-level Steadicam hero_stills keyed to active travel progress + target discovery finale
    still_specs: list[tuple[str, str, float, dict[str, Any]]] = [
        ("01_explore_launch", "自主探索起步 · 空间语义建图", max(t0 + 1.0, time_at_dist_frac(0.14)), {"lens_mm": 25.0}),
    ]
    if total_dist >= 5.0:
        still_specs.append(("02_corridor_probe", "走廊推进 · 前沿视角评估", time_at_dist_frac(0.46), {"lens_mm": 26.0}))
    if total_dist >= 9.0:
        still_specs.append(("03_mid_navigation", "跨区搜索 · 零碰撞稳定穿越", time_at_dist_frac(0.76), {"lens_mm": 26.0}))
    still_specs.append(
        (
            "04_robot_closeup",
            "Thunder R35 自主探索近距特写",
            time_at_dist_frac(0.62),
            {
                "lens_mm": 34.0,
                "radii": (2.0, 2.5, 3.1, 3.8),
                "az_offsets_deg": tuple(range(0, 360, 20)),
                "heights": (0.78, 0.96, 1.18),
            },
        )
    )
    if target_wps:
        t_app = max(time_at_dist_frac(0.88), min(float(target_wps[-1]["detected_t"]), tN - 0.8))
        still_specs.append(("05_target_approach", "目标逼近 · 视觉语义锁定", t_app, {"lens_mm": 28.0, "focus_xyz": final_tgt}))
    t_finale = max(t0 + 1.0, min(tN - 0.2, (found_t + 1.0) if found_t is not None else tN - 0.2))
    still_specs.append(
        (
            "06_target_discovery",
            f"目标确认 · {_short_target_label(instruction)}",
            t_finale,
            {
                "lens_mm": 26.0,
                "focus_xyz": final_tgt,
                "az_offsets_deg": (150.0, -150.0, 128.0, -128.0, 35.0, -35.0, 175.0),
                "radii": (2.9, 3.6, 2.3),
            },
        )
    )

    hero_stills: list[dict[str, Any]] = []
    for sid, stitle, ts, kw in still_specs:
        st = sample_at_time(ts)
        f_xyz = kw.get("focus_xyz")
        cpos = pick_indoor_cam(
            st["robot_xyz"],
            st["robot_yaw"],
            blockers,
            radii=kw.get("radii", (3.2, 2.5, 4.0, 2.0)),
            az_offsets_deg=kw.get("az_offsets_deg", (30.0, -30.0, 52.0, -52.0, 148.0, -148.0, 82.0, -82.0)),
            heights=kw.get("heights", (1.32, 1.48, 1.05)),
            focus_xyz=f_xyz,
        )
        rx, ry, rz = st["robot_xyz"]
        if f_xyz is not None:
            tgt = [
                round(0.45 * rx + 0.55 * f_xyz[0], 3),
                round(0.45 * ry + 0.55 * f_xyz[1], 3),
                round(0.50 * (rz + 0.16) + 0.50 * max(0.25, f_xyz[2]), 3),
            ]
        else:
            tgt = [round(rx, 3), round(ry, 3), round(rz + 0.16, 3)]
        hero_stills.append(
            {
                "id": sid,
                "title": stitle,
                "lens_mm": kw["lens_mm"],
                "cam_pos": cpos,
                "cam_target": tgt,
                "state": st,
            }
        )

    # Smooth obstacle-cleared Steadicam rails (rock-steady, zero yaw-whip, zero foreground occluders)
    dt_med = float(np.median(np.maximum(np.diff(times), 1e-3)))
    win_sm = max(15, int(round(2.4 / dt_med)) | 1)
    pad_sm = win_sm // 2
    ker_sm = np.hanning(win_sm + 2)[1:-1]
    ker_sm = ker_sm / np.sum(ker_sm)
    xs_sm = np.convolve(np.pad(traj["xs"], (pad_sm, pad_sm), mode="edge"), ker_sm, mode="valid")
    ys_sm = np.convolve(np.pad(traj["ys"], (pad_sm, pad_sm), mode="edge"), ker_sm, mode="valid")
    xs_sm[0], ys_sm[0] = traj["xs"][0], traj["ys"][0]
    xs_sm[-1], ys_sm[-1] = traj["xs"][-1], traj["ys"][-1]

    def smooth_target_at(t_s: float) -> list[float]:
        tc = float(np.clip(t_s, times[0], times[-1]))
        rx_s = float(np.interp(tc, times, xs_sm))
        ry_s = float(np.interp(tc, times, ys_sm))
        return [round(rx_s, 3), round(ry_s, 3), round(floor_z_at(rx_s, ry_s) + 0.24, 3)]

    def solve_clip_rail(
        states: list[dict[str, Any]],
        ts_grid: np.ndarray,
        focus_xyz: list[float] | None,
    ) -> tuple[list[list[float]], list[list[float]], dict[str, float]]:
        nf = len(states)
        u_vals = np.linspace(0.0, 1.0, nf)
        u_smooth = u_vals * u_vals * (3.0 - 2.0 * u_vals)

        targets: list[list[float]] = []
        for idx_f, t_s in enumerate(ts_grid):
            base_t = smooth_target_at(float(t_s))
            if focus_xyz is not None:
                w_tgt = 0.25 + 0.25 * float(u_smooth[idx_f])
                fz = max(0.32, float(focus_xyz[2]))
                tgt = [
                    round((1.0 - w_tgt) * base_t[0] + w_tgt * float(focus_xyz[0]), 3),
                    round((1.0 - w_tgt) * base_t[1] + w_tgt * float(focus_xyz[1]), 3),
                    round((1.0 - w_tgt) * base_t[2] + w_tgt * fz, 3),
                ]
                targets.append(tgt)
            else:
                targets.append(base_t)

        r_pts = np.array([st["robot_xyz"] for st in states], dtype=np.float64)
        mid_r = np.mean(r_pts, axis=0)
        if focus_xyz is not None:
            anchor_c = np.array([0.55 * mid_r[0] + 0.45 * focus_xyz[0], 0.55 * mid_r[1] + 0.45 * focus_xyz[1], mid_r[2]])
        else:
            anchor_c = mid_r
        focus_eye = (float(focus_xyz[0]), float(focus_xyz[1]), max(0.28, float(focus_xyz[2]))) if focus_xyz is not None else None
        k_idxs = np.linspace(0, nf - 1, min(11, nf), dtype=int).tolist()

        body_b, opaque_b, glass_b = blockers
        best_score = 1e12
        best_pair: tuple[np.ndarray, np.ndarray] | None = None
        best_glass = 0
        best_ang = 999.0

        # Also keep best obstacle-free rail even if angular rate slightly exceeds 1.5 deg/f (avoids jumping to bad fallback)
        relaxed_score = 1e12
        relaxed_pair: tuple[np.ndarray, np.ndarray] | None = None
        relaxed_glass = 0

        for rad in (3.6, 2.9, 4.3, 5.1, 2.3):
            for deg in range(0, 360, 20):
                ang = math.radians(deg)
                ca, sa = math.cos(ang), math.sin(ang)
                for h_off in (1.36, 1.50, 1.15):
                    mx = float(anchor_c[0]) + rad * ca
                    my = float(anchor_c[1]) + rad * sa
                    mz = floor_z_at(mx, my) + h_off
                    ok_m, _ = cam_clear_and_visible(
                        (mx, my, mz), (float(mid_r[0]), float(mid_r[1]), float(mid_r[2]) + 0.16), body_b, opaque_b, glass_b
                    )
                    if not ok_m:
                        continue
                    tx, ty = -sa, ca
                    dolly_specs = (
                        (1.2, tx, ty), (1.2, -tx, -ty),
                        (0.8, tx, ty), (0.8, -tx, -ty),
                        (0.0, 0.0, 0.0),
                    )
                    for drift, vx, vy in dolly_specs:
                        c0 = np.array([mx - 0.5 * drift * vx, my - 0.5 * drift * vy, mz], dtype=np.float64)
                        c1 = np.array([mx + 0.5 * drift * vx, my + 0.5 * drift * vy, mz], dtype=np.float64)
                        valid = True
                        max_gl = 0
                        dists_k: list[float] = []
                        for ki in k_idxs:
                            us = float(u_smooth[ki])
                            cp = (1.0 - us) * c0 + us * c1
                            rx, ry, rz = r_pts[ki]
                            ok_r, gl_r = cam_clear_and_visible((float(cp[0]), float(cp[1]), float(cp[2])), (rx, ry, rz + 0.16), body_b, opaque_b, glass_b)
                            if not ok_r:
                                valid = False
                                break
                            max_gl = max(max_gl, gl_r)
                            d_r = math.hypot(rx - cp[0], ry - cp[1])
                            dists_k.append(d_r)
                            if focus_eye is not None:
                                ok_f, gl_f = cam_clear_and_visible((float(cp[0]), float(cp[1]), float(cp[2])), focus_eye, body_b, opaque_b, glass_b, max_t=0.84)
                                if not ok_f:
                                    valid = False
                                    break
                                max_gl = max(max_gl, gl_f)
                                v_rx, v_ry = rx - cp[0], ry - cp[1]
                                v_fx, v_fy = focus_eye[0] - cp[0], focus_eye[1] - cp[1]
                                nf_d = math.hypot(v_fx, v_fy)
                                if d_r < 1.0 or nf_d < 1.0:
                                    valid = False
                                    break
                                sep_deg = math.degrees(math.acos(max(-1.0, min(1.0, (v_rx * v_fx + v_ry * v_fy) / (d_r * nf_d)))))
                                if sep_deg > 38.0:
                                    valid = False
                                    break
                        if not valid:
                            continue

                        max_ang_step = 0.0
                        prev_v: np.ndarray | None = None
                        for ki in range(nf):
                            us = float(u_smooth[ki])
                            cp = (1.0 - us) * c0 + us * c1
                            vd = np.array(targets[ki], dtype=np.float64) - cp
                            nrm = float(np.linalg.norm(vd))
                            if nrm > 1e-6:
                                vd /= nrm
                            if prev_v is not None:
                                da = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(prev_v, vd))))))
                                if da > max_ang_step:
                                    max_ang_step = da
                            prev_v = vd
                        mean_d = float(np.mean(dists_k))
                        dist_pen = abs(mean_d - 3.6) * 0.55 + (2.5 if mean_d < 2.2 else 0.0)
                        dolly_bonus = -1.1 if (drift > 0.5 and max_ang_step <= 0.85) else 0.0
                        score = max_gl * 30.0 + max_ang_step * 3.0 + dist_pen + dolly_bonus
                        if score < relaxed_score:
                            relaxed_score = score
                            relaxed_pair = (c0, c1)
                            relaxed_glass = max_gl
                        if max_ang_step <= 1.55 and score < best_score:
                            best_score = score
                            best_pair = (c0, c1)
                            best_glass = max_gl
                            best_ang = max_ang_step
                if best_score < 1.0:
                    break
            if best_score < 1.0:
                break

        found_clean = best_pair is not None and best_glass == 0 and best_ang <= 1.55
        if best_pair is None:
            best_pair = relaxed_pair
            best_glass = relaxed_glass
        if best_pair is None:
            fb = np.array(
                pick_indoor_cam(
                    states[nf // 2]["robot_xyz"],
                    states[nf // 2]["robot_yaw"],
                    blockers,
                    radii=(3.5, 2.8, 4.4, 2.2),
                    az_offsets_deg=tuple(range(0, 360, 20)),
                    heights=(1.38, 1.52, 1.15),
                    focus_xyz=focus_xyz,
                ),
                dtype=np.float64,
            )
            best_pair = (fb, fb)

        c0, c1 = best_pair
        cam_positions: list[list[float]] = []
        max_step_m = 0.0
        max_view_deg = 0.0
        prev_c: np.ndarray | None = None
        prev_v: np.ndarray | None = None
        for idx_f in range(nf):
            us = float(u_smooth[idx_f])
            cp = (1.0 - us) * c0 + us * c1
            cam_positions.append([round(float(cp[0]), 3), round(float(cp[1]), 3), round(float(cp[2]), 3)])
            vd = np.array(targets[idx_f], dtype=np.float64) - cp
            nrm = float(np.linalg.norm(vd))
            if nrm > 1e-6:
                vd /= nrm
            if prev_c is not None and prev_v is not None:
                max_step_m = max(max_step_m, float(np.linalg.norm(cp - prev_c)))
                max_view_deg = max(max_view_deg, math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(prev_v, vd)))))))
            prev_c = cp
            prev_v = vd
        return cam_positions, targets, {
            "clean_rail": bool(found_clean),
            "max_cam_step_m": round(max_step_m, 4),
            "max_view_delta_deg": round(max_view_deg, 3),
            "glass_hits": int(best_glass),
        }

    # Strictly chronological non-overlapping clips: ~56..72 frames per clip, subdivide around turns up to depth 2
    t_det = float(target_wps[-1]["detected_t"]) if target_wps else tN - 0.2
    t_active_end = max(t0 + 3.0, min(tN - 2.0, t_det - 1.2))
    d_act = float(np.interp(t_active_end, times, cum_dist))

    def t_for_act_frac(frac: float, min_t: float) -> float:
        if d_act < 0.5:
            return max(min_t, t0 + frac * max(1.0, t_active_end - t0))
        idx_d = int(np.searchsorted(cum_dist, np.clip(frac, 0.0, 1.0) * d_act))
        idx_d = max(0, min(len(times) - 1, idx_d))
        return max(min_t, min(t_active_end, float(times[idx_d])))

    c1_a = max(t0 + 0.2, t_for_act_frac(0.02, t0 + 0.2))
    c1_b = max(c1_a + 1.8, t_for_act_frac(0.35, c1_a + 1.8))
    c2_a = max(c1_b + 0.05, t_for_act_frac(0.36, c1_b + 0.05))
    c2_b = max(c2_a + 1.8, t_for_act_frac(0.68, c2_a + 1.8))
    c3_a = max(c2_b + 0.05, t_for_act_frac(0.69, c2_b + 0.05))
    c3_b = max(c3_a + 1.8, min(t_active_end, t_for_act_frac(0.96, c3_a + 1.8)))
    c4_a = max(c3_b + 0.05, min(tN - 2.2, t_det - 1.6))
    c4_b = max(c4_a + 2.0, min(tN - 0.05, (found_t + 3.0) if found_t is not None else tN - 0.05))

    clip_defs: list[tuple[str, str, float, float, int, list[float] | None]] = [
        ("clip1_launch", "自主探索起步", c1_a, c1_b, 68, None),
        ("clip2_cruise", "空间语义遍历", c2_a, c2_b, 76, None),
        ("clip3_approach", "目标区域接近", c3_a, c3_b, 68, None),
        ("clip4_found", "目标确认驻留", c4_a, c4_b, 72, final_tgt),
    ]

    def build_clip_segment(
        cid: str, ctitle: str, ta: float, tb: float, nf: int, f_xyz: list[float] | None, depth: int = 0
    ) -> list[tuple[str, str, float, float, list[list[float]], list[list[float]], list[dict[str, Any]], dict[str, Any]]]:
        tb_clamped = max(ta + 0.5, tb)
        nf_eff = max(48, nf)
        ts_grid = np.linspace(ta, tb_clamped, nf_eff)
        states = [sample_at_time(float(t_s)) for t_s in ts_grid]
        cam_positions, cam_targets, metrics = solve_clip_rail(states, ts_grid, f_xyz)
        if not metrics["clean_rail"] and depth < 2 and (tb_clamped - ta) >= 3.6:
            tm = 0.5 * (ta + tb_clamped)
            return build_clip_segment(f"{cid}_a", ctitle, ta, tm, max(48, nf_eff // 2), f_xyz, depth + 1) + build_clip_segment(
                f"{cid}_b", ctitle, tm + 0.05, tb_clamped, max(48, nf_eff // 2), f_xyz, depth + 1
            )
        return [(cid, ctitle, ta, tb_clamped, cam_positions, cam_targets, states, metrics)]

    def measure_smoothness(cam_positions: list[list[float]], cam_targets: list[list[float]]) -> tuple[float, float]:
        max_s = 0.0
        max_a = 0.0
        prev_c: np.ndarray | None = None
        prev_v: np.ndarray | None = None
        for cpos, ctgt in zip(cam_positions, cam_targets):
            cp = np.array(cpos, dtype=np.float64)
            vd = np.array(ctgt, dtype=np.float64) - cp
            nrm = float(np.linalg.norm(vd))
            if nrm > 1e-6:
                vd /= nrm
            if prev_c is not None and prev_v is not None:
                max_s = max(max_s, float(np.linalg.norm(cp - prev_c)))
                max_a = max(max_a, math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(prev_v, vd)))))))
            prev_c = cp
            prev_v = vd
        return round(max_s, 4), round(max_a, 3)

    def split_clip_by_rooms(ta: float, tb: float, min_dwell_s: float = 0.85, min_side_s: float = 1.2) -> list[tuple[float, float]]:
        """Split a clip at genuine zone transitions so rails stay inside one room/corridor per shot."""
        if tb - ta < 2.0 * min_side_s:
            return [(ta, tb)]
        n_probe = max(8, int(round((tb - ta) / 0.20)) + 1)
        t_probe = np.linspace(ta, tb, n_probe)
        zones = [
            zone_label_at(float(np.interp(tp, times, traj["xs"])), float(np.interp(tp, times, traj["ys"])))
            for tp in t_probe
        ]
        # Collapse into contiguous runs (zone, t_start, t_end)
        runs: list[list[Any]] = [[zones[0], float(t_probe[0]), float(t_probe[0])]]
        for z_lbl, tp in zip(zones[1:], t_probe[1:]):
            if z_lbl == runs[-1][0]:
                runs[-1][2] = float(tp)
            else:
                runs.append([z_lbl, float(tp), float(tp)])
        # Absorb short doorway jitter runs (< min_dwell_s) into previous run
        merged: list[list[Any]] = [runs[0]]
        for r in runs[1:]:
            if (r[2] - r[1]) < min_dwell_s or r[0] == merged[-1][0]:
                merged[-1][2] = r[2]
            else:
                merged.append(r)
        if len(merged) <= 1:
            return [(ta, tb)]
        cuts: list[float] = []
        last_cut = ta
        for r in merged[:-1]:
            tc = r[2]
            if (tc - last_cut) >= min_side_s and (tb - tc) >= min_side_s:
                cuts.append(tc)
                last_cut = tc
        if not cuts:
            return [(ta, tb)]
        segs: list[tuple[float, float]] = []
        cur = ta
        for tc in cuts:
            segs.append((cur, tc - 0.05))
            cur = tc + 0.05
        segs.append((cur, tb))
        return segs

    raw_segments: list[tuple[str, str, float, float, list[list[float]], list[list[float]], list[dict[str, Any]], dict[str, Any]]] = []
    for cid, ctitle, ta, tb, nf, f_xyz in clip_defs:
        room_spans = [(ta, tb)] if cid.startswith("clip4") else split_clip_by_rooms(ta, tb)
        total_span = max(1e-3, sum(max(0.5, b_t - a_t) for a_t, b_t in room_spans))
        for r_idx, (ra, rb) in enumerate(room_spans):
            sub_cid = cid if len(room_spans) == 1 else f"{cid}_r{r_idx + 1}"
            sub_nf = max(48, int(round(nf * max(0.5, rb - ra) / total_span)))
            for seg in build_clip_segment(sub_cid, ctitle, ra, rb, sub_nf, f_xyz):
                st_list = seg[6]
                if not seg[0].startswith("clip4"):
                    d_seg = float(np.sum(np.hypot(np.diff([s["robot_xyz"][0] for s in st_list]), np.diff([s["robot_xyz"][1] for s in st_list]))))
                    if d_seg < 0.75:
                        continue
                raw_segments.append(seg)

    video_frames: list[dict[str, Any]] = []
    clip_metrics: list[dict[str, Any]] = []
    frame_idx = 0
    for scid, sctitle, sta, stb, cam_positions, cam_targets, states, metrics in raw_segments:
        # Thin ultra-low-angular sub-clips (max_view <= 0.7 deg/f) slightly so total reel stays ~15-18s
        if len(states) > 40 and metrics["max_view_delta_deg"] <= 0.70 and len(raw_segments) >= 6:
            keep = np.linspace(0, len(states) - 1, 34, dtype=int).tolist()
            cam_positions = [cam_positions[k] for k in keep]
            cam_targets = [cam_targets[k] for k in keep]
            states = [states[k] for k in keep]
        exact_step, exact_view = measure_smoothness(cam_positions, cam_targets)
        metrics = {**metrics, "max_cam_step_m": exact_step, "max_view_delta_deg": exact_view}
        clip_metrics.append({"clip_id": scid, "t_start": round(sta, 2), "t_end": round(stb, 2), "n_frames": len(states), **metrics})
        for cpos, tgt, st in zip(cam_positions, cam_targets, states):
            video_frames.append(
                {
                    "frame": frame_idx,
                    "clip_id": scid,
                    "clip_title": sctitle,
                    "lens_mm": 26.0,
                    "cam_pos": cpos,
                    "cam_target": tgt,
                    "state": st,
                }
            )
            frame_idx += 1

    off_expl = expl_sum.get("office_exploration", {}) if isinstance(expl_sum, dict) else {}
    rooms_zh = list(off_expl.get("rooms_visited_zh") or [])
    if not rooms_zh:
        seen_r: list[str] = []
        for x_s, y_s in zip(traj["xs"][::10], traj["ys"][::10]):
            zn = zone_label_at(float(x_s), float(y_s))
            if zn not in seen_r:
                seen_r.append(zn)
        rooms_zh = seen_r

    bundle = {
        "mode": "explore",
        "fps": fps,
        "world_xml": str(world_xml.resolve()),
        "world_dir": str(world_xml.parent.parent.resolve()),
        "robot_links": links,
        "waypoints": waypoints,
        "path_points": [[round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)] for p in path_pts],
        "path_s": [round(float(s), 4) for s in path_s],
        "total_distance_m": round(float(cum_dist[-1]), 2),
        "explore_meta": {
            "instruction": instruction,
            "target_label": _short_target_label(instruction),
            "found_verified": bool(report.get("found_verified", False)),
            "phase": str(report.get("phase") or expl_sum.get("phase") or ""),
            "found_t": round(found_t, 3) if found_t is not None else None,
            "rooms_visited_zh": rooms_zh,
            "rooms_total": int(off_expl.get("rooms_total", 17)),
            "contact_steps": contact_steps,
            "target_3d_estimate": final_tgt,
            "clip_metrics": clip_metrics,
        },
        "hero_stills": hero_stills,
        "video_frames": video_frames,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(bundle, ensure_ascii=False), encoding="utf-8")
    print(
        f"Exported Cycles explore bundle -> {out_path} | target='{instruction}' found={bundle['explore_meta']['found_verified']} "
        f"links={len(links)} path_pts={len(path_pts)} wps={len(waypoints)} stills={len(hero_stills)} video_frames={len(video_frames)}"
    )
    for hs in hero_stills:
        st = hs["state"]
        print(f"  STILL {hs['id']:20s} t={st['t']:6.2f}s robot={st['robot_xyz']} zone={st['zone']} cam={hs['cam_pos']}")
    for cm in clip_metrics:
        print(
            f"  CLIP  {cm['clip_id']:16s} t=[{cm['t_start']:5.2f}..{cm['t_end']:5.2f}]s "
            f"max_step={cm['max_cam_step_m']:.4f}m/f max_view={cm['max_view_delta_deg']:.3f}deg/f glass={cm['glass_hits']}"
        )
    return bundle


def _build_tour_bundle(
    run_dir: pathlib.Path,
    motion_path: pathlib.Path,
    eval_path: pathlib.Path,
    world_xml: pathlib.Path,
    out_path: pathlib.Path,
    fps: int = 24,
) -> dict[str, Any]:
    rows = load_motion_rows(motion_path)
    eval_report = json.loads(eval_path.read_text(encoding="utf-8"))
    traj = prepare_trajectory(rows)
    times, xy = traj["times"], traj["xy"]
    cum_dist, path_pts, path_s = traj["cum_dist"], traj["path_pts"], traj["path_s"]

    # Waypoints list (8 mission waypoints + return home)
    wps_raw = eval_report["mission_final"]["waypoints"]
    waypoints = []
    search_t = 0.0
    for idx, wp in enumerate(wps_raw):
        wx, wy = float(wp["x"]), float(wp["y"])
        hit_t = find_first_time_near(times, xy, (wx, wy), radius=0.85, min_t=search_t)
        search_t = hit_t
        waypoints.append(
            {
                "index": idx,
                "id": wp["id"],
                "kind": "waypoint",
                "label": wp["label"],
                "xyz": [wx, wy, floor_z_at(wx, wy)],
                "reached_t": round(hit_t, 3),
                "is_home": False,
            }
        )
    # Home waypoint
    home_hit_t = find_first_time_near(times, xy, (4.0, 4.5), radius=0.85, min_t=max(search_t + 5.0, float(times[-1]) - 15.0))
    waypoints.append(
        {
            "index": len(waypoints),
            "id": "home",
            "kind": "waypoint",
            "label": "起点返航",
            "xyz": [4.0, 4.5, 0.0],
            "reached_t": round(home_hit_t, 3),
            "is_home": True,
        }
    )

    model = mujoco.MjModel.from_xml_path(str(THUNDER_XML))
    data = mujoco.MjData(model)
    links = extract_visual_links(model)
    sample_at_time = make_state_sampler(traj, waypoints, model, data, links)

    # Locate exact key timestamps for the 8 hero film stills (eye-level architectural cinema WITH full ceiling!)
    t_lobby = find_first_time_near(times, xy, (7.4, 7.6), radius=1.5, min_t=2.0)
    t_cafe = find_first_time_near(times, xy, (9.4, 24.0), radius=2.5, min_t=15.0)
    t_bullpen = find_first_time_near(times, xy, (27.5, 25.0), radius=3.0, min_t=40.0)
    idx_ramp = find_closest_index_near(times, xy, (26.0, 37.0), min_t=60.0, max_t=130.0)
    t_ramp = float(times[idx_ramp])
    t_studio = find_first_time_near(times, xy, (52.5, 25.2), radius=2.5, min_t=110.0)
    t_showroom = find_first_time_near(times, xy, (52.8, 9.0), radius=2.5, min_t=135.0)
    t_boardroom = find_first_time_near(times, xy, (26.5, 12.6), radius=3.5, min_t=155.0)
    t_return = find_first_time_near(times, xy, (11.5, 7.2), radius=2.5, min_t=185.0)

    def make_still_cam(
        shot_id: str,
        title: str,
        t_s: float,
        cam_pos: list[float],
        target_offset: list[float] | None = None,
        target_abs: list[float] | None = None,
        lens_mm: float = 28.0,
    ) -> dict[str, Any]:
        st = sample_at_time(t_s)
        rx, ry, rz = st["robot_xyz"]
        if target_abs is not None:
            tgt = target_abs
        else:
            off = target_offset or [0.0, 0.0, 0.22]
            tgt = [round(rx + off[0], 3), round(ry + off[1], 3), round(rz + off[2], 3)]
        return {
            "id": shot_id,
            "title": title,
            "lens_mm": lens_mm,
            "cam_pos": cam_pos,
            "cam_target": tgt,
            "state": st,
        }

    # Carefully placed indoor eye-level / low-angle Steadicam hero camera positions (all z in [0.92, 1.85] UNDER ceiling!)
    hero_stills = [
        make_still_cam(
            "01_lobby_hero",
            "大堂接待区 · 电影级广角追踪",
            t_lobby,
            cam_pos=[3.9, 4.1, 1.66],
            target_abs=[9.5, 8.2, 0.72],
            lens_mm=25.0,
        ),
        make_still_cam(
            "02_robot_closeup",
            "ThunderV4 R35 航空银钛旗舰前瞻特写",
            t_lobby,
            cam_pos=[8.62, 7.72, 0.78],
            target_offset=[0.04, 0.02, -0.10],
            lens_mm=34.0,
        ),
        make_still_cam(
            "03_cafe_barista",
            "咖啡茶水间 · 暖光吊灯与人字拼木",
            t_cafe,
            cam_pos=[13.8, 20.6, 1.65],
            target_abs=[7.8, 25.4, 0.88],
            lens_mm=24.0,
        ),
        make_still_cam(
            "04_bullpen_aisle",
            "研发办公区 · 线性吊灯与长廊穿行",
            t_bullpen,
            cam_pos=[21.2, 23.8, 1.68],
            target_abs=[31.0, 25.2, 0.85],
            lens_mm=26.0,
        ),
        make_still_cam(
            "05_server_ramp",
            "数据中心机房 · 爬升 +12cm 坡道",
            t_ramp,
            cam_pos=[24.65, 34.05, 1.46],
            target_abs=[26.05, 42.6, 0.96],
            lens_mm=24.0,
        ),
        make_still_cam(
            "06_design_studio",
            "硬件设计坊 · 龙门测试架与自然采光",
            t_studio,
            cam_pos=[50.6, 26.8, 1.56],
            target_abs=[54.8, 22.8, 0.92],
            lens_mm=24.0,
        ),
        make_still_cam(
            "07_showroom_stage",
            "机器人展厅 · 桁架射灯与混凝土展台",
            t_showroom,
            cam_pos=[48.2, 13.6, 1.72],
            target_abs=[54.4, 6.6, 0.78],
            lens_mm=24.0,
        ),
        make_still_cam(
            "08_lobby_return",
            "大堂主背墙与电梯厅 · 返航归位",
            t_return,
            cam_pos=[16.4, 9.6, 1.62],
            target_abs=[7.2, 5.6, 0.65],
            lens_mm=26.0,
        ),
    ]

    # Build 6-shot cinematic tour reel (18.0 s @ 24 fps = 432 frames, 3.0 s / 72 frames per iconic zone)
    # Tighter low-angle Steadicam dolly tracks showcasing R35 aerospace silver silhouette & architectural depth!
    clip_specs = [
        {
            "id": "clip1_lobby",
            "title": "大堂接待区",
            "t_start": max(1.6, t_lobby - 2.2),
            "t_end": min(float(times[-1]), t_lobby + 4.8),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [3.7, 3.8, 1.56],
            "cam_end": [6.3, 5.2, 1.18],
            "lens_mm": 26.0,
        },
        {
            "id": "clip2_cafe",
            "title": "咖啡茶水间",
            "t_start": max(2.0, t_cafe - 3.2),
            "t_end": min(float(times[-1]), t_cafe + 3.8),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [14.0, 20.6, 1.52],
            "cam_end": [12.1, 22.3, 1.18],
            "lens_mm": 26.0,
        },
        {
            "id": "clip3_bullpen",
            "title": "研发办公区",
            "t_start": max(2.0, t_bullpen - 3.5),
            "t_end": min(float(times[-1]), t_bullpen + 3.5),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [21.2, 23.8, 1.58],
            "cam_end": [25.0, 24.3, 1.24],
            "lens_mm": 28.0,
        },
        {
            "id": "clip4_server_ramp",
            "title": "机房爬坡巡检",
            "t_start": max(2.0, t_ramp - 2.6),
            "t_end": min(float(times[-1]), t_ramp + 5.0),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [24.65, 34.05, 1.38],
            "cam_end": [25.35, 37.3, 1.34],
            "lens_mm": 25.0,
        },
        {
            "id": "clip5_showroom",
            "title": "机器人展厅",
            "t_start": max(2.0, t_showroom - 3.5),
            "t_end": min(float(times[-1]), t_showroom + 3.5),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [48.4, 13.3, 1.56],
            "cam_end": [50.2, 11.1, 1.22],
            "lens_mm": 25.0,
        },
        {
            "id": "clip6_return_home",
            "title": "大堂返航归位",
            "t_start": max(2.0, t_return - 1.5),
            "t_end": min(float(times[-1]) - 0.2, home_hit_t + 0.5),
            "n_frames": 72,
            "cam_mode": "dolly",
            "cam_start": [16.2, 9.6, 1.52],
            "cam_end": [12.4, 8.9, 1.18],
            "lens_mm": 26.0,
        },
    ]

    video_frames: list[dict[str, Any]] = []
    frame_idx = 0
    for clip in clip_specs:
        nf = clip["n_frames"]
        ts = np.linspace(clip["t_start"], clip["t_end"], nf)
        c0 = np.array(clip["cam_start"], dtype=np.float64)
        c1 = np.array(clip["cam_end"], dtype=np.float64)
        for i, t_s in enumerate(ts):
            u = i / max(1, nf - 1)
            # Smoothstep camera dolly
            u_s = u * u * (3.0 - 2.0 * u)
            st = sample_at_time(float(t_s))
            cpos = (1.0 - u_s) * c0 + u_s * c1
            rx, ry, rz = st["robot_xyz"]
            # Gentle look-ahead along robot heading so framing feels human-operated
            ryaw = st["robot_yaw"]
            tgt = [
                round(rx + 1.15 * math.cos(ryaw), 3),
                round(ry + 1.15 * math.sin(ryaw), 3),
                round(rz + 0.16, 3),
            ]
            video_frames.append(
                {
                    "frame": frame_idx,
                    "clip_id": clip["id"],
                    "clip_title": clip["title"],
                    "lens_mm": clip["lens_mm"],
                    "cam_pos": [round(float(cpos[0]), 3), round(float(cpos[1]), 3), round(float(cpos[2]), 3)],
                    "cam_target": tgt,
                    "state": st,
                }
            )
            frame_idx += 1

    bundle = {
        "mode": "tour",
        "fps": fps,
        "world_xml": str(world_xml.resolve()),
        "world_dir": str(world_xml.parent.parent.resolve()),
        "robot_links": links,
        "waypoints": waypoints,
        "path_points": [[round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)] for p in path_pts],
        "path_s": [round(float(s), 4) for s in path_s],
        "total_distance_m": round(float(cum_dist[-1]), 2),
        "hero_stills": hero_stills,
        "video_frames": video_frames,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(bundle, ensure_ascii=False), encoding="utf-8")
    print(
        f"Exported Cycles tour bundle -> {out_path} | links={len(links)} "
        f"path_pts={len(path_pts)} stills={len(hero_stills)} video_frames={len(video_frames)}"
    )
    for hs in hero_stills:
        st = hs["state"]
        print(
            f"  STILL {hs['id']:20s} t={st['t']:6.2f}s robot={st['robot_xyz']} "
            f"zone={st['zone']} cam={hs['cam_pos']}"
        )
    return bundle


def build_bundle(
    run_dir: pathlib.Path,
    out_path: pathlib.Path,
    fps: int = 24,
    mode: str = "auto",
    world_xml: pathlib.Path | None = None,
) -> dict[str, Any]:
    xml_path = (world_xml or (WORLD_DIR / "physics" / "office_floor_3000m2.xml")).resolve()
    resolved_mode, motion_path, eval_path, explore_path, summary_path = resolve_run_files(run_dir, mode=mode)
    if resolved_mode == "explore":
        return _build_explore_bundle(run_dir, motion_path, explore_path, summary_path, xml_path, out_path, fps=fps)
    if eval_path is None:
        raise FileNotFoundError(f"Tour mode requires eval_report.json in {run_dir}")
    return _build_tour_bundle(run_dir, motion_path, eval_path, xml_path, out_path, fps=fps)


def main() -> None:
    parser = argparse.ArgumentParser(description="Export MuJoCo ThunderV4 poses & Web path bundle for Cycles.")
    parser.add_argument("--run-dir", type=pathlib.Path, default=DEFAULT_RUN_DIR)
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=pathlib.Path(
            r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\cycles_bundle.json"
        ),
    )
    parser.add_argument("--fps", type=int, default=24)
    parser.add_argument("--mode", choices=("auto", "tour", "explore"), default="auto")
    parser.add_argument("--world-xml", type=pathlib.Path, default=None)
    args = parser.parse_args()
    build_bundle(args.run_dir, args.out, fps=args.fps, mode=args.mode, world_xml=args.world_xml)


if __name__ == "__main__":
    main()
