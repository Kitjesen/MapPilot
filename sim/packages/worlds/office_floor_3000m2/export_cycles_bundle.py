"""Export verified MuJoCo ThunderV4 poses, waypoints, and Web-style path data for Blender Cycles."""

from __future__ import annotations

import argparse
import json
import math
import pathlib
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
    if x < 18.5 and y < 16.0:
        return "大堂接待区"
    if x < 18.5 and y < 33.5:
        return "咖啡茶水间"
    if x < 18.5:
        return "行政阅览区"
    if 20.0 <= x <= 32.2 and y >= 35.5:
        return "数据中心机房"
    if 32.2 < x <= 44.0 and y >= 35.5:
        return "运维指挥室"
    if x > 44.0 and y >= 35.5:
        return "行政收发室"
    if x < 44.0 and y < 16.5:
        return "天际会议区"
    if x >= 44.0 and y < 16.5:
        return "机器人展厅"
    if x >= 44.0 and y < 35.5:
        return "硬件设计坊"
    return "研发办公区"


def load_motion_rows(run_dir: pathlib.Path) -> list[dict[str, Any]]:
    rows = []
    with open(run_dir / "motion.jsonl", "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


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


def build_bundle(run_dir: pathlib.Path, out_path: pathlib.Path, fps: int = 24) -> dict[str, Any]:
    rows = load_motion_rows(run_dir)
    eval_report = json.loads((run_dir / "eval_report.json").read_text(encoding="utf-8"))

    times = np.array([float(r["sim_time_s"]) for r in rows], dtype=np.float64)
    xs = np.array([float(r["x"]) for r in rows], dtype=np.float64)
    ys = np.array([float(r["y"]) for r in rows], dtype=np.float64)
    zs = np.array([float(r["z"]) for r in rows], dtype=np.float64)
    yaws = np.array([float(r["yaw"]) for r in rows], dtype=np.float64)
    xy = np.column_stack([xs, ys])
    qpos_arr = np.array([r["qpos"] for r in rows], dtype=np.float64)

    # Cumulative travel distance and instantaneous speed
    dxy = np.diff(xy, axis=0)
    ds = np.hypot(dxy[:, 0], dxy[:, 1])
    dt = np.maximum(np.diff(times), 1e-3)
    cum_dist = np.concatenate([[0.0], np.cumsum(ds)])
    speed = np.concatenate([[0.0], ds / dt])
    # Smooth speed slightly for clean HUD readout
    speed_sm = np.convolve(np.pad(speed, (3, 3), mode="edge"), np.ones(7) / 7.0, mode="valid")

    # Build clean uniformly-resampled floor route polyline from real executed trajectory
    raw_pts = np.column_stack([xs, ys, np.zeros_like(xs)])
    sm_pts = smooth_polyline(raw_pts, window=7)
    path_pts, path_s = resample_polyline(sm_pts, step_m=0.22)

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
            "label": "起点返航",
            "xyz": [4.0, 4.5, 0.0],
            "reached_t": round(home_hit_t, 3),
            "is_home": True,
        }
    )

    model = mujoco.MjModel.from_xml_path(str(THUNDER_XML))
    data = mujoco.MjData(model)
    links = extract_visual_links(model)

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
        # Shortest-arc yaw interp
        dyaw = math.atan2(math.sin(yaws[idx + 1] - yaws[idx]), math.cos(yaws[idx + 1] - yaws[idx]))
        ryaw = float(yaws[idx] + alpha * dyaw)
        dist_m = float((1.0 - alpha) * cum_dist[idx] + alpha * cum_dist[idx + 1])
        spd = float((1.0 - alpha) * speed_sm[idx] + alpha * speed_sm[idx + 1])
        reached_count = sum(1 for wp in waypoints if t_clamped >= wp["reached_t"])
        # Find nearest arc-length s on resampled route around current progress ratio
        est_s = dist_m * (float(path_s[-1]) / max(float(cum_dist[-1]), 1e-4))
        win = np.abs(path_s - est_s) <= 8.0
        dists = np.hypot(path_pts[:, 0] - rx, path_pts[:, 1] - ry)
        path_idx = int(np.argmin(np.where(win, dists, 1e9)))
        return {
            "t": round(t_clamped, 4),
            "robot_xyz": [round(rx, 4), round(ry, 4), round(rz, 4)],
            "robot_yaw": round(ryaw, 4),
            "speed_mps": round(spd, 2),
            "distance_m": round(dist_m, 1),
            "reached_count": reached_count,
            "total_waypoints": len(waypoints),
            "zone": zone_label_at(rx, ry),
            "path_idx": path_idx,
            "path_s": round(float(path_s[path_idx]), 3),
            "poses": eval_robot_state(model, data, links, q),
        }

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
        "fps": fps,
        "world_xml": str((WORLD_DIR / "physics" / "office_floor_3000m2.xml").resolve()),
        "world_dir": str(WORLD_DIR.resolve()),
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
        f"Exported Cycles bundle -> {out_path} | links={len(links)} "
        f"path_pts={len(path_pts)} stills={len(hero_stills)} video_frames={len(video_frames)}"
    )
    for hs in hero_stills:
        st = hs["state"]
        print(
            f"  STILL {hs['id']:20s} t={st['t']:6.2f}s robot={st['robot_xyz']} "
            f"zone={st['zone']} cam={hs['cam_pos']}"
        )
    return bundle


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
    args = parser.parse_args()
    build_bundle(args.run_dir, args.out, fps=args.fps)


if __name__ == "__main__":
    main()
