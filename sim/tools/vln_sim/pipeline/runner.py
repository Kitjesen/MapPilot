"""End-to-end VLN simulation dataset orchestrator with two-pass adversarial detours."""

from __future__ import annotations

import math
import tempfile
import time
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from sim.tools.vln_sim.contracts import (
    DEFAULT_HORIZON,
    DEFAULT_VIDEO_FPS,
    SCHEMA_VERSION,
    BaseWorldSpec,
    CameraModelSpec,
    GaitJitterBank,
    IspDegradationSpec,
    MutationRecipe,
    PlannerOptions,
    PlanQuery,
    PlanTrajectory,
    RenderEpisodeJob,
    SemanticObject,
    VLNEpisodeRecord,
    VLNFrameSample,
    resolve_thunder_embodiment,
    write_json,
)
from sim.tools.vln_sim.crowd import generate_crowd_schedule
from sim.tools.vln_sim.gait import (
    apply_gait_jitter,
    build_synthetic_quadruped_bank,
    extract_thunder_gait_bank,
    load_gait_bank_npz,
    thunder_assets_available,
)
from sim.tools.vln_sim.mutator import (
    LoadedBaseWorld,
    SceneMutator,
    SpawnZone,
    extract_solid_footprints_xy,
    load_base_world,
    obstacle_radius_xy,
)
from sim.tools.vln_sim.pipeline.exporter import (
    ShardedDatasetExporter,
    compute_opos_visible_ratio,
    render_qa_contact_sheet,
)
from sim.tools.vln_sim.pipeline.labeler import (
    compute_pointing_label,
    extract_se2_horizon,
    pick_lookahead_xyz,
    synthesize_instruction,
)
from sim.tools.vln_sim.planner import (
    BatchOctoPlanner,
    pick_block_center,
    resample_path_10hz,
    sample_mjcf_to_pcd,
)
from sim.tools.vln_sim.renderer import DEPTH_SCALE_M, render_world_batch

_DETOUR_DEV_THRESHOLD_M = 0.60
_MIN_PATH_LEN_M = 2.5
_MIN_BLOCK_ROUTE_M = 5.0
_MOCAP_PREFIX = "crowd_actor"


@dataclass(frozen=True)
class _CandidateRoute:
    query: PlanQuery
    target: SemanticObject
    target_aim_xyz: tuple[float, float, float]


@dataclass(frozen=True)
class _PlannedEpisode:
    episode_id: str
    world_id: str
    seed: int
    ep_seed: int
    candidate: _CandidateRoute
    trajectory: PlanTrajectory
    detour_applied: bool
    task_type: str
    poses_xyzyaw: np.ndarray
    cam_poses_6dof: np.ndarray
    wz_radps: np.ndarray


def _wrap_angle(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped + 2.0 * math.pi if wrapped <= -math.pi else wrapped


def _path_length_xy(waypoints_xyz: Sequence[Sequence[float]]) -> float:
    if len(waypoints_xyz) < 2:
        return 0.0
    pts = np.asarray(waypoints_xyz, dtype=np.float64)[:, :2]
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


def _densify_polyline_xy(waypoints_xyz: Sequence[Sequence[float]], step_m: float = 0.15) -> np.ndarray:
    pts = np.asarray(waypoints_xyz, dtype=np.float64)[:, :2]
    if len(pts) <= 1:
        return pts
    chunks: list[np.ndarray] = [pts[0:1]]
    for i in range(len(pts) - 1):
        seg = pts[i + 1] - pts[i]
        dist = float(np.hypot(seg[0], seg[1]))
        if dist <= 1e-9:
            continue
        n = max(1, int(math.ceil(dist / step_m)))
        t = np.linspace(0.0, 1.0, n + 1, dtype=np.float64)[1:]
        chunks.append(pts[i] + t[:, None] * seg[None, :])
    return np.vstack(chunks)


def _path_deviation_xy(
    base_xyz: Sequence[Sequence[float]],
    new_xyz: Sequence[Sequence[float]],
) -> float:
    """Max lateral XY deviation of new_xyz from densified base_xyz polyline."""
    ref = _densify_polyline_xy(base_xyz, step_m=0.15)
    cand = np.asarray(new_xyz, dtype=np.float64)[:, :2]
    if len(ref) == 0 or len(cand) == 0:
        return 0.0
    diff = cand[:, None, :] - ref[None, :, :]
    dists = np.hypot(diff[:, :, 0], diff[:, :, 1])
    return float(np.max(np.min(dists, axis=1)))


def _point_clear(
    x: float,
    y: float,
    footprints: Sequence[tuple[float, float, float, float]],
    margin: float,
) -> bool:
    for fx0, fy0, fx1, fy1 in footprints:
        if x + margin > fx0 and x - margin < fx1 and y + margin > fy0 and y - margin < fy1:
            return False
    return True


def _find_zone(x: float, y: float, zones: Sequence[SpawnZone]) -> SpawnZone | None:
    for z in zones:
        x0, x1, y0, y1 = z.bounds_xy
        if x0 <= x <= x1 and y0 <= y <= y1:
            return z
    return None


def _extract_clean_footprints(
    mjcf_path: str | Path, floor_z_m: float
) -> list[tuple[float, float, float, float]]:
    wb = ET.parse(mjcf_path).getroot().find("worldbody")
    if wb is None:
        return []
    raw = extract_solid_footprints_xy(wb, floor_z_m=floor_z_m)
    return [(x0, y0, x1, y1) for (x0, y0, x1, y1) in raw if x0 < x1 - 1e-4 and y0 < y1 - 1e-4]


def _resolve_gait_bank(
    gait_bank: GaitJitterBank | str | Path | None,
    out_dir: Path,
) -> GaitJitterBank:
    if isinstance(gait_bank, GaitJitterBank):
        return gait_bank
    if isinstance(gait_bank, (str, Path)):
        raw = str(gait_bank).strip()
        if raw.lower() == "analytic":
            return build_synthetic_quadruped_bank()
        if raw.lower() == "thunder":
            return extract_thunder_gait_bank(
                out_path=out_dir / "gait_bank.npz",
                duration_per_bin_s=2.0,
                allow_fallback=True,
            )
        return load_gait_bank_npz(Path(raw))

    if thunder_assets_available():
        return extract_thunder_gait_bank(
            out_path=out_dir / "gait_bank.npz",
            duration_per_bin_s=2.0,
            allow_fallback=True,
        )
    return build_synthetic_quadruped_bank()


def _build_recipe(seed: int, recipe_overrides: Mapping[str, Any] | None) -> MutationRecipe:
    data = MutationRecipe(seed=int(seed)).to_dict()
    if recipe_overrides:
        data.update(dict(recipe_overrides))
    data["seed"] = int(seed)
    return MutationRecipe.from_dict(data)


def _sample_start_points(
    loaded: LoadedBaseWorld,
    footprints: Sequence[tuple[float, float, float, float]],
    support_z: float,
    rng: np.random.Generator,
    extra_count: int = 16,
) -> list[tuple[float, float, float]]:
    starts: list[tuple[float, float, float]] = []
    for pt in (*loaded.pois.values(), loaded.default_spawn_xyz):
        x, y = float(pt[0]), float(pt[1])
        zone = _find_zone(x, y, loaded.spawnable_zones)
        fz = zone.floor_z_m if zone is not None else loaded.spec.floor_z_m
        if _point_clear(x, y, footprints, 0.32):
            starts.append((x, y, fz + support_z))

    zones = [z for z in loaded.spawnable_zones if z.area >= 3.0]
    if zones:
        weights = np.array([z.area for z in zones], dtype=np.float64)
        weights /= weights.sum()
        for _ in range(extra_count * 10):
            if len(starts) >= len(loaded.pois) + extra_count:
                break
            zone = zones[int(rng.choice(len(zones), p=weights))]
            x0, x1, y0, y1 = zone.bounds_xy
            if x1 - x0 <= 0.8 or y1 - y0 <= 0.8:
                continue
            sx = float(rng.uniform(x0 + 0.4, x1 - 0.4))
            sy = float(rng.uniform(y0 + 0.4, y1 - 0.4))
            if _point_clear(sx, sy, footprints, 0.50):
                starts.append((sx, sy, zone.floor_z_m + support_z))

    if not starts:
        dx, dy, _ = loaded.default_spawn_xyz
        starts.append((dx, dy, loaded.spec.floor_z_m + support_z))
    return starts


def _find_standoff_goal(
    target: SemanticObject,
    start_xy: tuple[float, float],
    loaded: LoadedBaseWorld,
    footprints: Sequence[tuple[float, float, float, float]],
    support_z: float,
) -> tuple[float, float, float] | None:
    ox, oy, _oz = target.position_m
    r_obj = obstacle_radius_xy(target.size_m)
    base_angle = math.atan2(start_xy[1] - oy, start_xy[0] - ox)
    radii = (
        max(0.85, r_obj + 0.55),
        max(1.25, r_obj + 0.85),
        max(1.70, r_obj + 1.15),
    )
    angle_offsets = (0.0, 0.4, -0.4, 0.85, -0.85, 1.35, -1.35, 1.9, -1.9, 2.5, -2.5, math.pi)
    for rad in radii:
        for delta in angle_offsets:
            ang = base_angle + delta
            gx = ox + rad * math.cos(ang)
            gy = oy + rad * math.sin(ang)
            zone = _find_zone(gx, gy, loaded.spawnable_zones)
            if zone is None:
                continue
            if _point_clear(gx, gy, footprints, 0.42):
                return (gx, gy, zone.floor_z_m + support_z)
    return None


def _target_aim_point(target: SemanticObject, floor_z_m: float) -> tuple[float, float, float]:
    ox, oy, oz = target.position_m
    # Lift floor-anchored metadata objects (z == floor_z) to their visual body center.
    if abs(oz - floor_z_m) < 0.05:
        return (ox, oy, floor_z_m + 0.5 * target.size_m[2])
    return (ox, oy, oz)


def _sample_candidate_routes(
    loaded: LoadedBaseWorld,
    objects: Sequence[SemanticObject],
    footprints: Sequence[tuple[float, float, float, float]],
    planner_opts: PlannerOptions,
    *,
    num_candidates: int,
    rng: np.random.Generator,
) -> list[_CandidateRoute]:
    floor_z = loaded.spec.floor_z_m
    support_z = planner_opts.support_height_m
    starts = _sample_start_points(loaded, footprints, support_z, rng)

    searchable = [
        o for o in objects if o.searchable and o.semantic_class != "adversarial_barrier"
    ]
    low_targets = [o for o in searchable if (floor_z - 0.15) <= o.position_m[2] <= (floor_z + 1.50)]
    pool = low_targets if low_targets else searchable
    if not pool:
        return []

    dist_lo, dist_hi = (5.0, 22.0) if loaded.spec.kind == "indoor" else (8.0, 35.0)
    order = rng.permutation(len(pool)).tolist()
    candidates: list[_CandidateRoute] = []
    used_targets: set[str] = set()

    for strict_dist in (True, False):
        for idx in order:
            if len(candidates) >= num_candidates:
                break
            target = pool[idx]
            if target.id in used_targets:
                continue
            ox, oy = target.position_m[0], target.position_m[1]
            start_order = rng.permutation(len(starts)).tolist()
            chosen_start: tuple[float, float, float] | None = None
            for s_idx in start_order:
                st = starts[s_idx]
                d = math.hypot(ox - st[0], oy - st[1])
                if strict_dist and (dist_lo <= d <= dist_hi):
                    chosen_start = st
                    break
                if not strict_dist and d >= 2.8:
                    chosen_start = st
                    break
            if chosen_start is None:
                continue

            goal = _find_standoff_goal(
                target, (chosen_start[0], chosen_start[1]), loaded, footprints, support_z
            )
            if goal is None:
                continue
            if math.hypot(goal[0] - chosen_start[0], goal[1] - chosen_start[1]) < 2.5:
                continue

            qid = f"cand_{len(candidates):03d}"
            query = PlanQuery(query_id=qid, start_xyz=chosen_start, goal_xyz=goal)
            candidates.append(
                _CandidateRoute(
                    query=query,
                    target=target,
                    target_aim_xyz=_target_aim_point(target, floor_z),
                )
            )
            used_targets.add(target.id)

    return candidates


def _pick_choke_blocks(
    valid_pairs: Sequence[tuple[_CandidateRoute, PlanTrajectory]],
    *,
    floor_z_m: float,
    support_height_m: float,
    max_blocks: int,
    rng: np.random.Generator,
) -> list[tuple[float, float, float, float]]:
    # Prefer longer routes so mid-route blockers leave clear space around start/goal.
    ranked = sorted(
        valid_pairs,
        key=lambda item: _path_length_xy(item[1].waypoints_xyz),
        reverse=True,
    )
    endpoints = [
        pt
        for cand, _ in valid_pairs
        for pt in (cand.query.start_xyz[:2], cand.query.goal_xyz[:2])
    ]
    blocks: list[tuple[float, float, float, float]] = []
    for _cand, traj in ranked:
        if len(blocks) >= max_blocks:
            break
        if _path_length_xy(traj.waypoints_xyz) < _MIN_BLOCK_ROUTE_M:
            continue
        for _ in range(5):
            try:
                bx, by, bz_sup, byaw = pick_block_center(traj, frac_range=(0.35, 0.65), rng=rng)
            except ValueError:
                break
            if any(math.hypot(bx - ex, by - ey) < 1.8 for ex, ey in endpoints):
                continue
            if any(math.hypot(bx - ox, by - oy) < 3.0 for ox, oy, _, _ in blocks):
                continue
            bz_ground = max(floor_z_m, bz_sup - support_height_m)
            blocks.append((bx, by, bz_ground, byaw))
            break
    return blocks


def _append_lookat_and_stop(
    poses_10hz: Sequence[tuple[float, float, float, float]],
    target_aim_xyz: tuple[float, float, float],
    *,
    dt_s: float,
    max_yaw_rate: float = 1.2,
    stop_hold_frames: int = 2,
) -> np.ndarray:
    """Append smooth in-place turn toward target object plus terminal stop hold frames."""
    rows = [tuple(float(v) for v in p) for p in poses_10hz]
    x_end, y_end, z_end, yaw_end = rows[-1]
    dx = target_aim_xyz[0] - x_end
    dy = target_aim_xyz[1] - y_end
    face_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else yaw_end
    dyaw = _wrap_angle(face_yaw - yaw_end)

    step_yaw = max_yaw_rate * dt_s
    if abs(dyaw) > 0.12 and step_yaw > 1e-6:
        n_turn = max(1, int(math.ceil(abs(dyaw) / step_yaw)))
        for k in range(1, n_turn + 1):
            frac = float(k) / float(n_turn)
            rows.append((x_end, y_end, z_end, _wrap_angle(yaw_end + frac * dyaw)))
        yaw_end = _wrap_angle(face_yaw)

    for _ in range(max(1, stop_hold_frames)):
        rows.append((x_end, y_end, z_end, yaw_end))
    return np.asarray(rows, dtype=np.float64)


def _build_episode_record(
    ep: _PlannedEpisode,
    render_info: Mapping[str, Any],
    camera: CameraModelSpec,
    *,
    dt_s: float,
    render_depth: bool,
) -> tuple[VLNEpisodeRecord, list[Path], list[Path | None] | None]:
    rgb_files = [Path(p) for p in render_info["rgb_paths"]]
    raw_dep_paths = render_info.get("depth_paths") or []
    has_depth = render_depth and len(raw_dep_paths) == len(rgb_files) and len(rgb_files) > 0
    depth_files: list[Path | None] | None = (
        [Path(p) for p in raw_dep_paths] if has_depth else None
    )

    frames: list[VLNFrameSample] = []
    t_count = len(ep.poses_xyzyaw)
    for t in range(t_count):
        depth_m_img: np.ndarray | None = None
        if depth_files is not None and depth_files[t] is not None:
            raw_u16 = cv2.imread(str(depth_files[t]), cv2.IMREAD_UNCHANGED)
            if raw_u16 is not None:
                depth_m_img = raw_u16.astype(np.float32) * DEPTH_SCALE_M

        se2_wps, z_deltas, is_stop = extract_se2_horizon(
            ep.poses_xyzyaw, t, horizon=DEFAULT_HORIZON
        )
        lookahead_xyz = pick_lookahead_xyz(ep.poses_xyzyaw, t, lookahead_m=1.35)
        pointing = compute_pointing_label(
            ep.cam_poses_6dof[t],
            lookahead_xyz,
            ep.candidate.target_aim_xyz,
            depth_m_img,
            camera,
            is_stop=is_stop,
            is_wait=False,
            yaw_cmd_radps=float(ep.wz_radps[t]),
        )
        frames.append(
            VLNFrameSample(
                frame_idx=t,
                timestamp_s=round(t * dt_s, 4),
                rgb_relpath=f"rgb/{t:06d}.jpg",
                depth_relpath=f"depth/{t:06d}.png" if depth_m_img is not None else None,
                pose_6dof=tuple(float(v) for v in ep.cam_poses_6dof[t]),
                pointing=pointing,
                se2_waypoints=se2_wps,
                z_deltas_m=z_deltas,
                is_stop=is_stop,
            )
        )

    instr_en, instr_zh = synthesize_instruction(
        ep.candidate.target,
        ep.poses_xyzyaw,
        detour_applied=ep.detour_applied,
        seed=ep.ep_seed,
    )
    record = VLNEpisodeRecord(
        episode_id=ep.episode_id,
        world_id=ep.world_id,
        seed=ep.seed,
        task_type=ep.task_type,
        instruction=instr_en,
        instruction_zh=instr_zh,
        target_object_id=ep.candidate.target.id,
        embodiment=resolve_thunder_embodiment(),
        camera=camera,
        frames=tuple(frames),
        dt_s=dt_s,
        horizon=DEFAULT_HORIZON,
        detour_applied=ep.detour_applied,
    )
    return record, rgb_files, depth_files


def generate_vln_dataset(
    world_ids: Sequence[str | BaseWorldSpec | LoadedBaseWorld],
    *,
    seeds_per_world: int = 1,
    episodes_per_world: int = 4,
    out_dir: str | Path,
    camera: CameraModelSpec | None = None,
    recipe_overrides: Mapping[str, Any] | None = None,
    gait_bank: GaitJitterBank | str | Path | None = None,
    backend: str = "auto",
    render_depth: bool = True,
    base_seed: int = 20261225,
    isp_enabled: bool = True,
    speed_mps: float = 0.8,
    planner_options: PlannerOptions | None = None,
    max_qa_sheets: int = 8,
    keep_work_dir: bool = False,
) -> dict[str, Any]:
    """Generate a sharded VLN simulation dataset with two-pass detours and Z-buffered labels."""
    if not world_ids:
        raise ValueError("world_ids must be non-empty")
    if seeds_per_world <= 0 or episodes_per_world <= 0:
        raise ValueError("seeds_per_world and episodes_per_world must be positive")
    if speed_mps <= 0.0 or not math.isfinite(speed_mps):
        raise ValueError(f"speed_mps must be finite and positive, got {speed_mps}")

    t_wall0 = time.perf_counter()
    out_path = Path(out_dir).expanduser().resolve()
    out_path.mkdir(parents=True, exist_ok=True)
    qa_dir = out_path / "qa"
    qa_dir.mkdir(parents=True, exist_ok=True)

    cam = camera if camera is not None else CameraModelSpec()
    opts = planner_options if planner_options is not None else PlannerOptions()
    dt_s = 1.0 / DEFAULT_VIDEO_FPS
    bank = _resolve_gait_bank(gait_bank, out_path)
    mutator = SceneMutator()

    total_frames = 0
    total_detours = 0
    total_opos_vis_frames = 0
    render_elapsed_s = 0.0
    actual_backends: set[str] = set()
    qa_sheets: list[str] = []
    world_reports: list[dict[str, Any]] = []

    seed_start = (
        int(recipe_overrides["seed"])
        if recipe_overrides and "seed" in recipe_overrides
        else int(base_seed)
    )

    with ShardedDatasetExporter(out_path) as exporter:
        for w_idx, world_ref in enumerate(world_ids):
            loaded = load_base_world(world_ref)
            spec = loaded.spec

            for s_idx in range(seeds_per_world):
                seed = seed_start + w_idx * 1009 + s_idx
                recipe = _build_recipe(seed, recipe_overrides)
                rng = np.random.default_rng(seed)
                crowd_names = [f"{_MOCAP_PREFIX}_{i:02d}" for i in range(recipe.crowd_count)]

                tmp_ctx = (
                    None
                    if keep_work_dir
                    else tempfile.TemporaryDirectory(prefix=f"vln_{spec.world_id}_{seed}_")
                )
                work_dir = (
                    (out_path / "_work" / f"{spec.world_id}_s{seed}")
                    if keep_work_dir
                    else Path(tmp_ctx.name)  # type: ignore[union-attr]
                )
                work_dir.mkdir(parents=True, exist_ok=True)

                try:
                    # Pass 1: mutate without adversarial blockers, sample PCD, plan baseline routes.
                    pass1_recipe = replace(recipe, adversarial_block_enabled=False)
                    bundle1 = mutator.mutate_world(
                        loaded,
                        pass1_recipe,
                        work_dir / "pass1",
                        crowd_actors=crowd_names,
                    )
                    pass1_pcd = work_dir / "pass1" / "map.pcd"
                    sample_mjcf_to_pcd(bundle1.mjcf_path, pass1_pcd, voxel_m=0.10)

                    fp1 = _extract_clean_footprints(bundle1.mjcf_path, spec.floor_z_m)
                    n_cands = max(episodes_per_world * 3, episodes_per_world + 6)
                    candidates = _sample_candidate_routes(
                        loaded, bundle1.objects, fp1, opts, num_candidates=n_cands, rng=rng
                    )
                    if not candidates:
                        world_reports.append(
                            {"world_id": spec.world_id, "seed": seed, "episodes": 0, "detours": 0}
                        )
                        continue

                    with BatchOctoPlanner() as planner:
                        trajs1 = planner.plan_batch(
                            pass1_pcd, [c.query for c in candidates], opts
                        )

                    valid_pass1: list[tuple[_CandidateRoute, PlanTrajectory]] = [
                        (cand, tr)
                        for cand, tr in zip(candidates, trajs1)
                        if tr.ok
                        and tr.reached_goal
                        and len(tr.waypoints_xyz) >= 2
                        and _path_length_xy(tr.waypoints_xyz) >= _MIN_PATH_LEN_M
                    ]
                    if not valid_pass1:
                        world_reports.append(
                            {"world_id": spec.world_id, "seed": seed, "episodes": 0, "detours": 0}
                        )
                        continue

                    final_bundle = bundle1
                    surviving: list[tuple[_CandidateRoute, PlanTrajectory, bool]] = []

                    # Pass 2: inject 1-2 adversarial mid-route blockers and re-plan all routes.
                    if recipe.adversarial_block_enabled:
                        max_blocks = 2 if len(valid_pass1) >= 2 else 1
                        blocks = _pick_choke_blocks(
                            valid_pass1,
                            floor_z_m=spec.floor_z_m,
                            support_height_m=opts.support_height_m,
                            max_blocks=max_blocks,
                            rng=rng,
                        )
                        if blocks:
                            bundle2 = mutator.mutate_world(
                                loaded,
                                recipe,
                                work_dir / "pass2",
                                adversarial_blocks=blocks,
                                crowd_actors=crowd_names,
                            )
                            pass2_pcd = work_dir / "pass2" / "map.pcd"
                            sample_mjcf_to_pcd(bundle2.mjcf_path, pass2_pcd, voxel_m=0.10)
                            with BatchOctoPlanner() as planner:
                                trajs2 = planner.plan_batch(
                                    pass2_pcd, [c.query for c, _ in valid_pass1], opts
                                )
                            for (cand, t1), t2 in zip(valid_pass1, trajs2):
                                if not (t2.ok and t2.reached_goal and len(t2.waypoints_xyz) >= 2):
                                    continue
                                dev_m = _path_deviation_xy(t1.waypoints_xyz, t2.waypoints_xyz)
                                surviving.append((cand, t2, dev_m > _DETOUR_DEV_THRESHOLD_M))
                            if surviving:
                                final_bundle = bundle2

                    if not surviving:
                        surviving = [(cand, tr, False) for cand, tr in valid_pass1]

                    # Prioritize detour episodes first so generated datasets keep detour coverage.
                    detour_first = [x for x in surviving if x[2]] + [x for x in surviving if not x[2]]
                    selected = detour_first[:episodes_per_world]

                    planned_eps: list[_PlannedEpisode] = []
                    render_jobs: list[RenderEpisodeJob] = []
                    for ep_idx, (cand, traj, detour_applied) in enumerate(selected):
                        ep_id = f"{spec.world_id}_s{seed}_ep{ep_idx:03d}"
                        ep_seed = seed * 31 + ep_idx
                        ground_pts = [
                            (p[0], p[1], p[2] - opts.support_height_m) for p in traj.waypoints_xyz
                        ]
                        resampled, _ = resample_path_10hz(
                            ground_pts, traj.yaws_rad, speed_mps=speed_mps, dt_s=dt_s
                        )
                        poses_xyzyaw = _append_lookat_and_stop(
                            resampled, cand.target_aim_xyz, dt_s=dt_s
                        )
                        cam_poses, wz_arr = apply_gait_jitter(
                            poses_xyzyaw,
                            bank=bank,
                            dt_s=dt_s,
                            mount_xyz=cam.mount_xyz,
                            mount_pitch_deg=cam.mount_pitch_deg,
                            seed=ep_seed,
                        )
                        planned_eps.append(
                            _PlannedEpisode(
                                episode_id=ep_id,
                                world_id=spec.world_id,
                                seed=seed,
                                ep_seed=ep_seed,
                                candidate=cand,
                                trajectory=traj,
                                detour_applied=detour_applied,
                                task_type="detour" if detour_applied else "object_nav",
                                poses_xyzyaw=poses_xyzyaw,
                                cam_poses_6dof=cam_poses,
                                wz_radps=wz_arr,
                            )
                        )
                        render_jobs.append(
                            RenderEpisodeJob(
                                episode_id=ep_id,
                                camera_poses_6dof=tuple(
                                    tuple(float(v) for v in row) for row in cam_poses
                                ),
                                wz_radps=tuple(float(w) for w in wz_arr),
                                camera=cam,
                                isp=IspDegradationSpec(
                                    seed=ep_seed,
                                    enabled=isp_enabled,
                                    drop_prob=0.02 if isp_enabled else 0.0,
                                ),
                                render_depth=render_depth,
                            )
                        )

                    max_steps = max(len(ep.poses_xyzyaw) for ep in planned_eps)
                    final_fp = _extract_clean_footprints(final_bundle.mjcf_path, spec.floor_z_m)
                    crowd_schedule = generate_crowd_schedule(
                        seed=seed,
                        num_actors=recipe.crowd_count,
                        duration_s=max(10.0, float(max_steps + 5) * dt_s),
                        dt_s=dt_s,
                        bounds_xy=spec.bounds_xy,
                        obstacles_xy=final_fp,
                        floor_z_m=spec.floor_z_m,
                        mocap_prefix=_MOCAP_PREFIX,
                    )

                    # One Filament worker subprocess per mutated world renders all episodes.
                    render_dir = work_dir / "render"
                    render_summary = render_world_batch(
                        Path(final_bundle.mjcf_path),
                        render_jobs,
                        render_dir,
                        mocap_schedule=crowd_schedule,
                        backend=backend,
                    )
                    actual_backends.add(str(render_summary.get("backend", backend)))
                    render_elapsed_s += float(render_summary.get("render_elapsed_s", 0.0))

                    world_ep_count = 0
                    world_detours = 0
                    for ep in planned_eps:
                        ep_render = render_summary["episodes"][ep.episode_id]
                        record, rgb_files, depth_files = _build_episode_record(
                            ep, ep_render, cam, dt_s=dt_s, render_depth=render_depth
                        )
                        exporter.add_episode(
                            record, rgb_files=rgb_files, depth_files=depth_files
                        )
                        if len(qa_sheets) < max_qa_sheets:
                            qa_png = qa_dir / f"{ep.episode_id}_qa.png"
                            render_qa_contact_sheet(record, render_dir, qa_png)
                            qa_sheets.append(qa_png.relative_to(out_path).as_posix())

                        n_f = len(record.frames)
                        total_frames += n_f
                        total_opos_vis_frames += sum(
                            1 for f in record.frames if f.pointing.opos_visible
                        )
                        if record.detour_applied:
                            total_detours += 1
                            world_detours += 1
                        world_ep_count += 1

                    world_reports.append(
                        {
                            "world_id": spec.world_id,
                            "seed": seed,
                            "episodes": world_ep_count,
                            "detours": world_detours,
                            "blocked_centers_xy": [
                                list(pt) for pt in final_bundle.blocked_centers_xy
                            ],
                            "render_backend": render_summary.get("backend", backend),
                            "render_fps": round(float(render_summary.get("fps", 0.0)), 2),
                        }
                    )
                finally:
                    if tmp_ctx is not None:
                        tmp_ctx.cleanup()

        shards = list(exporter.shards)
        num_episodes = len(exporter.records)

    elapsed_s = max(time.perf_counter() - t_wall0, 1e-9)
    opos_ratio = (
        float(total_opos_vis_frames) / float(total_frames) if total_frames > 0 else 0.0
    )
    summary: dict[str, Any] = {
        "schema": SCHEMA_VERSION,
        "out_dir": out_path.as_posix(),
        "index_path": (out_path / "index.jsonl").as_posix(),
        "shards": shards,
        "qa_sheets": qa_sheets,
        "num_episodes": num_episodes,
        "num_frames": total_frames,
        "num_detours": total_detours,
        "opos_visible_ratio": round(opos_ratio, 4),
        "backend": sorted(actual_backends)[0] if len(actual_backends) == 1 else sorted(actual_backends),
        "gait_robot_id": bank.robot_id,
        "camera": cam.to_dict(),
        "render_depth": bool(render_depth),
        "render_elapsed_s": round(render_elapsed_s, 3),
        "elapsed_s": round(elapsed_s, 3),
        "render_fps": round(float(total_frames) / render_elapsed_s, 2) if render_elapsed_s > 0.0 else 0.0,
        "wall_fps": round(float(total_frames) / elapsed_s, 2),
        "worlds": world_reports,
    }
    write_json(out_path / "summary.json", summary)
    return summary
