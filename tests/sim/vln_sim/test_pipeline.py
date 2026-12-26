"""Unit and real end-to-end integration tests for the VLN dataset pipeline."""

from __future__ import annotations

import json
import math
import tarfile
from pathlib import Path

import cv2
import numpy as np
import pytest
from sim.tools.vln_sim.contracts import (
    CameraModelSpec,
    PointingLabel,
    SemanticObject,
    VLNEpisodeRecord,
    VLNFrameSample,
    resolve_thunder_embodiment,
)
from sim.tools.vln_sim.pipeline import (
    ShardedDatasetExporter,
    compute_pointing_label,
    extract_se2_horizon,
    generate_vln_dataset,
    pick_lookahead_xyz,
    read_episode_from_shard,
    render_qa_contact_sheet,
    synthesize_instruction,
)

_REPO_ROOT = Path(__file__).resolve().parents[3]
_OFFICE_XML = (
    _REPO_ROOT
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
    / "physics"
    / "office_floor_3000m2.xml"
)


# Robot-frame SE(2) projection, end clamping, Z deltas, and stop thresholds.
def test_se2_horizon() -> None:
    # Robot starts at (1, 2, 0.1) facing +Y (yaw = pi/2), moves forward along +Y,
    # shifts left (-X in world), climbs in Z, and turns in place before stopping.
    poses = np.array(
        [
            [1.0, 2.0, 0.10, math.pi / 2.0],
            [1.0, 2.5, 0.12, math.pi / 2.0],
            [0.7, 3.0, 0.15, math.pi / 2.0 + 0.25],
            [0.7, 3.05, 0.15, math.pi / 2.0 + 0.50],  # turning in place -> not stop
            [0.7, 3.08, 0.15, math.pi / 2.0 + 0.52],  # within 0.15 m and 0.10 rad -> stop
            [0.7, 3.08, 0.15, math.pi / 2.0 + 0.52],  # terminal stop
        ],
        dtype=np.float64,
    )

    wps0, dz0, stop0 = extract_se2_horizon(poses, 0, horizon=10)
    assert len(wps0) == 10 and len(dz0) == 10
    assert stop0 is False
    # Step 1: +0.5 m in world +Y -> +0.5 m forward, 0 lateral when facing +Y.
    assert wps0[0] == pytest.approx((0.5, 0.0, 0.0), abs=1e-6)
    assert dz0[0] == pytest.approx(0.02, abs=1e-6)
    # Step 2: (-0.3, +1.0) in world -> +1.0 forward, +0.3 left (+lateral), +0.25 yaw.
    assert wps0[1] == pytest.approx((1.0, 0.3, 0.25), abs=1e-6)
    # Clamping past episode end repeats the terminal relative waypoint.
    assert wps0[-1] == pytest.approx(wps0[4], abs=1e-9)
    assert dz0[-1] == pytest.approx(0.05, abs=1e-6)

    # Frame 3 has remaining distance 0.03 m < 0.15 m, and remaining yaw 0.02 rad < 0.10 rad.
    _, _, stop3 = extract_se2_horizon(poses, 3, horizon=10)
    assert stop3 is True
    # Frame 2 has remaining yaw 0.27 rad >= 0.10 rad -> still turning, not stop.
    _, _, stop2 = extract_se2_horizon(poses, 2, horizon=10)
    assert stop2 is False
    # Terminal frame must be stop with zero deltas.
    wps_end, dz_end, stop_end = extract_se2_horizon(poses, 5, horizon=10)
    assert stop_end is True
    assert all(w == pytest.approx((0.0, 0.0, 0.0), abs=1e-9) for w in wps_end)
    assert all(z == pytest.approx(0.0, abs=1e-9) for z in dz_end)

    la = pick_lookahead_xyz(poses, 0, lookahead_m=math.hypot(0.5, 0.02))
    assert la == pytest.approx((1.0, 2.5, 0.12), abs=1e-6)


# CLI parser resolves built-in camera presets and custom dimension overrides.
def test_cli_camera_args() -> None:
    from sim.scripts.vln.generate_dataset import _resolve_camera, build_parser

    args = build_parser().parse_args(
        ["--worlds", "office_floor_3000m2", "--seeds", "2", "--episodes", "3", "--camera", "fisheye", "--width", "320"]
    )
    assert args.worlds == ["office_floor_3000m2"]
    assert args.seeds == 2 and args.episodes == 3
    cam = _resolve_camera(args.camera, width=args.width, height=args.height, hfov_deg=args.hfov)
    assert cam.model == "fisheye" and cam.width == 320 and cam.hfov_deg == 140.0


# Z-buffered opos occlusion check and apos in-FOV / rotl / rotr / pstop / pwait states.
def test_pointing_zbuffer() -> None:
    cam = CameraModelSpec(model="pinhole", width=320, height=180, hfov_deg=90.0)
    pose = (0.0, 0.0, 0.5, 0.0, 0.0, 0.0)
    lookahead_fwd = (1.4, 0.0, 0.5)
    target_fwd = (5.0, 0.0, 0.5)

    # 1. Closer wall depth (2.0 m vs expected 5.0 m) forces opos_visible=False.
    wall_depth = np.full((180, 320), 2.0, dtype=np.float32)
    lbl_occ = compute_pointing_label(
        pose, lookahead_fwd, target_fwd, wall_depth, cam, is_stop=False
    )
    assert lbl_occ.apos_xy == (500, 500)
    assert lbl_occ.apos_state is None
    assert lbl_occ.opos_visible is False
    assert lbl_occ.opos_xy is None

    # 2. Unoccluded depth (4.8 m >= 5.0 - 0.35 m) keeps opos_visible=True.
    clear_depth = np.full((180, 320), 4.80, dtype=np.float32)
    lbl_vis = compute_pointing_label(
        pose, lookahead_fwd, target_fwd, clear_depth, cam, is_stop=False
    )
    assert lbl_vis.opos_visible is True
    assert lbl_vis.opos_xy == (500, 500)

    # 3. depth_m_img=None falls back to pure FOV visibility.
    lbl_nodep = compute_pointing_label(
        pose, lookahead_fwd, target_fwd, None, cam, is_stop=False
    )
    assert lbl_nodep.opos_visible is True and lbl_nodep.opos_xy == (500, 500)

    # 4. Out-of-FOV lookahead emits rotl (left) and rotr (right).
    lbl_left = compute_pointing_label(
        pose, (-0.5, 2.0, 0.5), target_fwd, clear_depth, cam, is_stop=False
    )
    assert lbl_left.apos_xy is None and lbl_left.apos_state == "rotl"
    lbl_right = compute_pointing_label(
        pose, (-0.5, -2.0, 0.5), target_fwd, clear_depth, cam, is_stop=False
    )
    assert lbl_right.apos_xy is None and lbl_right.apos_state == "rotr"

    # 5. Stop and wait states override apos while preserving visible opos.
    lbl_stop = compute_pointing_label(
        pose, lookahead_fwd, target_fwd, clear_depth, cam, is_stop=True
    )
    assert lbl_stop.apos_xy is None and lbl_stop.apos_state == "pstop"
    assert lbl_stop.opos_visible is True and lbl_stop.opos_xy == (500, 500)

    lbl_wait = compute_pointing_label(
        pose, lookahead_fwd, target_fwd, clear_depth, cam, is_stop=False, is_wait=True
    )
    assert lbl_wait.apos_xy is None and lbl_wait.apos_state == "pwait"


# Route-faithful bilingual instruction turns, detour cues, and seed determinism.
def test_instruction_synth() -> None:
    target = SemanticObject(
        id="obj_01",
        semantic_class="fire_extinguisher",
        label_zh="灭火器",
        position_m=(5.0, 5.0, 0.3),
        size_m=(0.24, 0.24, 0.62),
    )
    # Walk +X for 5 m, then turn left (+Y) for 5 m.
    l_poses = np.array(
        [[float(i), 0.0, 0.0, 0.0] for i in range(6)]
        + [[5.0, float(j), 0.0, math.pi / 2.0] for j in range(1, 6)],
        dtype=np.float64,
    )
    en1, zh1 = synthesize_instruction(target, l_poses, detour_applied=False, seed=42)
    en2, zh2 = synthesize_instruction(target, l_poses, detour_applied=False, seed=42)
    assert (en1, zh1) == (en2, zh2)
    assert "left" in en1.lower() and "fire extinguisher" in en1.lower()
    assert "左转" in zh1 and "灭火器" in zh1
    assert "detour" not in en1.lower() and "blocked" not in en1.lower()

    en_det, zh_det = synthesize_instruction(target, l_poses, detour_applied=True, seed=42)
    assert any(tok in en_det.lower() for tok in ("detour", "blocked", "bypass"))
    assert any(tok in zh_det for tok in ("绕行", "绕道", "受阻", "封堵"))


# Sharded tar export, POSIX member paths, index.jsonl schema, readback, and QA sheet PNG.
def test_sharded_export_qa(tmp_path: Path) -> None:
    frames_root = tmp_path / "raw_frames"
    cam = CameraModelSpec(model="pinhole", width=160, height=90, hfov_deg=90.0)
    episodes: list[VLNEpisodeRecord] = []

    for ep_i in range(2):
        ep_id = f"synth_ep_{ep_i:02d}"
        ep_rgb_dir = frames_root / ep_id / "rgb"
        ep_dep_dir = frames_root / ep_id / "depth"
        ep_rgb_dir.mkdir(parents=True, exist_ok=True)
        ep_dep_dir.mkdir(parents=True, exist_ok=True)

        samples: list[VLNFrameSample] = []
        for t in range(4):
            img = np.full((90, 160, 3), 80 + 25 * t, dtype=np.uint8)
            cv2.imwrite(str(ep_rgb_dir / f"{t:06d}.jpg"), img)
            dep = np.full((90, 160), 3000, dtype=np.uint16)
            cv2.imwrite(str(ep_dep_dir / f"{t:06d}.png"), dep)

            is_stop = t == 3
            pt = PointingLabel(
                apos_xy=None if is_stop else (500, 650),
                apos_state="pstop" if is_stop else None,
                opos_xy=(520, 420) if t >= 2 else None,
                opos_visible=t >= 2,
            )
            samples.append(
                VLNFrameSample(
                    frame_idx=t,
                    timestamp_s=round(0.1 * t, 4),
                    rgb_relpath=f"rgb/{t:06d}.jpg",
                    depth_relpath=f"depth/{t:06d}.png",
                    pose_6dof=(float(t), 0.0, 0.48, 0.0, -0.1, 0.0),
                    pointing=pt,
                    se2_waypoints=tuple((0.08 * (k + 1), 0.0, 0.0) for k in range(10)),
                    z_deltas_m=tuple(0.0 for _ in range(10)),
                    is_stop=is_stop,
                )
            )
        episodes.append(
            VLNEpisodeRecord(
                episode_id=ep_id,
                world_id="synth_world",
                seed=100 + ep_i,
                task_type="detour" if ep_i == 0 else "object_nav",
                instruction="Go straight 3 m to reach the parcel box.",
                instruction_zh="直行约3米，前往快递纸箱。",
                target_object_id="box_0",
                embodiment=resolve_thunder_embodiment(),
                camera=cam,
                frames=tuple(samples),
                detour_applied=ep_i == 0,
            )
        )

    out_dir = tmp_path / "dataset"
    with ShardedDatasetExporter(out_dir, max_episodes_per_shard=1) as exporter:
        for ep in episodes:
            exporter.add_episode(ep, frames_root=frames_root)
        assert len(exporter.shards) == 2

    index_lines = (out_dir / "index.jsonl").read_text(encoding="utf-8").strip().splitlines()
    assert len(index_lines) == 2
    required_keys = {
        "episode_id",
        "shard",
        "world_id",
        "seed",
        "task_type",
        "num_frames",
        "detour_applied",
        "opos_visible_ratio",
        "instruction",
        "instruction_zh",
    }
    for ep, line in zip(episodes, index_lines):
        row = json.loads(line)
        assert required_keys.issubset(row.keys())
        assert "\\" not in row["shard"]
        assert row["opos_visible_ratio"] == pytest.approx(0.5, abs=1e-4)

        shard_path = out_dir / row["shard"]
        assert shard_path.is_file()
        with tarfile.open(shard_path, "r") as tf:
            names = tf.getnames()
            assert all("\\" not in n and not n.startswith("/") for n in names)
            assert f"{ep.episode_id}/episode.json" in names
            assert f"{ep.episode_id}/rgb/000000.jpg" in names
            assert f"{ep.episode_id}/depth/000000.png" in names
        roundtrip = read_episode_from_shard(shard_path, ep.episode_id)
        assert roundtrip == ep

    qa_png = render_qa_contact_sheet(episodes[0], frames_root, out_dir / "qa" / "ep0.png", max_tiles=4)
    assert qa_png.is_file()
    qa_img = cv2.imread(str(qa_png), cv2.IMREAD_COLOR)
    assert qa_img is not None and qa_img.ndim == 3 and qa_img.shape[0] > 120 and qa_img.shape[1] > 300
    assert float(qa_img.std()) > 10.0


# Real end-to-end integration on office_floor_3000m2: planner + Filament + depth + ISP + Thunder gait + QA.
def test_office_e2e_pipeline(tmp_path: Path) -> None:
    if not _OFFICE_XML.is_file():
        pytest.skip(f"office world asset not present: {_OFFICE_XML}")

    out_dir = tmp_path / "vln_office_ds"
    cam = CameraModelSpec(model="pinhole", width=320, height=180, hfov_deg=110.0)
    summary = generate_vln_dataset(
        ["office_floor_3000m2"],
        seeds_per_world=1,
        episodes_per_world=2,
        out_dir=out_dir,
        camera=cam,
        recipe_overrides={"obstacle_count": 8, "crowd_count": 3, "adversarial_block_enabled": True},
        gait_bank=None,
        backend="filament",
        render_depth=True,
        isp_enabled=True,
        speed_mps=1.0,
    )

    print(
        f"\n[office_e2e] episodes={summary['num_episodes']} frames={summary['num_frames']} "
        f"detours={summary['num_detours']} opos_vis={summary['opos_visible_ratio']:.3f} "
        f"backend={summary['backend']} gait={summary['gait_robot_id']} "
        f"render_fps={summary['render_fps']:.1f} wall_fps={summary['wall_fps']:.1f} "
        f"wall_s={summary['elapsed_s']:.2f}s"
    )

    assert summary["num_episodes"] >= 1
    assert summary["backend"] == "filament"
    assert (out_dir / "summary.json").is_file()
    assert (out_dir / "shards" / "shard_00000.tar").is_file()
    assert (out_dir / "index.jsonl").is_file()

    index_rows = [
        json.loads(line)
        for line in (out_dir / "index.jsonl").read_text(encoding="utf-8").strip().splitlines()
    ]
    assert len(index_rows) == summary["num_episodes"] >= 1

    for row in index_rows:
        assert "\\" not in row["shard"]
        shard_path = out_dir / row["shard"]
        ep_id = row["episode_id"]
        ep = read_episode_from_shard(shard_path, ep_id)
        assert len(ep.frames) == row["num_frames"] >= 5
        assert ep.frames[-1].is_stop is True
        assert ep.frames[-1].pointing.apos_state == "pstop"
        assert ep.instruction and ep.instruction_zh

        with tarfile.open(shard_path, "r") as tf:
            members = set(tf.getnames())
            assert all("\\" not in m for m in members)
            for frame in ep.frames:
                assert len(frame.se2_waypoints) == 10
                assert all(len(wp) == 3 for wp in frame.se2_waypoints)
                rgb_member = f"{ep_id}/{frame.rgb_relpath}"
                assert rgb_member in members
                fh = tf.extractfile(rgb_member)
                assert fh is not None
                arr = np.frombuffer(fh.read(), dtype=np.uint8)
                rgb = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                assert rgb is not None and rgb.shape == (180, 320, 3)
                assert float(rgb.mean()) > 10.0 and float(rgb.std()) > 5.0

    assert len(summary["qa_sheets"]) >= 1
    qa_path = out_dir / summary["qa_sheets"][0]
    assert qa_path.is_file()
    qa_img = cv2.imread(str(qa_path), cv2.IMREAD_COLOR)
    assert qa_img is not None and qa_img.ndim == 3 and qa_img.shape[2] == 3
    assert qa_img.shape[0] > 200 and qa_img.shape[1] > 400
    assert float(qa_img.mean()) > 10.0 and float(qa_img.std()) > 10.0
