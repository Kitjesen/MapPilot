"""Tests for LightNav-0.5 RVQ tokenizer, SlowFast sampler, shard loader, SFT dry-run, and policy server."""

from __future__ import annotations

import base64
import http.client
import io
import json
import math
import tarfile
import threading
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from sim.scripts.vln.generate_dataset import build_parser as build_dataset_parser
from sim.tools.vln_sim.contracts import (
    CameraModelSpec,
    PointingLabel,
    VLNEpisodeRecord,
    VLNFrameSample,
    resolve_thunder_embodiment,
)
from sim.tools.vln_sim.pipeline.exporter import ShardedDatasetExporter
from training.vln.dagger_loop import (
    DaggerTarget,
    build_generator_command,
    load_eval_traces,
    mine_failure_targets,
    run_dagger_round,
)
from training.vln.dataset import (
    VLNShardDataset,
    VLNTorchDataset,
    merge_shard_datasets,
    read_frame_bytes,
)
from training.vln.rvq import (
    RVQTokenizer,
    compose_to_abs,
    compute_jacobian_weights,
    diff_from_abs,
    fit_rvq_bundle,
    wrap_to_pi,
)
from training.vln.serve_policy import MockPolicyBackend, create_policy_server
from training.vln.slowfast import (
    QWEN35_ASSISTANT_PREFIX,
    build_embodiment_sentence,
    build_prompt,
    build_special_tokens,
    format_target_tokens,
    parse_model_output,
    sample_slowfast_history,
)
from training.vln.train_sft import SFTConfig, run_dry_run
from training.vln.train_sft import main as train_sft_main


def _generate_quadruped_chunks(n_total: int, *, horizon: int = 10, dt_s: float = 0.1, seed: int = 7) -> np.ndarray:
    """Synthesize diverse 10 Hz quadruped SE(2) chunks: straight, arcs, sharp turns, detours, stops."""
    rng = np.random.default_rng(seed)
    deltas = np.zeros((n_total, horizon, 3), dtype=np.float64)
    t_frac = np.linspace(0.0, 1.0, horizon)

    for i in range(n_total):
        mode = i % 5
        if mode == 0:  # Straight / gentle speed ramp
            vx = rng.uniform(0.2, 1.4) * (1.0 + rng.uniform(-0.15, 0.15) * t_frac)
            vy = rng.uniform(-0.08, 0.08) * np.ones(horizon)
            wz = rng.uniform(-0.15, 0.15) * np.ones(horizon)
        elif mode == 1:  # Smooth arc left/right
            vx = rng.uniform(0.3, 1.2) * np.ones(horizon)
            vy = rng.uniform(-0.12, 0.12) * np.ones(horizon)
            wz = rng.uniform(-1.3, 1.3) * np.ones(horizon)
        elif mode == 2:  # Sharp turn / in-place pivot
            vx = rng.uniform(0.0, 0.45) * (1.0 - 0.5 * t_frac)
            vy = rng.uniform(-0.15, 0.15) * np.ones(horizon)
            wz = rng.choice([-1.0, 1.0]) * rng.uniform(0.8, 1.9) * np.ones(horizon)
        elif mode == 3:  # S-curve obstacle detour
            vx = rng.uniform(0.35, 1.1) * np.ones(horizon)
            amp = rng.choice([-1.0, 1.0]) * rng.uniform(0.25, 0.55)
            vy = amp * np.sin(np.pi * t_frac)
            wz = amp * 1.4 * np.cos(np.pi * t_frac)
        else:  # Deceleration or full stop
            if rng.random() < 0.35:
                continue  # Exact zero stop chunk
            vx = rng.uniform(0.1, 0.8) * np.maximum(0.0, 1.0 - 1.3 * t_frac)
            vy = np.zeros(horizon)
            wz = rng.uniform(-0.4, 0.4) * (1.0 - t_frac)

        deltas[i, :, 0] = vx * dt_s
        deltas[i, :, 1] = vy * dt_s
        deltas[i, :, 2] = wz * dt_s

    return compose_to_abs(deltas)


def _make_jpeg_bytes(seed_rgb: tuple[int, int, int] = (80, 120, 160)) -> bytes:
    img = Image.new("RGB", (64, 36), color=seed_rgb)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=85)
    return buf.getvalue()


def _write_synthetic_shard_dir(
    root_dir: Path,
    episode_id: str,
    num_frames: int = 8,
    *,
    world_id: str = "office_floor_3000m2",
) -> Path:
    shards_dir = root_dir / "shards"
    shards_dir.mkdir(parents=True, exist_ok=True)
    embod = resolve_thunder_embodiment()
    frames: list[VLNFrameSample] = []
    jpeg_map: dict[str, bytes] = {}

    for idx in range(num_frames):
        is_last = idx == num_frames - 1
        rel_rgb = f"frames/{idx:04d}.jpg"
        jpeg_map[f"{episode_id}/{rel_rgb}"] = _make_jpeg_bytes(((40 + idx * 15) % 255, 110, 170))
        if is_last:
            waypoints = tuple((0.0, 0.0, 0.0) for _ in range(10))
            pointing = PointingLabel(apos_state="pstop", opos_xy=(510, 480), opos_visible=True)
        else:
            waypoints = tuple((0.08 * (k + 1), 0.005 * (k + 1), 0.02 * (k + 1)) for k in range(10))
            pointing = PointingLabel(apos_xy=(500, 620), opos_xy=(520, 430), opos_visible=(idx >= 2))
        frames.append(
            VLNFrameSample(
                frame_idx=idx,
                timestamp_s=round(idx * 0.1, 3),
                rgb_relpath=rel_rgb,
                pose_6dof=(idx * 0.08, 0.0, 0.45, 0.0, -0.05, idx * 0.02),
                pointing=pointing,
                se2_waypoints=waypoints,
                is_stop=is_last,
            )
        )

    rec = VLNEpisodeRecord(
        episode_id=episode_id,
        world_id=world_id,
        seed=42,
        task_type="detour",
        instruction="Walk down the hallway and stop at the parcel box.",
        instruction_zh="沿走廊向前走，停在快递箱旁。",
        target_object_id="parcel_01",
        embodiment=embod,
        camera=CameraModelSpec(),
        frames=tuple(frames),
        detour_applied=True,
    )

    shard_rel = "shards/shard_000000.tar"
    ep_member = f"{episode_id}/episode.json"
    with tarfile.open(root_dir / shard_rel, mode="w") as tf:
        ep_bytes = json.dumps(rec.to_dict(), ensure_ascii=False).encode("utf-8")
        info = tarfile.TarInfo(name=ep_member)
        info.size = len(ep_bytes)
        tf.addfile(info, io.BytesIO(ep_bytes))
        for member_name, raw in jpeg_map.items():
            finfo = tarfile.TarInfo(name=member_name)
            finfo.size = len(raw)
            tf.addfile(finfo, io.BytesIO(raw))

    index_entry = {
        "episode_id": episode_id,
        "world_id": world_id,
        "shard_relpath": shard_rel,
        "record_member": ep_member,
        "num_frames": num_frames,
    }
    (root_dir / "index.jsonl").write_text(json.dumps(index_entry) + "\n", encoding="utf-8")
    return root_dir


# SE(2) differential inverse across curved, turning, and yaw-wrapping 10-step paths.
def test_se2_diff_compose_inverse():
    # Include steep curved arc, rapid counter-clockwise turn crossing +pi, and reverse-yaw turn crossing -pi.
    deltas = np.array(
        [
            [[0.12, 0.01, 0.14] for _ in range(10)],
            [[0.05, -0.02, 0.42] for _ in range(10)],  # crosses +pi (4.2 rad total)
            [[0.06, 0.02, -0.45] for _ in range(10)],  # crosses -pi (-4.5 rad total)
            [[0.0, 0.0, 0.0] for _ in range(10)],
        ],
        dtype=np.float64,
    )
    abs_chunks = compose_to_abs(deltas)
    recovered_deltas = diff_from_abs(abs_chunks)
    recomposed = compose_to_abs(recovered_deltas)

    np.testing.assert_allclose(recovered_deltas, deltas, atol=1e-5)
    np.testing.assert_allclose(recomposed[..., :2], abs_chunks[..., :2], atol=1e-5)
    yaw_err = np.abs(wrap_to_pi(recomposed[..., 2] - abs_chunks[..., 2]))
    assert float(np.max(yaw_err)) < 1e-5

    # Single-chunk (H, 3) shape works too.
    single_back = compose_to_abs(diff_from_abs(abs_chunks[1]))
    np.testing.assert_allclose(single_back, abs_chunks[1], atol=1e-5)


# Jacobian weights emphasize early horizon steps and early yaw lever-arm sensitivity.
def test_jacobian_weights_shape():
    w = compute_jacobian_weights(horizon=10, dt_s=0.1)
    assert w.shape == (30,)
    assert np.all(w > 0.0)
    assert math.isclose(float(np.mean(w)), 1.0, rel_tol=1e-6)
    w_steps = w.reshape(10, 3)
    assert np.all(np.diff(w_steps[:, 0]) < 0.0)
    assert np.all(np.diff(w_steps[:, 2]) < 0.0)
    assert w_steps[0, 2] > w_steps[0, 0]


# Fit RVQ on 1,500 diverse quadruped trajectories; verify accuracy, save/load, and STOP semantics.
def test_rvq_fit_accuracy_roundtrip(tmp_path: Path):
    train_chunks = _generate_quadruped_chunks(1500, seed=42)
    val_chunks = _generate_quadruped_chunks(300, seed=99)

    # Full LightNav-0.5 (256, 256, 256) bundle.
    rvq = fit_rvq_bundle(train_chunks, levels=(256, 256, 256), seed=42, max_iter=30)
    bundle_dir = rvq.save(tmp_path / "rvq_bundle")
    for fname in (
        "manifest.json",
        "codebook_l0.npy",
        "codebook_l1.npy",
        "codebook_l2.npy",
        "jacobian_weights.npy",
    ):
        assert (bundle_dir / fname).is_file()

    loaded = RVQTokenizer.load(bundle_dir)
    assert loaded.manifest == rvq.manifest

    # Verify STOP encoding/decoding (explicit flag and near-zero trajectory).
    stop_codes = loaded.encode(np.zeros((10, 3)), is_stop=True)
    assert tuple(stop_codes) == loaded.manifest.stop_codes
    stop_wp, stop_flag = loaded.decode(stop_codes)
    assert stop_flag is True
    assert float(np.max(np.abs(stop_wp))) == 0.0

    tiny_codes = loaded.encode(np.full((10, 3), 1e-3))
    _, tiny_stop = loaded.decode(tiny_codes)
    assert tiny_stop is True

    # Verify reconstruction MAE on both 1,500 train and 300 unseen validation trajectories.
    for split_name, chunks in (("train", train_chunks), ("val", val_chunks)):
        pos_errs: list[float] = []
        yaw_errs_deg: list[float] = []
        for chunk in chunks:
            codes = loaded.encode(chunk)
            tok_str = loaded.format_tokens(codes)
            assert loaded.parse_tokens(tok_str) == codes
            recon, _ = loaded.decode(codes)
            pos_errs.append(float(np.mean(np.linalg.norm(recon[:, :2] - chunk[:, :2], axis=-1))))
            yaw_diff = np.abs(wrap_to_pi(recon[:, 2] - chunk[:, 2]))
            yaw_errs_deg.append(float(np.mean(np.degrees(yaw_diff))))

        pos_mae = float(np.mean(pos_errs))
        yaw_mae_deg = float(np.mean(yaw_errs_deg))
        print(f"[RVQ {split_name}] pos_MAE={pos_mae:.5f} m, yaw_MAE={yaw_mae_deg:.3f} deg")
        assert pos_mae < 0.03, f"{split_name} pos MAE {pos_mae:.4f} m >= 0.03 m"
        assert yaw_mae_deg < 2.0, f"{split_name} yaw MAE {yaw_mae_deg:.3f} deg >= 2.0 deg"


# Small-dataset edge case (N < K) fits cleanly without NaNs or crashes.
def test_rvq_small_dataset():
    tiny = _generate_quadruped_chunks(12, seed=11)
    rvq = fit_rvq_bundle(tiny, levels=(64, 64, 64), seed=11, max_iter=15)
    for cb in rvq.codebooks:
        assert cb.shape == (64, 30)
        assert np.all(np.isfinite(cb))
    codes = rvq.encode(tiny[0])
    recon, _ = rvq.decode(codes)
    assert recon.shape == (10, 3)


# SlowFast 5-tier invariants across short (1, 3), mid (50), long (400), and boundary lengths.
def test_slowfast_five_tier_sampling():
    # Step 0: dense current overrides anchor (no anchor segment emitted).
    segs_0 = sample_slowfast_history(0)
    assert [s.tier for s in segs_0] == ["current"]
    assert segs_0[0].frame_indices == (0, 0)
    assert segs_0[0].pool_factor == 1

    # Short 3-frame episode (current_idx=2): fast + current, frame 0 preserved.
    segs_short = sample_slowfast_history(2)
    assert [s.tier for s in segs_short] == ["fast", "current"]
    assert segs_short[0].frame_indices[0] == 0
    assert segs_short[-1].frame_indices == (1, 2)

    # Mid 50-frame episode (current_idx=49): anchor + mid + fast + current.
    segs_mid = sample_slowfast_history(49)
    assert [s.tier for s in segs_mid] == ["anchor", "mid", "fast", "current"]
    assert [s.pool_factor for s in segs_mid] == [4, 2, 2, 1]
    assert segs_mid[0].frame_indices == (0, 1)

    # Long 400-frame episode (current_idx=399): all 5 tiers active.
    segs_long = sample_slowfast_history(399)
    assert [s.tier for s in segs_long] == ["anchor", "long", "mid", "fast", "current"]
    assert [s.pool_factor for s in segs_long] == [4, 4, 2, 2, 1]
    assert segs_long[0].frame_indices == (0, 1)
    assert len(segs_long[1].frame_indices) == 28  # 14 pairs
    assert len(segs_long[2].frame_indices) == 20  # 10 burst pairs stride 6
    assert len(segs_long[3].frame_indices) == 32  # age 2..33
    assert segs_long[4].frame_indices == (398, 399)

    # Exhaustive invariant sweep across boundary lengths.
    for cur_idx in [*range(0, 105), 150, 399]:
        segs = sample_slowfast_history(cur_idx)
        assert segs[0].frame_indices[0] == 0
        assert segs[-1].frame_indices[-1] == cur_idx
        prev_max = -1
        for seg in segs:
            assert len(seg.frame_indices) >= 2 and len(seg.frame_indices) % 2 == 0
            assert list(seg.frame_indices) == sorted(seg.frame_indices)
            assert seg.frame_indices[0] > prev_max
            assert all(ts <= 0.0 for ts in seg.relative_timestamps_s)
            prev_max = seg.frame_indices[-1]
        assert segs[-1].relative_timestamps_s[-1] == 0.0


# Prompt, embodiment conditioning, and dual-channel target token codec round-trip.
def test_prompt_target_token_roundtrip():
    embod = resolve_thunder_embodiment()
    segs = sample_slowfast_history(49)
    prompt = build_prompt("Go to the red parcel box.", embod, segs)
    assert build_embodiment_sentence(embod) in prompt
    assert "Your body: a quadruped robot, radius" in prompt
    assert "Trajectory tokens are normalized by these limits." in prompt
    assert prompt.endswith(QWEN35_ASSISTANT_PREFIX)

    chunks = _generate_quadruped_chunks(60, seed=5)
    rvq = fit_rvq_bundle(chunks, levels=(64, 64, 64), seed=5, max_iter=15)

    # Visible affordance + visible object.
    codes = rvq.encode(chunks[1])
    pt = PointingLabel(apos_xy=(505, 625), opos_xy=(415, 385), opos_visible=True)
    target = format_target_tokens(pt, codes, posxy_axis_bins=100)
    assert target.startswith("<apos><pos_50><pos_62><opos><pos_41><pos_38><act_l0_")
    parsed = parse_model_output(target, posxy_axis_bins=100, levels=rvq.manifest.levels)
    assert parsed.pointing == pt
    assert parsed.rvq_codes == codes
    decoded_wp, is_stop = rvq.decode(parsed.rvq_codes)
    assert decoded_wp.shape == (10, 3) and not is_stop

    # State token (<pwait>) + invisible object (<novis>) + STOP RVQ codes.
    pt_wait = PointingLabel(apos_state="pwait", opos_visible=False)
    stop_codes = rvq.encode(np.zeros((10, 3)), is_stop=True)
    target_wait = format_target_tokens(pt_wait, stop_codes, posxy_axis_bins=100)
    assert target_wait.startswith("<apos><pwait><opos><novis><act_l0_0><act_l1_0><act_l2_0>")
    parsed_wait = parse_model_output(target_wait, posxy_axis_bins=100, levels=rvq.manifest.levels)
    assert parsed_wait.pointing == pt_wait
    assert parsed_wait.rvq_codes == stop_codes
    _, wait_stop = rvq.decode(parsed_wait.rvq_codes)
    assert wait_stop is True

    # Default LightNav-0.5 vocabulary expansion size: 7 structural + 100 pos + 768 RVQ = 875.
    vocab = build_special_tokens(posxy_axis_bins=100, levels=(256, 256, 256))
    assert len(vocab) == 875
    assert len(set(vocab)) == 875


# Shard reader, lazy torch dataset, shard merge, and train_sft --dry-run on CPU.
def test_shards_and_sft_dry_run(tmp_path: Path):
    ds_a = _write_synthetic_shard_dir(tmp_path / "ds_a", "ep_office_0001", num_frames=8)
    ds_b = _write_synthetic_shard_dir(tmp_path / "ds_b", "ep_office_0002", num_frames=6)
    merged = tmp_path / "merged"
    merge_info = merge_shard_datasets([ds_a, ds_b], merged)
    assert merge_info["num_shards"] == 2
    assert merge_info["num_index_entries"] == 2

    chunks = _generate_quadruped_chunks(80, seed=13)
    rvq = fit_rvq_bundle(chunks, levels=(64, 64, 64), seed=13, max_iter=15)
    rvq_dir = rvq.save(tmp_path / "rvq")

    ds = VLNShardDataset(merged, rvq)
    assert len(ds) == 14
    prompt, target, seg_paths, seg_pools, meta = ds[7]
    assert prompt.endswith(QWEN35_ASSISTANT_PREFIX)
    assert target.startswith("<apos><pstop>")
    assert meta["is_stop"] is True
    assert len(seg_paths) == len(seg_pools)
    assert read_frame_bytes(merged, seg_paths[-1][-1]).startswith(b"\xff\xd8")

    # Cross-slice check: read shards written directly by ShardedDatasetExporter.
    exp_src = tmp_path / "exp_frames"
    ep_id = "ep_exporter_0001"
    embod = resolve_thunder_embodiment()
    exp_frames: list[VLNFrameSample] = []
    for i in range(4):
        rel = f"frames/{i:04d}.jpg"
        img_out = exp_src / ep_id / rel
        img_out.parent.mkdir(parents=True, exist_ok=True)
        img_out.write_bytes(_make_jpeg_bytes((70 + i * 20, 90, 140)))
        exp_frames.append(
            VLNFrameSample(
                frame_idx=i,
                timestamp_s=round(i * 0.1, 3),
                rgb_relpath=rel,
                pose_6dof=(0.1 * i, 0.0, 0.45, 0.0, 0.0, 0.0),
                pointing=PointingLabel(apos_xy=(500, 600), opos_visible=False),
                se2_waypoints=tuple((0.08 * (k + 1), 0.0, 0.0) for k in range(10)),
                is_stop=(i == 3),
            )
        )
    exp_rec = VLNEpisodeRecord(
        episode_id=ep_id,
        world_id="office_floor_3000m2",
        seed=7,
        task_type="route",
        instruction="Go straight down the corridor.",
        instruction_zh="沿走廊直行。",
        target_object_id=None,
        embodiment=embod,
        camera=CameraModelSpec(),
        frames=tuple(exp_frames),
    )
    exp_out = tmp_path / "exporter_out"
    with ShardedDatasetExporter(exp_out) as exporter:
        exporter.add_episode(exp_rec, frames_root=exp_src)
    exp_ds = VLNShardDataset(exp_out, rvq)
    assert len(exp_ds) == 4
    _, exp_target, exp_seg_paths, _, _ = exp_ds[3]
    assert "<act_l0_0><act_l1_0><act_l2_0>" in exp_target
    assert read_frame_bytes(exp_out, exp_seg_paths[-1][-1]).startswith(b"\xff\xd8")

    # Lazy VLNTorchDataset works locally without torch.
    torch_ds = VLNTorchDataset(merged, rvq, load_images=True)
    try:
        item = torch_ds[2]
        assert item["segment_images"][-1][-1].size == (64, 36)
    finally:
        torch_ds.close()

    ckpt_out = tmp_path / "dry_ckpt"
    cfg = SFTConfig(
        shards_dir=str(merged),
        rvq_bundle=str(rvq_dir),
        output_dir=str(ckpt_out),
        dry_run=True,
    )
    summary = run_dry_run(cfg)
    assert summary["ok"] is True
    assert summary["checked_samples"] == 14
    assert summary["verified_tar_frame"] is True
    assert summary["vocab_tokens_added"] == 7 + 100 + 192
    assert (ckpt_out / "eval_config.json").is_file()
    assert (ckpt_out / "action_tokenizer" / "manifest.json").is_file()

    # CLI entrypoint --dry-run returns exit code 0.
    rc = train_sft_main(
        ["--dry-run", "--shards-dir", str(merged), "--rvq-bundle", str(rvq_dir), "--output-dir", str(ckpt_out)]
    )
    assert rc == 0


# DAgger failure miner and GRPO config sanity check.
def test_dagger_and_grpo_config(tmp_path: Path):
    traces_file = tmp_path / "eval_traces.jsonl"
    rows = [
        {"episode_id": "ep_ok", "world_id": "office", "seed": 1, "success": True, "spl": 0.92, "collision_count": 0, "goal_error_m": 0.3},
        {"episode_id": "ep_col", "world_id": "office", "seed": 7, "success": False, "spl": 0.0, "collision_count": 2, "goal_error_m": 4.2, "failure_reason": "blocked_corridor", "corridor_xy": [5.5, -2.0]},
        {"episode_id": "ep_ped", "world_id": "mall", "seed": 9, "success": False, "spl": 0.1, "collision_count": 1, "goal_error_m": 2.5, "failure_reason": "crowd_wait_fail"},
    ]
    traces_file.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")

    traces = load_eval_traces(traces_file)
    targets = mine_failure_targets(traces, max_targets=10)
    assert len(targets) == 2
    assert targets[0].seed == 7 and targets[0].adversarial_block_enabled is True
    assert targets[1].seed == 9 and targets[1].crowd_count > 4

    plan = run_dagger_round(
        eval_traces_path=traces_file,
        base_shards_dir=tmp_path / "base",
        work_dir=tmp_path / "dagger",
        round_idx=1,
        plan_only=True,
    )
    assert plan["num_targets"] == 2
    assert (tmp_path / "dagger" / "round_01" / "dagger_plan.json").is_file()

    # Every generated DAgger command must invoke generate_dataset.py with valid matching flags.
    ds_parser = build_dataset_parser()
    for target, cmd in zip(targets, plan["generator_commands"]):
        assert cmd[1] == "sim/scripts/vln/generate_dataset.py"
        parsed = ds_parser.parse_args(cmd[2:])
        assert parsed.worlds == [target.world_id]
        assert parsed.seeds == 1
        assert parsed.base_seed == target.seed
        assert parsed.episodes == 8
        assert parsed.obstacle_count == target.obstacle_count
        assert parsed.crowd_count == target.crowd_count
        assert parsed.no_detour is (not target.adversarial_block_enabled)

    # Non-detour target emits --no-detour and parses cleanly too.
    no_detour_cmd = build_generator_command(
        DaggerTarget(
            world_id="office_floor_3000m2",
            seed=12,
            priority=1.5,
            obstacle_count=10,
            crowd_count=2,
            adversarial_block_enabled=False,
            reason="goal_miss",
        ),
        output_dir=tmp_path / "no_detour_out",
    )
    parsed_nd = ds_parser.parse_args(no_detour_cmd[2:])
    assert parsed_nd.no_detour is True and parsed_nd.base_seed == 12

    # EvalReport-shaped JSON emitted by ClosedLoopEvaluator is accepted by load_eval_traces.
    eval_report_file = tmp_path / "eval_report.json"
    eval_report_file.write_text(
        json.dumps(
            {
                "episodes": [
                    {
                        "episode_id": "ep_eval_fail",
                        "world_mjcf": "work/office_floor_3000m2/world.xml",
                        "success": False,
                        "SPL": 0.0,
                        "NE": 3.4,
                        "collision_count": 1,
                        "termination_reason": "max_steps",
                        "final_pose_xyzyaw": [12.0, 15.5, 0.0, 0.1],
                    }
                ]
            }
        ),
        encoding="utf-8",
    )
    eval_traces = load_eval_traces(eval_report_file)
    assert len(eval_traces) == 1
    assert eval_traces[0].world_id == "office_floor_3000m2"
    assert eval_traces[0].goal_error_m == 3.4
    assert eval_traces[0].failure_reason == "max_steps"
    assert eval_traces[0].corridor_xy == (12.0, 15.5)

    grpo_cfg = yaml.safe_load(Path("training/vln/grpo_config.yaml").read_text(encoding="utf-8"))
    assert grpo_cfg["algorithm"]["method"] == "grpo"
    for key in ("arrival_success", "spl_progress", "collision_penalty", "wait_obstacle_compliance", "stop_accuracy"):
        assert key in grpo_cfg["rewards"]


# Live localhost serve_policy --backend mock HTTP/1.1 keep-alive contract test.
def test_policy_server_mock_http(tmp_path: Path):
    chunks = _generate_quadruped_chunks(60, seed=21)
    rvq = fit_rvq_bundle(chunks, levels=(64, 64, 64), seed=21, max_iter=15)
    backend = MockPolicyBackend(rvq=rvq)
    server = create_policy_server("127.0.0.1", 0, backend)
    host, port = server.server_address[:2]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()

    img_b64 = base64.b64encode(_make_jpeg_bytes()).decode("ascii")
    conn = http.client.HTTPConnection(host, port, timeout=5.0)
    try:
        # GET /health
        conn.request("GET", "/health")
        resp = conn.getresponse()
        health = json.loads(resp.read().decode("utf-8"))
        assert resp.status == 200 and health["ok"] is True and health["backend"] == "mock"

        # POST /predict (keep-alive request 1: forward move)
        body1 = json.dumps({
            "image_b64": img_b64,
            "instruction": "Walk down the corridor toward the green cabinet.",
            "pose": [1.0, 2.0, 0.45, 0.1],
            "reset": True,
        }).encode("utf-8")
        conn.request("POST", "/predict", body=body1, headers={"Content-Type": "application/json", "Connection": "keep-alive"})
        r1 = conn.getresponse()
        d1 = json.loads(r1.read().decode("utf-8"))
        assert r1.status == 200
        for field in (
            "target_visible",
            "object_point",
            "affordance_point",
            "waypoints",
            "is_stop",
            "is_wait",
            "confidence",
            "latency_ms",
            "reason",
        ):
            assert field in d1
        assert d1["target_visible"] is True
        assert d1["is_stop"] is False and d1["is_wait"] is False
        assert len(d1["waypoints"]) == 10
        assert 0.0 <= d1["object_point"][0] <= 1.0 and 0.0 <= d1["affordance_point"][1] <= 1.0

        # POST /predict (keep-alive request 2: wait at obstacle)
        body2 = json.dumps({
            "image_b64": img_b64,
            "instruction": "Wait for the pedestrian to pass.",
            "pose": [1.2, 2.0, 0.45, 0.1],
        }).encode("utf-8")
        conn.request("POST", "/predict", body=body2, headers={"Content-Type": "application/json", "Connection": "keep-alive"})
        r2 = conn.getresponse()
        d2 = json.loads(r2.read().decode("utf-8"))
        assert r2.status == 200 and d2["is_wait"] is True and d2["is_stop"] is True

        # POST /predict (keep-alive request 3: stop at target)
        body3 = json.dumps({
            "image_b64": img_b64,
            "instruction": "Stop right here at the destination.",
            "pose": [1.2, 2.0, 0.45, 0.1],
        }).encode("utf-8")
        conn.request("POST", "/predict", body=body3, headers={"Content-Type": "application/json", "Connection": "keep-alive"})
        r3 = conn.getresponse()
        d3 = json.loads(r3.read().decode("utf-8"))
        assert r3.status == 200 and d3["is_stop"] is True and d3["is_wait"] is False

        # Bad request returns 400.
        conn.request("POST", "/predict", body=b'{"instruction": ""}', headers={"Content-Type": "application/json"})
        r4 = conn.getresponse()
        r4.read()
        assert r4.status == 400
    finally:
        conn.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)
