"""Failure-driven DAgger orchestrator for LingTu VLN policy refinement.

Loads closed-loop eval traces, mines high-error worlds/seeds/corridors, dispatches
targeted ``sim/scripts/vln/generate_dataset.py`` rollouts with denser obstacles and
adversarial detours, and merges shards for the next SFT round.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

# Support direct invocation: `python training/vln/dagger_loop.py ...`
_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from sim.tools.vln_sim.contracts import write_json
from training.vln.dataset import merge_shard_datasets


@dataclass(frozen=True)
class EvalTraceSummary:
    """Normalized per-episode closed-loop evaluation outcome."""

    episode_id: str
    world_id: str
    seed: int
    success: bool
    spl: float = 0.0
    collision_count: int = 0
    goal_error_m: float = 0.0
    failure_reason: str = ""
    corridor_xy: tuple[float, float] | None = None

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> EvalTraceSummary:
        xy_raw = data.get("corridor_xy") or data.get("failure_xy") or data.get("final_pose_xyzyaw")
        corridor_xy = (
            (float(xy_raw[0]), float(xy_raw[1]))
            if isinstance(xy_raw, (list, tuple)) and len(xy_raw) >= 2
            else None
        )
        world_id = str(data.get("world_id") or "").strip()
        if not world_id:
            mjcf = str(data.get("world_mjcf") or "")
            for known in ("office_floor_3000m2", "factory_park_hf"):
                if known in mjcf:
                    world_id = known
                    break
            if not world_id:
                world_id = Path(mjcf).stem if mjcf else "unknown_world"
        return cls(
            episode_id=str(data.get("episode_id", "")),
            world_id=world_id,
            seed=int(data.get("seed", 0)),
            success=bool(data.get("success", False)),
            spl=float(data.get("spl", data.get("SPL", 0.0))),
            collision_count=int(data.get("collision_count", 0)),
            goal_error_m=float(data.get("goal_error_m", data.get("NE", 0.0))),
            failure_reason=str(data.get("failure_reason", data.get("termination_reason", ""))),
            corridor_xy=corridor_xy,
        )


@dataclass(frozen=True)
class DaggerTarget:
    """Targeted data-generation recipe mined from one high-error eval failure."""

    world_id: str
    seed: int
    priority: float
    obstacle_count: int
    crowd_count: int
    adversarial_block_enabled: bool
    reason: str
    corridor_xy: tuple[float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        out = asdict(self)
        out["corridor_xy"] = None if self.corridor_xy is None else list(self.corridor_xy)
        return out


def _read_trace_file(path: Path) -> list[dict[str, Any]]:
    if path.suffix.lower() == ".jsonl":
        return [
            json.loads(line)
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
    raw = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(raw, list):
        return [r for r in raw if isinstance(r, dict)]
    if isinstance(raw, dict):
        for key in ("episodes", "traces", "results"):
            if isinstance(raw.get(key), list):
                return [r for r in raw[key] if isinstance(r, dict)]
        if "episode_id" in raw:
            return [raw]
    return []


def load_eval_traces(eval_path: Path) -> list[EvalTraceSummary]:
    """Load evaluation trace rows from a JSON/JSONL file or directory."""
    p = Path(eval_path)
    files = sorted(list(p.glob("*.jsonl")) + list(p.glob("*.json"))) if p.is_dir() else [p]
    traces: list[EvalTraceSummary] = []
    for f in files:
        for row in _read_trace_file(f):
            traces.append(EvalTraceSummary.from_dict(row))
    return traces


def mine_failure_targets(
    traces: Sequence[EvalTraceSummary],
    *,
    max_targets: int = 32,
    goal_error_threshold_m: float = 1.5,
    base_obstacle_count: int = 14,
    obstacle_bump: int = 6,
    base_crowd_count: int = 4,
    crowd_bump: int = 2,
) -> list[DaggerTarget]:
    """Rank failed or collision-prone seeds/corridors for targeted DAgger rollouts."""
    best_by_key: dict[tuple[str, int], DaggerTarget] = {}
    for tr in traces:
        is_hard = (
            (not tr.success)
            or tr.collision_count > 0
            or tr.goal_error_m > goal_error_threshold_m
        )
        if not is_hard:
            continue

        priority = (
            (3.0 if not tr.success else 0.0)
            + 2.0 * float(tr.collision_count)
            + min(float(max(0.0, tr.goal_error_m)), 10.0)
            + max(0.0, 1.0 - tr.spl)
        )
        reason_l = tr.failure_reason.lower()
        needs_crowd = "crowd" in reason_l or "ped" in reason_l or "wait" in reason_l
        needs_detour = tr.collision_count > 0 or "block" in reason_l or "detour" in reason_l or not tr.success

        target = DaggerTarget(
            world_id=tr.world_id,
            seed=tr.seed,
            priority=round(priority, 3),
            obstacle_count=base_obstacle_count + (obstacle_bump if needs_detour else 0),
            crowd_count=base_crowd_count + (crowd_bump if needs_crowd else 0),
            adversarial_block_enabled=needs_detour,
            reason=tr.failure_reason or ("collision" if tr.collision_count > 0 else "goal_miss"),
            corridor_xy=tr.corridor_xy,
        )
        key = (tr.world_id, tr.seed)
        prev = best_by_key.get(key)
        if prev is None or target.priority > prev.priority:
            best_by_key[key] = target

    ranked = sorted(best_by_key.values(), key=lambda t: (-t.priority, t.world_id, t.seed))
    return ranked[: max(0, int(max_targets))]


def build_generator_command(
    target: DaggerTarget,
    *,
    output_dir: Path,
    python_exe: str = sys.executable,
    generator_script: str | Path = "sim/scripts/vln/generate_dataset.py",
    episodes_per_target: int = 8,
) -> list[str]:
    """Construct targeted ``sim/scripts/vln/generate_dataset.py`` CLI command for one failure."""
    cmd = [
        python_exe,
        Path(generator_script).as_posix(),
        "--worlds",
        target.world_id,
        "--seeds",
        "1",
        "--base-seed",
        str(target.seed),
        "--episodes",
        str(int(episodes_per_target)),
        "--obstacle-count",
        str(int(target.obstacle_count)),
        "--crowd-count",
        str(int(target.crowd_count)),
        "--out-dir",
        Path(output_dir).as_posix(),
    ]
    if not target.adversarial_block_enabled:
        cmd.append("--no-detour")
    return cmd


def run_dagger_round(
    *,
    eval_traces_path: Path,
    base_shards_dir: Path,
    work_dir: Path,
    round_idx: int,
    rvq_bundle: Path | None = None,
    max_targets: int = 32,
    episodes_per_target: int = 8,
    plan_only: bool = True,
    python_exe: str = sys.executable,
) -> dict[str, Any]:
    """Plan and optionally execute one failure-driven DAgger rollout + shard merge round."""
    round_dir = Path(work_dir) / f"round_{int(round_idx):02d}"
    rollouts_root = round_dir / "rollouts"
    merged_dir = round_dir / "merged_dataset"
    round_dir.mkdir(parents=True, exist_ok=True)

    traces = load_eval_traces(eval_traces_path)
    targets = mine_failure_targets(traces, max_targets=max_targets)

    rollout_dirs: list[Path] = []
    commands: list[list[str]] = []
    for idx, target in enumerate(targets):
        out_dir = rollouts_root / f"target_{idx:03d}_{target.world_id}_s{target.seed}"
        rollout_dirs.append(out_dir)
        commands.append(
            build_generator_command(
                target,
                output_dir=out_dir,
                python_exe=python_exe,
                episodes_per_target=episodes_per_target,
            )
        )

    merge_summary: dict[str, Any] | None = None
    if not plan_only:
        for cmd in commands:
            subprocess.run(cmd, check=True)
        existing_sources = [Path(base_shards_dir), *[d for d in rollout_dirs if d.exists()]]
        merge_summary = merge_shard_datasets(existing_sources, merged_dir)

    sft_cmd = [
        python_exe,
        "-m",
        "training.vln.train_sft",
        "--shards-dir",
        merged_dir.as_posix(),
        "--rvq-bundle",
        (Path(rvq_bundle).as_posix() if rvq_bundle is not None else "<rvq_bundle>"),
        "--output-dir",
        (round_dir / "sft_ckpt").as_posix(),
    ]

    plan = {
        "schema": "lingtu.vln_dagger.v1",
        "round_idx": int(round_idx),
        "plan_only": bool(plan_only),
        "num_eval_traces": len(traces),
        "num_targets": len(targets),
        "targets": [t.to_dict() for t in targets],
        "generator_commands": commands,
        "merged_dataset_dir": merged_dir.as_posix(),
        "merge_summary": merge_summary,
        "next_sft_command": sft_cmd,
    }
    write_json(round_dir / "dagger_plan.json", plan)
    return plan


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Failure-driven DAgger orchestrator for VLN")
    parser.add_argument("--eval-traces", required=True, help="Eval trace JSON/JSONL file or dir")
    parser.add_argument("--base-shards", required=True, help="Previous round dataset dir to merge with")
    parser.add_argument("--work-dir", default="artifacts/vln_dagger", help="Output dir for DAgger rounds")
    parser.add_argument("--rvq-bundle", default=None, help="RVQ bundle path for next SFT command")
    parser.add_argument("--round", type=int, default=1, help="DAgger round index")
    parser.add_argument("--max-targets", type=int, default=32)
    parser.add_argument("--episodes-per-target", type=int, default=8)
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Execute targeted generate_dataset commands and merge shards (default is plan-only)",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    ns = parse_args(argv)
    plan = run_dagger_round(
        eval_traces_path=Path(ns.eval_traces),
        base_shards_dir=Path(ns.base_shards),
        work_dir=Path(ns.work_dir),
        round_idx=ns.round,
        rvq_bundle=Path(ns.rvq_bundle) if ns.rvq_bundle else None,
        max_targets=ns.max_targets,
        episodes_per_target=ns.episodes_per_target,
        plan_only=not ns.execute,
    )
    print(json.dumps(plan, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
