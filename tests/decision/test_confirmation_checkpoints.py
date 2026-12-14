"""Scoring contracts for robot poses captured during object confirmation."""

import json
from pathlib import Path

from sim.evaluation.ai2thor.bridge import MultiGoalEvaluator
from sim.evaluation.ai2thor.compound_runner import _confirmation_checkpoint
from sim.scripts.mujoco.rgbd_visual_explore_acceptance import assess


def test_thor_confirmation_checkpoint():
    reachable = [{"x": 2.0, "y": 0.8, "z": i * 0.25} for i in range(33)]
    objects = [
        {"objectType": "Bed", "position": {"x": 2.0, "y": 0.3, "z": 4.5}},
        {"objectType": "Chair", "position": {"x": 2.0, "y": 0.3, "z": 8.0}},
    ]
    evaluator = MultiGoalEvaluator(reachable, objects, ["Bed", "Chair"], reachable[0])
    checkpoints = [
        _confirmation_checkpoint({"robot_position": [3.8, -2.0, 0.8], "position": [4.5, -2.0, 0.3]}),
        _confirmation_checkpoint({"robot_position": [6.0, -2.0, 0.8], "position": [8.0, -2.0, 0.3]}),
    ]

    result = evaluator.score_episode(
        run_succeeded=True,
        subgoal_checkpoints=checkpoints,
        total_path_length_m=8.0,
    )

    assert checkpoints[0]["pos_unity"] == {"x": 2.0, "y": 0.8, "z": 3.8}
    assert [subgoal["final_dist_m"] for subgoal in result["subgoals"]] == [0.7, 2.0]
    assert [subgoal["success_1_5m"] for subgoal in result["subgoals"]] == [True, False]


def test_final_confirmation_receipt():
    from sim.scripts.mujoco.rgbd_visual_explore_worker import _record_checkpoints

    motion = {"x": 70.0, "y": 46.0, "z": 0.6, "yaw": 1.0}
    targets = [{
        "label": "cart", "object_id": "t1", "position": [58.7, 32.1, 0.4],
        "robot_position": [58.7, 31.1, 0.6], "timestamp": 1.0,
    }]
    checkpoints = []
    _record_checkpoints(checkpoints, targets, motion)
    targets.append({**targets[0], "object_id": "t2", "timestamp": 2.0})
    _record_checkpoints(checkpoints, targets, motion)
    assert [cp["object_id"] for cp in checkpoints] == ["t1", "t2"]
    assert checkpoints[-1]["observation_ts"] == 2.0
    assert checkpoints[-1]["robot_position"] == [58.7, 31.1, 0.6]


# The later motion row is far from the cart and near the rack.
def test_mujoco_confirmation_checkpoint(tmp_path: Path):
    (tmp_path / "motion.jsonl").write_text(
        json.dumps({"x": 70.0, "y": 46.0, "driving": True}) + "\n",
        encoding="utf-8",
    )
    report = {
        "agent_mode": True,
        "found_verified": True,
        "accepted_goals": 2,
        "completed_targets": [
            {"x": 70.0, "y": 46.0, "robot_position": [58.7, 31.1, 0.6]},
            {
                "x": 70.0, "y": 46.0,
                "robot_position": [57.781, 42.771, 0.6],
                "target_position": [72.5, 45.0, 1.8],
            },
        ],
    }
    (tmp_path / "rgbd-explore-report.json").write_text(json.dumps(report), encoding="utf-8")

    result = assess(tmp_path, target_preset="compound_cart_rack")

    cart, rack = result["subgoals"]
    assert cart["checkpoint_xy"] == [58.7, 31.1]
    assert cart["verified"] is True
    assert rack["checkpoint_xy"] == [57.781, 42.771]
    assert rack["surface_dist_m"] == 13.519
    assert rack["agent_confirmed"] is True
    assert rack["verified"] is False
    assert result["blockers"] == ["compound_subgoal_failed:storage_rack"]
    assert result["robot_final_xy"] == [70.0, 46.0]
