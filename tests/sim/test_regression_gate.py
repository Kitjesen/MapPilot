"""Tests for the offline fixed-set regression gate (Navigent P3)."""

from __future__ import annotations

import json
from pathlib import Path

from sim.evaluation.regression_gate import (
    EpisodeOutcome,
    evaluate_gate,
    load_outcomes,
    load_task_set,
    main,
)


# Verify loading AI2-THOR summary.json and results.jsonl formats.
def test_load_ai2thor_formats(tmp_path: Path):
    base_dir = tmp_path / "ai2thor_summary"
    base_dir.mkdir()
    summary = {
        "results": [
            {
                "episode": "ep_00_bed_chair",
                "skipped": False,
                "all_success_1_5m": False,
                "spl_1_5m": 0.0,
                "vlm_calls": 6,
                "physical_steps": 45,
                "execution_critic": {"total_alerts": 3},
                "route_reviews": 2,
                "clause_ledger": {"audit_alerts": [{"clause_id": 1}]},
                "elapsed_s": 12.5,
            },
            {
                "episode": "ep_01_skipped",
                "skipped": True,
                "all_success_1_5m": False,
            },
        ]
    }
    (base_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")

    outcomes = load_outcomes(base_dir)
    assert list(outcomes) == ["ep_00_bed_chair"]
    ep = outcomes["ep_00_bed_chair"]
    assert ep.success is False
    assert ep.spl == 0.0
    assert ep.vlm_calls == 6
    assert ep.critic_alerts == 3
    assert ep.route_reviews == 2
    assert ep.clause_alerts == 1
    assert ep.steps == 45

    jsonl_path = tmp_path / "results.jsonl"
    jsonl_path.write_text(
        json.dumps({"episode": "ep_a", "success_1_5m": True, "spl_1_0m": 0.75, "vlm_calls": 4, "clause_alerts": 2})
        + "\n",
        encoding="utf-8",
    )
    jsonl_out = load_outcomes(jsonl_path)
    assert jsonl_out["ep_a"].success is True
    assert jsonl_out["ep_a"].spl == 0.75
    assert jsonl_out["ep_a"].clause_alerts == 2


# Verify loading nested MuJoCo rgbd-explore-report.json directories.
def test_load_mujoco_worker_dirs(tmp_path: Path):
    ep1 = tmp_path / "ep_01_crate"
    ep2 = tmp_path / "ep_02_hydrant"
    ep1.mkdir()
    ep2.mkdir()
    (ep1 / "rgbd-explore-report.json").write_text(
        json.dumps(
            {
                "found_verified": True,
                "vlm_calls": 5,
                "steps": [
                    {"step": 1, "critic_alerts": ["stall"]},
                    {"step": 2, "critic_alerts": []},
                ],
                "visual_search": {"route_reviews": 1},
                "clause_ledger": {"audit_alerts": [{"clause_id": 1}, {"clause_id": 2}]},
            }
        ),
        encoding="utf-8",
    )
    (ep2 / "rgbd-explore-report.json").write_text(
        json.dumps(
            {
                "agent_state": "failed",
                "vlm_calls": 9,
                "execution_critic": {"total_alerts": 4},
                "route_reviews": 3,
            }
        ),
        encoding="utf-8",
    )

    loaded = load_outcomes(tmp_path)
    assert set(loaded) == {"ep_01_crate", "ep_02_hydrant"}
    assert loaded["ep_01_crate"].success is True
    assert loaded["ep_01_crate"].critic_alerts == 1
    assert loaded["ep_01_crate"].route_reviews == 1
    assert loaded["ep_01_crate"].clause_alerts == 2
    assert loaded["ep_01_crate"].steps == 2
    assert loaded["ep_02_hydrant"].success is False
    assert loaded["ep_02_hydrant"].critic_alerts == 4
    assert loaded["ep_02_hydrant"].route_reviews == 3


# Verify repaired > regressions gating, strict regression cap, tie flag, and missing tasks.
def test_fixed_set_admission_rules():
    base = {
        "t1": EpisodeOutcome("t1", success=True, spl=0.8, vlm_calls=4, critic_alerts=1),
        "t2": EpisodeOutcome("t2", success=False, spl=0.0, vlm_calls=8, critic_alerts=3),
        "t3": EpisodeOutcome("t3", success=False, spl=0.0, vlm_calls=7, critic_alerts=2),
        "t4": EpisodeOutcome("t4", success=True, spl=0.6, vlm_calls=5, critic_alerts=0),
    }
    cand_pass = {
        "t1": EpisodeOutcome("t1", success=True, spl=0.85, vlm_calls=3, critic_alerts=0),
        "t2": EpisodeOutcome("t2", success=True, spl=0.70, vlm_calls=5, critic_alerts=1),
        "t3": EpisodeOutcome("t3", success=True, spl=0.55, vlm_calls=6, critic_alerts=1),
        "t4": EpisodeOutcome("t4", success=False, spl=0.0, vlm_calls=6, critic_alerts=2),
    }

    admitted = evaluate_gate(base, cand_pass, task_ids=["t1", "t2", "t3", "t4"])
    assert admitted.admitted is True
    assert admitted.repaired == ["t2", "t3"]
    assert admitted.regressions == ["t4"]
    assert admitted.net_gain == 1
    assert admitted.baseline_sr == 0.5
    assert admitted.candidate_sr == 0.75
    assert admitted.baseline_spl == 0.35
    assert admitted.candidate_spl == 0.525

    capped = evaluate_gate(base, cand_pass, task_ids=["t1", "t2", "t3", "t4"], max_regressions=0)
    assert capped.admitted is False
    assert capped.reason == "regressions_exceed_limit(1>0)"

    tie_rejected = evaluate_gate(base, base, task_ids=["t1", "t2"])
    assert tie_rejected.admitted is False

    tie_allowed = evaluate_gate(base, base, task_ids=["t1", "t2"], allow_tie=True)
    assert tie_allowed.admitted is True
    assert tie_allowed.reason == "tie_zero_regressions"

    incomplete = evaluate_gate(base, cand_pass, task_ids=["t1", "t_missing"])
    assert incomplete.admitted is False
    assert incomplete.reason == "incomplete_task_set"
    assert incomplete.missing_in_baseline == ["t_missing"]
    assert incomplete.missing_in_candidate == ["t_missing"]


# Verify CLI exit codes, fixed manifest loading, and JSON report export.
def test_regression_gate_cli(tmp_path: Path):
    base_dir = tmp_path / "base"
    cand_dir = tmp_path / "cand"
    bad_dir = tmp_path / "bad"
    for d in (base_dir, cand_dir, bad_dir):
        d.mkdir()

    (base_dir / "summary.json").write_text(
        json.dumps({"results": [{"episode": "ep1", "success": False}, {"episode": "ep2", "success": True}]}),
        encoding="utf-8",
    )
    (cand_dir / "summary.json").write_text(
        json.dumps({"results": [{"episode": "ep1", "success": True}, {"episode": "ep2", "success": True}]}),
        encoding="utf-8",
    )
    (bad_dir / "summary.json").write_text(
        json.dumps({"results": [{"episode": "ep1", "success": False}, {"episode": "ep2", "success": False}]}),
        encoding="utf-8",
    )

    txt_manifest = tmp_path / "tasks.txt"
    txt_manifest.write_text("# fixed eval set\nep1\n\nep2\nep1\n", encoding="utf-8")
    assert load_task_set(txt_manifest) == ["ep1", "ep2"]

    json_manifest = tmp_path / "tasks.json"
    json_manifest.write_text(json.dumps({"tasks": [{"task_id": "ep1"}, {"task_id": "ep2"}]}), encoding="utf-8")
    assert load_task_set(json_manifest) == ["ep1", "ep2"]

    out_json = tmp_path / "out" / "gate.json"
    rc_ok = main([
        "--baseline", str(base_dir),
        "--candidate", str(cand_dir),
        "--task-set", str(txt_manifest),
        "--json-out", str(out_json),
        "--json",
    ])
    assert rc_ok == 0
    saved = json.loads(out_json.read_text(encoding="utf-8"))
    assert saved["admitted"] is True
    assert saved["repaired"] == ["ep1"]

    rc_fail = main([
        "--baseline", str(base_dir),
        "--candidate", str(bad_dir),
        "--task-set", str(json_manifest),
    ])
    assert rc_fail == 1
