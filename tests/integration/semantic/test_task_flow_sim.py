"""The offline LLM-to-scene task flow remains executable and motion-free."""

from sim.evaluation.task_flow import run


def test_task_flow_simulation_resolves_both_subgoals_without_motion() -> None:
    report = run()

    assert report["passed"] is True
    assert [step["status"] for step in report["steps"]] == ["candidate", "resolved"]
    assert report["steps"][1]["candidate_id"] == "box-1"
    assert report["scene"]["hierarchy_errors"] == []
    assert report["motion_commands"] == []
