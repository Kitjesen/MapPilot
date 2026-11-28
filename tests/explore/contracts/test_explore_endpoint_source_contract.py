from pathlib import Path

_ENDPOINT_SOURCE = Path("src/kernels/nav/nav_rt/src/bin/lingtu_explore_dds.rs")


def test_native_explore_dispatch_preserves_policy_goal_yaw() -> None:
    source = _ENDPOINT_SOURCE.read_text(encoding="utf-8")
    target_dispatch = source.split("let target = LtExplorePose2D {", 1)[1].split("};", 1)[0]

    assert "last_decision.goal_x" in target_dispatch
    assert "last_decision.goal_y" in target_dispatch
    assert "last_decision.goal_yaw" in target_dispatch
    assert "seg.target.yaw * 0.5" in source
    assert "w.target.yaw * 0.5" in source
