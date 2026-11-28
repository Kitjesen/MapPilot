import pytest
from sim.scripts.mujoco import brainstem_speed_tracking as tracking
from sim.scripts.mujoco.brainstem_lateral_feedback import LateralVelocityFeedback


def test_lateral_reference_reverses_and_releases():
    servo = LateralVelocityFeedback(max_policy_vy=0.50)
    for _ in range(15):
        left = servo.update(0.15, 0.0, 0.1)
    assert 0.15 < left <= 0.50
    right = servo.update(-0.15, 0.14, 0.1)
    assert -0.50 <= right < -0.15
    assert servo.update(0.0, -0.14, 0.1) == 0.0
    fresh = LateralVelocityFeedback(max_policy_vy=0.50)
    assert servo.update(0.15, 0.0, 0.1) == fresh.update(0.15, 0.0, 0.1)


def test_tracking_cli_accepts_signed_segments(tmp_path, monkeypatch):
    out = tmp_path / "tracking"

    def run(args):
        assert args.mode == "feedback"
        assert args.gains == "deployed"
        assert args.segment == [[0.2, 0.0, 0.15, 0.0], [0.3, 0.0, -0.15, 0.0]]
        return args.out_dir / "tracking.csv"

    monkeypatch.setattr(tracking, "_run_tracking", run)
    assert tracking.main([
        "--brainstem-root", str(tmp_path),
        "--out-dir", str(out),
        "--segment", "0.2", "0", "0.15", "0",
        "--segment", "0.3", "0", "-0.15", "0",
    ]) == 0


def test_tracking_cli_rejects_unschedulable_segment(tmp_path):
    with pytest.raises(SystemExit) as result:
        tracking.main([
            "--brainstem-root", str(tmp_path), "--out-dir", str(tmp_path),
            "--segment", "0.13", "0", "0.15", "0",
        ])
    assert result.value.code == 2
