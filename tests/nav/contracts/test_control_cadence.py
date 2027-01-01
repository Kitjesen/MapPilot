from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_RT = ROOT / "src/kernels/nav/nav_rt/src"
NAVD_BIN = NAV_RT / "bin/navd.rs"
NAVD_DIR = NAV_RT / "bin/navd"
NAVD_CONTROL_TICK = NAVD_DIR / "control_tick.rs"
NAVD_LIFECYCLE = NAVD_DIR / "lifecycle.rs"
NAVD_LIB = NAV_RT / "navd.rs"
CONTROL_SETTINGS = ROOT / "config/system/settings/control.yaml"


def _read_navd() -> str:
    parts = [NAVD_BIN.read_text(encoding="utf-8")]
    for child in sorted(NAVD_DIR.rglob("*.rs")):
        if child.name != "tests.rs":
            parts.append(child.read_text(encoding="utf-8"))
    return "\n".join(parts)


def test_performance_metrics_do_not_own_motion() -> None:
    navd_bin = _read_navd()
    navd_lib = NAVD_LIB.read_text(encoding="utf-8")
    compute_control = NAVD_CONTROL_TICK.read_text(encoding="utf-8").split("fn compute_control(", 1)[1]

    assert "control_loop_guard" not in navd_bin + navd_lib
    assert "self.loop_overrun_history.push_back(overrun_ms);" in navd_bin
    assert "loop_overrun_history" not in compute_control
    assert "self.operator.evaluate(now_s)" in compute_control
    assert "self.scene.evaluate_safety_pitched(" in compute_control
    assert "enums::NavigationCommandKind::RESUME_AUTONOMY =>" in navd_bin


def test_driver_status_does_not_interrupt_navigation() -> None:
    navd_bin = _read_navd()
    navd_lifecycle = NAVD_LIFECYCLE.read_text(encoding="utf-8")
    navd_lib = NAVD_LIB.read_text(encoding="utf-8")
    driver_drain = navd_bin.split("drain!(driver_sub,", 1)[1].split(
        "drain!(maps_state_sub,", 1
    )[0]
    driver_handler = navd_lifecycle.split("fn handle_driver_control_state(", 1)[1].split(
        "fn clear_local_path(", 1
    )[0]

    assert "driver_authority_previous" not in navd_bin + navd_lifecycle + navd_lib
    assert "DriverAuthorityLost" not in navd_bin + navd_lifecycle + navd_lib
    assert "rt.handle_driver_control_state(" in driver_drain
    assert "self.stop_evidence.on_driver_state(ds, mono_s);" in driver_handler
    for reason in (
        '"driver_hw_estop"',
        '"driver_critical_fault"',
        '"driver_motors_disabled"',
        '"driver_posture_grounded"',
        "reason.is_some_and(|r| self.cancel_autonomy_tasks(r, now_s, pubs))",
    ):
        assert reason in driver_handler
    assert "cancel_active_goal" not in driver_drain
    assert "fail_active_goal" not in driver_drain


def test_resume_does_not_latch_temporary_input_gaps() -> None:
    navd_bin = _read_navd()
    resume = navd_bin.split("enums::NavigationCommandKind::RESUME_AUTONOMY =>", 1)[1].split(
        "enums::NavigationCommandKind::PREWARM_MAP =>", 1
    )[0]

    assert "if self.estop" in resume
    assert '"estop_latched"' in resume
    assert "odom_fresh" not in resume
    assert "last_odom_at_s" not in resume
    assert "deferred_control_ack" not in navd_bin


def test_idle_does_not_refresh_zero_from_navigation() -> None:
    navd_bin = _read_navd()
    navd_lib = NAVD_LIB.read_text(encoding="utf-8")
    control_settings = CONTROL_SETTINGS.read_text(encoding="utf-8")

    assert "keep_zero_fresh" not in navd_bin + navd_lib
    assert "keepZeroFresh" not in navd_bin + navd_lib
    assert "idle_zero_publish_failed" not in navd_bin + navd_lib
    assert "driver keeps its own" in control_settings
    assert "command watchdog" in control_settings
