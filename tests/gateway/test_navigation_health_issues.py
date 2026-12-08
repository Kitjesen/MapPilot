from pathlib import Path

from gateway.services.health_issues import (
    ERROR_DEFINITIONS,
    driver_health_issues,
    navigation_health_advisories,
    navigation_health_issues,
    reconcile_health_issues,
    storage_health_issues,
)


def test_slow_motion_worker_is_diagnostic_only():
    snapshot = {
        "control_loop_health": {"ready": True, "healthy": True, "period_ms": 10.0},
        "timing_ms": {"motion_update_last": 12.5, "overrun": 0.0},
    }
    assert navigation_health_issues(snapshot) == []
    advisories = navigation_health_advisories(snapshot)
    assert advisories[0]["code"] == 21001
    assert advisories[0]["name"] == "motion_update_over_period"
    assert advisories[0]["source"] == "navigation.motion_worker"
    assert advisories[0]["impact"] == "diagnostic_only"
    assert advisories[0]["duration_ms"] == 12.5


def test_control_loop_and_input_gate_have_different_motion_impacts():
    issues = navigation_health_issues({
        "control_loop_health": {
            "ready": True,
            "healthy": False,
            "reason": "deadline_miss_ratio_high",
            "period_ms": 10.0,
            "deadline_miss_ratio": 0.08,
            "p95_utilization": 0.91,
        },
        "input_gate": {"ready": False, "reason": "cloud_stale"},
        "control_authority": {"resume_required": True},
    })
    by_code = {issue["code"]: issue for issue in issues}
    assert by_code[21102]["impact"] == "motion_degrading"
    assert by_code[21201]["impact"] == "motion_hold"
    assert by_code[21301]["impact"] == "motion_hold"


def test_estop_is_motion_blocking():
    issues = navigation_health_issues({"control_authority": {"estop_latched": True}})
    assert issues[0]["code"] == 21401
    assert issues[0]["impact"] == "motion_blocking"


def test_motion_worker_failure_is_degrading_until_input_gate_expires():
    issues = navigation_health_issues({
        "frame_gate": {"motion_worker_error": "bad cloud"},
    })
    assert issues[0]["code"] == 21002
    assert issues[0]["impact"] == "motion_degrading"


def test_numeric_registry_is_published_in_the_handbook():
    handbook = (Path(__file__).resolve().parents[2] / "docs" / "operations.md").read_text(encoding="utf-8")
    for code in ERROR_DEFINITIONS:
        assert f"| `{int(code)}` |" in handbook


# Driver hardware telemetry maps low battery, high temp, hw estop, and tilt fault into 22xxx/24xxx codes.
def test_driver_health_classification():
    issues = driver_health_issues({
        "telemetry": {
            "battery_soc_pct": 10.0,
            "max_motor_temp_c": 88.0,
            "hw_estop_active": True,
            "roll_deg": 35.0,
            "pitch_deg": 5.0,
            "fault_recoverable": True,
        },
        "health": {"reason": "tilt_limit_exceeded"},
    })
    by_code = {item["code"]: item for item in issues}
    assert by_code[22002]["impact"] == "motion_blocking"
    assert by_code[22102]["impact"] == "motion_blocking"
    assert by_code[24001]["impact"] == "motion_blocking"
    assert by_code[24002]["fault_recoverable"] is True

    warn_issues = driver_health_issues({
        "telemetry": {"battery_soc_pct": 20.0, "max_motor_temp_c": 74.0},
        "control": {"critical_fault": True},
    })
    warn_codes = {item["code"]: item for item in warn_issues}
    assert warn_codes[22001]["impact"] == "mission_preempt"
    assert warn_codes[22101]["impact"] == "motion_degrading"
    assert warn_codes[24003]["impact"] == "motion_blocking"


# Reconciler drifts and convergence errors surface as 25001/25002 system health issues.
def test_reconcile_health_classification():
    issues = reconcile_health_issues({
        "drifts": ["slam_restarted", "slam_mode_drift"],
        "last_reconcile_error": "slamctl_start-localization_failed",
    })
    by_code = {item["code"]: item for item in issues}
    assert by_code[25001]["impact"] == "motion_hold"
    assert by_code[25002]["impact"] == "motion_degrading"


# Storage pressure maps low/critical free space on both small eMMC and large NVMe into 23001/23002.
def test_storage_health_classification():
    gib = 1024 ** 3
    assert storage_health_issues(20 * gib, 64 * gib) == []

    warn = storage_health_issues(8 * gib, 64 * gib, path="/data")
    assert len(warn) == 1
    assert warn[0]["code"] == 23001
    assert warn[0]["severity"] == "warning"

    crit = storage_health_issues(4 * gib, 64 * gib, path="/data")
    assert len(crit) == 1
    assert crit[0]["code"] == 23002
    assert crit[0]["severity"] == "error"

    # Huge NVMe with 150 GiB free (15% of 1 TiB) must not trigger false alarm.
    assert storage_health_issues(150 * gib, 1000 * gib) == []
    # Small 32 GiB disk triggers warning below 20% (6.4 GiB) and critical below 15% (4.8 GiB).
    assert storage_health_issues(6 * gib, 32 * gib)[0]["code"] == 23001
    assert storage_health_issues(4 * gib, 32 * gib)[0]["code"] == 23002
