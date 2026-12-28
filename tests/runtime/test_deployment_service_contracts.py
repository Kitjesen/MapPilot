from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (REPO_ROOT / path).read_text(encoding="utf-8")


def test_legacy_docs_service_graph_stays_removed():
    assert not (REPO_ROOT / "docs" / "04-deployment" / "services").exists()


@pytest.mark.parametrize(
    "filename",
    ("lidar.service", "slam.service", "slam_pgo.service", "localizer.service", "genz_icp.service", "hba.service"),
)
def test_s100p_ros2_systemd_service_templates_stay_removed(filename: str):
    assert not (REPO_ROOT / "scripts" / "deploy" / "s100p" / filename).exists()


def test_slamd_publishes_native_localization_health_on_every_runtime_tick():
    runtime = _read("src/kernels/slam/slam_rt/src/slamd_runtime.rs")
    health = _read("src/kernels/slam/slam_rt/src/map_tracking_health.rs")

    write_health = "bus.write_health(health_json(&out, &tracking_status, &imu_frame_input));"
    status_timer = "if let Some(status_period) = status_json_period {"
    assert write_health in runtime
    assert runtime.index(write_health) < runtime.index(status_timer)
    assert "let backend_unhealthy = matches!(" in health
    assert "SlamState::Degraded | SlamState::Lost | SlamState::Failed" in health
    assert '"map_tracking_repeated_failures"' in health


def test_thunder_service_installer_has_no_s100p_ros2_dispatch():
    text = _read("scripts/deploy/thunder/install_services.sh")
    assert "../s100p/install_services.sh" not in text
    assert "ros-compat|legacy)" not in text
    assert "LINGTU_ENABLE_LEGACY_ROS2_SERVICES" not in text


def test_explore_endpoint_exit_always_requests_native_motion_stop():
    unit = _read("scripts/deploy/thunder/lt-explore.service")
    assert (
        "ExecStopPost=/bin/sh -c 'if systemctl is-active --quiet lt-nav.service; "
        "then exec /opt/lingtu/current/bin/lingtu_nav_control stop "
        "explore_endpoint_exit --timeout-ms 7000; fi'"
    ) in unit
    assert "TimeoutStopSec=30" in unit


def test_field_host_uses_current_task_journals():
    unit = _read("scripts/deploy/thunder/lt-host.service")
    assert "/var/lib/lingtu/task_journal/explore_runs.json" in unit
    assert "/var/lib/lingtu/task_journal/navigation_tasks.sqlite3" in unit
    assert "SupplementaryGroups=video render" in unit
