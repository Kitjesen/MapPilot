import shutil
import subprocess
from pathlib import Path

import pytest

from tests._bash_paths import to_bash_path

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


# Verify fleet host templates, LF endings, and x264 preflight warning.
def test_fleet_host_templates_and_build_preflight():
    no_gw = REPO_ROOT / "scripts" / "deploy" / "thunder" / "doso-no-gateway.conf"
    udev = REPO_ROOT / "scripts" / "deploy" / "thunder" / "99-doso-hardware.rules"
    fleet = REPO_ROOT / "scripts" / "deploy" / "fleet_provision.sh"
    installer = REPO_ROOT / "scripts" / "deploy" / "thunder" / "install_services.sh"

    for path in (no_gw, udev, fleet, installer):
        assert path.is_file(), f"missing {path}"
        assert b"\r" not in path.read_bytes(), f"CRLF detected in {path.name}"

    no_gw_text = no_gw.read_text(encoding="utf-8")
    assert "dhcp-option=3" in no_gw_text
    assert "dhcp-option=6" in no_gw_text

    udev_text = udev.read_text(encoding="utf-8")
    for token in ('SYMLINK+="imu"', 'SYMLINK+="yunzhuo"', 'SYMLINK+="rtk"', 'ATTR{power/control}="on"'):
        assert token in udev_text

    video_build = _read("scripts/build/build_camera_video.sh")
    assert "pkg-config --exists x264" in video_build
    assert "libx264-dev" in video_build


# Verify provision_host_defaults creates defaults once and preserves custom video.env.
@pytest.mark.skipif(shutil.which("bash") is None, reason="bash is required")
def test_provision_host_defaults_idempotent(tmp_path: Path):
    etc_dir = tmp_path / "etc_lingtu"
    nm_dir = tmp_path / "nm_dnsmasq"
    script = (
        f"source {to_bash_path(REPO_ROOT / 'scripts' / 'deploy' / 'thunder' / 'install_services.sh')}\n"
        f"export LINGTU_SKIP_SUDO=1\n"
        f"export LINGTU_ETC_DIR='{to_bash_path(etc_dir)}'\n"
        f"export LINGTU_NM_DNSMASQ_DIR='{to_bash_path(nm_dir)}'\n"
        f"provision_host_defaults\n"
    )
    res = subprocess.run(
        ["bash", "-c", script],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert res.returncode == 0, res.stderr

    video_env = etc_dir / "video.env"
    no_gw = nm_dir / "doso-no-gateway.conf"
    assert "LINGTU_VIDEO_ENCODER=auto" in video_env.read_text(encoding="utf-8")
    assert "dhcp-option=3" in no_gw.read_text(encoding="utf-8")

    video_env.write_text("LINGTU_VIDEO_ENCODER=rkmpp\n", encoding="utf-8", newline="\n")
    res2 = subprocess.run(
        ["bash", "-c", script],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert res2.returncode == 0, res2.stderr
    assert video_env.read_text(encoding="utf-8") == "LINGTU_VIDEO_ENCODER=rkmpp\n"


@pytest.mark.skipif(shutil.which("bash") is None, reason="bash is required")
def test_fleet_provision_syntax_and_help():
    for rel in (
        "scripts/deploy/fleet_provision.sh",
        "scripts/deploy/thunder/install_services.sh",
        "scripts/build/build_camera_video.sh",
    ):
        chk = subprocess.run(
            ["bash", "-n", to_bash_path(REPO_ROOT / rel)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
        assert chk.returncode == 0, f"{rel}: {chk.stderr}"

    hlp = subprocess.run(
        ["bash", to_bash_path(REPO_ROOT / "scripts" / "deploy" / "fleet_provision.sh"), "--help"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert hlp.returncode == 0, hlp.stderr
    for flag in ("--apply", "--fix-userdata-fsck", "--ntrip-env", "--amap-json"):
        assert flag in hlp.stdout
