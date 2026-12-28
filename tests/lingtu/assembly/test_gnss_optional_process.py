from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from lingtu.assembly.build_scripts import _native_build_scripts_for_processes
from lingtu.assembly.compile_plan import compile_profile_run_plan, compile_run_plan
from lingtu.control import ProductControl
from runtime.config import GnssAntennaOffset, GnssConfig, _fill_gnss_config


@pytest.mark.parametrize("profile", ["standard", "camera", "semantic"])
def test_indoor_robot_without_gnss_omits_gnss_process_across_all_profiles(profile: str) -> None:
    plan = compile_profile_run_plan(profile, "real", robot="unitree/go2")
    assert not plan.has_process("gnss")
    assert "LINGTU_GNSS_DEVICE" not in plan.process_environment
    assert "LINGTU_SLAM_GNSS_ANTENNA_OFFSET_M" not in plan.process_environment
    assert plan.process_environment["LINGTU_SLAM_GNSS_ENABLED"] == "0"


def test_gnss_config_parses_um982_fields_and_offset_list() -> None:
    cfg = _fill_gnss_config(
        {
            "enabled": True,
            "model": "UM982",
            "device": "/dev/ttyUSB2",
            "baud": 115200,
            "antenna_offset_m": [0.12, -0.04, 0.35],
            "baseline_length_m": 0.50,
            "baseline_length_tol_m": 0.04,
            "baseline_yaw_offset_deg": -90.0,
            "time_offset_s": 0.02,
            "init_um982": True,
            "max_rtcm_age_s": 4.0,
        }
    )
    assert cfg.enabled is True
    assert cfg.model == "UM982"
    assert cfg.device == "/dev/ttyUSB2"
    assert (cfg.antenna_offset.x, cfg.antenna_offset.y, cfg.antenna_offset.z) == (0.12, -0.04, 0.35)
    assert cfg.baseline_length_m == pytest.approx(0.50)
    assert cfg.baseline_length_tol_m == pytest.approx(0.04)
    assert cfg.baseline_yaw_offset_deg == pytest.approx(-90.0)
    assert cfg.time_offset_s == pytest.approx(0.02)
    assert cfg.init_um982 is True
    assert cfg.max_rtcm_age_s == pytest.approx(4.0)


@pytest.mark.parametrize("profile", ["standard", "camera", "semantic"])
def test_robot_with_gnss_enabled_compiles_optional_nonblocking_gnss_process(
    monkeypatch: pytest.MonkeyPatch,
    profile: str,
    tmp_path,
) -> None:
    import lingtu.assembly.compile_plan as compile_plan_mod
    import lingtu.assembly.config.product as product_cfg

    orig_resolve = product_cfg.resolve_env_spec

    def _resolve_with_um982(*args, **kwargs):
        env_spec = orig_resolve(*args, **kwargs)
        if env_spec.robot_config is not None:
            gnss = GnssConfig(
                enabled=True,
                model="UM982",
                device="/dev/ttyUSB2",
                baud=115200,
                baseline_length_m=0.50,
                baseline_length_tol_m=0.04,
                baseline_yaw_offset_deg=-90.0,
                time_offset_s=0.01,
                init_um982=True,
                max_rtcm_age_s=4.5,
                antenna_offset=GnssAntennaOffset(x=0.12, y=-0.04, z=0.35),
            )
            robot_cfg = replace(env_spec.robot_config, gnss=gnss)
            return replace(env_spec, robot_config=robot_cfg)
        return env_spec

    monkeypatch.setattr(product_cfg, "resolve_env_spec", _resolve_with_um982)
    monkeypatch.setattr(compile_plan_mod, "resolve_env_spec", _resolve_with_um982)

    plan = compile_profile_run_plan(profile, "real", robot="unitree/go2")
    assert plan.has_process("gnss")
    gnss_proc = plan.process("gnss")
    assert gnss_proc.target == "lt-gnss.service"
    assert gnss_proc.required is False
    assert plan.process("lidar").order < gnss_proc.order < plan.process("slam").order
    assert plan.stop_before_start.index("lt-gnss.service") < plan.stop_before_start.index("lt-lidar.service")
    assert plan.process_environment["LINGTU_GNSS_DEVICE"] == "/dev/ttyUSB2"
    assert plan.process_environment["LINGTU_GNSS_INIT_UM982"] == "1"
    assert plan.process_environment["LINGTU_GNSS_BASELINE_YAW_OFFSET_DEG"] == "-90.0"
    assert plan.process_environment["LINGTU_SLAM_GNSS_ENABLED"] == "1"
    assert plan.process_environment["LINGTU_SLAM_GNSS_ANTENNA_OFFSET_M"] == "0.12,-0.04,0.35"
    assert plan.process_environment["LINGTU_SLAM_GNSS_BASELINE_LENGTH_M"] == "0.5"
    assert "scripts/build/build_gnss_dds.sh" in _native_build_scripts_for_processes(
        [p.name for p in plan.processes],
        camera_driver="realsense_native",
    )

    # Non-blocking optional degradation: unplugged GNSS never fails overall stack status.
    def _inspect(proc):
        if proc.name == "gnss":
            return {"available": False, "active": False, "ready": False, "blockers": ["device_missing"]}
        return {"available": True, "active": True, "ready": True, "blockers": []}

    control = ProductControl(runner=SimpleNamespace(inspect=_inspect), robot="unitree/go2", env="real", process_env={})
    monkeypatch.setattr(control, "_current_plan_and_path", lambda root: (plan, tmp_path / "plan.json", "product-test"))
    status = control.status(state_dir=tmp_path)
    assert status["ok"] is True
    assert status["status"] == "active"
    assert status["degraded"]["gnss"]["reason"] == "device_missing"

    # Direct compile_run_plan also picks up optional gnss cleanly.
    nav_plan = compile_run_plan("nav", "real", robot="unitree/go2", product_variant=profile)
    assert nav_plan.has_process("gnss")
    assert nav_plan.process("gnss").required is False
