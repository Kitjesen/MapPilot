"""Every navd setting default must reach the field through the RunPlan.

Pure-Rust navd parses compiled RunPlan environment variables into NavdConfig.
A setting field that only relies on its compiled Rust default would need a
binary rebuild after a YAML edit, while a field sent by the RunPlan takes
effect from the next compiled RunPlan.
"""

from __future__ import annotations

import re
from pathlib import Path

from lingtu.assembly.compile_plan import compile_run_plan

ROOT = Path(__file__).resolve().parents[3]
NAVD_CONFIG = ROOT / "src/kernels/nav/nav_rt/src/navd/config.rs"

# Session-bound paths/identities not owned by the compiled RunPlan setting tables.
_SESSION_BOUND_FIELDS = frozenset(
    {
        "domain_id",
        "product_session_id",
        "map_path",
        "map_id",
        "map_content_epoch",
        "map_frame",
        "status_file",
        "stop_file",
        "estop_latch_file",
        "geofence_file",
        "inspection_dir",
    }
)

# Deliberately internal pure-Rust navd overrides (kinematics, recovery, glass, terrain semantics).
_INTERNAL_NAVD_FIELDS = frozenset(
    {
        "live_obstacle_inflation_radius_m",
        "local_block_replan_timeout_s",
        "max_recoveries",
        "recovery_rotate_speed",
        "recovery_timeout_s",
        "require_localization_health",
        "glass_depth_enabled",
        "glass_spec_intensity_min",
        "terrain_semantics_enabled",
        "terrain_cost_params.risk_weight",
        "terrain_cost_params.non_pref_weight",
        "terrain_cost_params.unsteppable_bonus",
        "terrain_cost_params.min_observed",
        "terrain_cost_params.support_height_m",
    }
)

# Camera-profile-only depth supplement settings (not emitted by the standard nav variant).
_CAMERA_PROFILE_FIELDS = frozenset(
    {
        "depth_supplement.enabled",
        "depth_supplement.camera_to_body",
        "depth_supplement.extrinsic_set",
        "depth_supplement.depth_scale",
        "depth_supplement.min_range_m",
        "depth_supplement.max_range_m",
        "depth_supplement.max_hz",
        "depth_supplement.pixel_stride",
        "depth_supplement.confirm_frames",
        "depth_supplement.ttl_s",
        "depth_supplement.shm_name",
    }
)

_NON_RUNPLAN_FIELDS = _SESSION_BOUND_FIELDS | _INTERNAL_NAVD_FIELDS | _CAMERA_PROFILE_FIELDS

_REQUIRED_SETTINGS_FIELDS = frozenset(
    {
        "tick_hz",
        "status_s",
        "control_mode",
        "publish_cmd_vel",
        "check_obstacle",
        "allow_teleop_takeover",
        "teleop_local_planner",
        "max_speed_mps",
        "min_speed_mps",
        "max_accel_mps2",
        "max_yaw_rate_rad_s",
        "max_yaw_accel_rad_s2",
        "teleop_max_speed_mps",
        "teleop_max_yaw_rate",
        "velocity_smoother_enabled",
        "goal_reached_m",
        "sensor_offset_x_m",
        "sensor_offset_y_m",
        "sensor_offset_z_m",
        "collision_cylinder_radius_m",
        "collision_cylinder_offset_m",
        "collision_clearance_below_m",
        "collision_clearance_above_m",
        "max_step_height_m",
        "min_tread_depth_m",
        "max_climb_pitch_rad",
        "lower_body_half_length_m",
        "lower_body_half_width_m",
        "wheelbase_half_length_m",
        "track_half_width_m",
        "obstacle_voxel_size_m",
        "live_obstacle_ray_clear_max_range_m",
        "odom_max_age_s",
        "cloud_max_age_s",
        "recovery_translation_speed_mps",
        "topo_options.search_resolution_m",
        "topo_options.surface_closing_radius_m",
        "topo_options.floor_change_penalty",
        "topo_options.max_step_height",
        "topo_options.max_slope",
        "topo_options.max_iterations",
        "topo_options.ground_support",
    }
)


def _parsed_field_env_vars() -> dict[str, set[str]]:
    source = NAVD_CONFIG.read_text(encoding="utf-8")
    mapping: dict[str, set[str]] = {}
    if "define_navd_config!" in source:
        decl = source.split("define_navd_config!", 1)[1].split("impl NavdConfig {", 1)[0]
        for line in decl.splitlines():
            env_names = set(re.findall(r'env\([^)]*"([A-Z][A-Z0-9_]+)"', line))
            if not env_names:
                continue
            m = re.match(r"^\s*([a-z0-9_.]+)\s*(?::|=>)", line)
            if m:
                mapping.setdefault(m.group(1), set()).update(env_names)
    env_section = source.split("pub fn parse_args(", 1)[1].split("let mut i = 0usize;", 1)[0]
    for clause in env_section.split("if let Some(")[1:]:
        names = set(re.findall(r'"([A-Z][A-Z0-9_]+)"', clause))
        for field in re.findall(r"\bcfg\.([a-z0-9_.]+)\s*=", clause):
            mapping.setdefault(field, set()).update(names)
    return mapping


def test_navd_setting_defaults_are_sent_by_the_run_plan() -> None:
    emitted = set(compile_run_plan("nav", "real", robot="unitree/go2").native_process_environment)
    field_envs = _parsed_field_env_vars()
    assert field_envs

    missing_required = sorted(_REQUIRED_SETTINGS_FIELDS - set(field_envs))
    assert not missing_required, f"navd reads no environment variable for: {missing_required}"

    settings_fields = sorted(set(field_envs) - _NON_RUNPLAN_FIELDS)
    assert len(settings_fields) >= len(_REQUIRED_SETTINGS_FIELDS)

    unsent = [field for field in settings_fields if not (field_envs[field] & emitted)]
    assert not unsent, f"the nav RunPlan does not send: {unsent}"
