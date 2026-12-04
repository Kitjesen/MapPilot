from __future__ import annotations

from pathlib import Path

import yaml

from lingtu.assembly.config.slam import slam_environment

ROOT = Path(__file__).resolve().parents[2]
SLAM_RT_SRC = ROOT / "src" / "kernels" / "slam" / "slam_rt" / "src"
SLAMD_SOURCE = SLAM_RT_SRC / "slamd_runtime.rs"
TYPES_SOURCE = SLAM_RT_SRC / "types.rs"


def test_slamd_accepts_only_the_canonical_ltlio_backend() -> None:
    source = SLAMD_SOURCE.read_text(encoding="utf-8")

    assert 'backend: "ltlio".to_owned()' in source
    assert 'if backend == "ltlio"' in source
    assert 'Err(format!("unsupported SLAM backend: {backend}"))' in source
    assert "normalizedBackend" not in source
    assert 'backend == "localizer"' not in source
    assert 'backend == "fastlio"' not in source


def test_localization_is_selected_by_mode_not_backend() -> None:
    source = SLAMD_SOURCE.read_text(encoding="utf-8")
    contract = TYPES_SOURCE.read_text(encoding="utf-8")

    assert "[--mode mapping|localization|odometry]" in source
    assert 'let mut odometry_only = cli.mode == "odometry";' in source
    assert "SlamMode::Mapping" in source
    assert "cli.mode.parse::<SlamMode>()?" in source
    assert "backend.set_mode(runtime_mode, &cli.map_path)" in source
    assert '"mapping" => Ok(Self::Mapping)' in contract
    assert '"localization" => Ok(Self::Localization)' in contract
    assert '"localizer" =>' not in contract
    assert '"nav" =>' not in contract
    assert 'Err(format!("unsupported SLAM mode: {other}"))' in contract


def test_sim_product_stops_map_icp_after_initial_alignment() -> None:
    source = SLAMD_SOURCE.read_text(encoding="utf-8")
    run_slamd_body = source[source.index("pub fn run_slamd("):]
    settings = yaml.safe_load((ROOT / "config/system/settings/slam.yaml").read_text(encoding="utf-8"))["slam"]

    assert "runtime_mode == SlamMode::Localization && !cli.map_path.is_empty()," in source
    assert "if !repeat_track_against_map" in source
    assert "tracking.enabled = false;" in source
    assert "let repeat_track_against_map = cli.track_against_map_period_s > 0.0;" in source
    assert "tracking.enabled = repeat_track_against_map;" in source
    assert "out.map_odom_tf.is_some()" in source
    assert "map_tf_publish_allowed" not in source
    assert settings["runtime"]["sim"]["track_against_map_period_s"] == 0
    assert slam_environment(settings, simulation=True)["LINGTU_SLAM_TRACK_AGAINST_MAP_PERIOD_S"] == "0"
    assert '"LINGTU_SLAM_TRACK_AGAINST_MAP_PERIOD_S"' in source
    assert "explicit_pose.or_else(|| load_track_seed(seed_file, &map_path))" in source
    assert "MapTrackingState::new(" in run_slamd_body
    assert "cli.track_against_map_initial_pose," in run_slamd_body
    assert 'env_or_empty("LINGTU_SLAM_TRACK_INITIAL_YAW")' in source
    assert source.index('env_or_empty("LINGTU_SLAM_TRACK_INITIAL_YAW")') < source.index(
        '"--track-against-map-initial-pose"'
    )


def test_rejected_saved_seed_waits_without_global_backend() -> None:
    source = SLAMD_SOURCE.read_text(encoding="utf-8")
    assert "consecutive_failures == TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT" in source
    degraded_branch = source[source.index("if should_discard_track_seed("):]

    assert "tracking.seed.take().is_some()" in degraded_branch
    assert "tracking.seed = None;" in degraded_branch
    assert '"track_against_map waiting: initial_pose_required"' in degraded_branch
