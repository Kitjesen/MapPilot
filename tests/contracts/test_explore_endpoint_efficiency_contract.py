from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EXPLORE_DDS = ROOT / "src" / "kernels" / "nav" / "nav_rt" / "src" / "bin" / "lingtu_explore_dds.rs"
EXPLORE_CORE = ROOT / "src" / "kernels" / "nav" / "nav_rt" / "src" / "explore.rs"


def _source() -> str:
    return EXPLORE_DDS.read_text(encoding="utf-8")


def _core_source() -> str:
    return EXPLORE_CORE.read_text(encoding="utf-8")


def test_explore_reader_uses_zenoh_typed_subscribers_without_cyclone_alloc() -> None:
    source = _source()

    assert "BusSession::open(" in source
    assert "declare_typed_subscriber::<" in source
    assert "dds_alloc(" not in source
    assert "dds_sample_free(" not in source
    assert "libddsc" not in source


def test_explore_status_path_borrows_snapshot_instead_of_copying_grid() -> None:
    source = _source()
    status_section = source.split("if mono_s >= next_status_s", maxsplit=1)[1].split(
        "write_status_file(status_path, &payload);", maxsplit=1
    )[0]

    assert "match snapshot.as_ref()" in status_section
    assert "canonical_snapshot_binding(" in source
    assert "cfg.expected_map_id" in source
    assert "cfg.expected_map_content_epoch" in source
    assert ".clone()" not in status_section


def test_explore_rejects_foreign_snapshots_before_map_epoch_transition() -> None:
    source = _source()
    handler = source.split("while let Ok(Some((raw_snap, _))) = snap_sub.take()", maxsplit=1)[1].split(
        "let robot_fresh =", maxsplit=1
    )[0]

    assert handler.index("canonical_snapshot_binding(") < handler.index("same_map_epoch(")
    assert 'lifecycle.fail(&mut outbox, now_s, "exploration_map_identity_changed"' in handler
    assert "control.complete();" in handler
    assert 'cancel_reason = Some("exploration_map_identity_changed".into())' in handler


def test_explore_runtime_uses_the_public_dispatching_state() -> None:
    source = _source()

    assert '"dispatching"' in source
    assert '"goal_dispatching"' not in source


def test_map_route_uses_product_bound_occupancy() -> None:
    source = _source()

    assert 'env_str("EXPLORE_OCCUPANCY_PATH")' in source
    assert "load_saved_coverage_grid(" in source
    assert "NAV_MAP_DIR" not in source
    assert "--map-root" not in source
    assert "config.map_root" not in source
    assert "LINGTU_ACTIVE_OCCUPANCY" not in source


def test_saved_coverage_is_built_once_and_borrowed_without_cell_copy() -> None:
    source = _source()
    core = _core_source()
    planning = source.split("if !already_committed {", maxsplit=1)[1].split(
        "if control.running()\n            && last_decision.done", maxsplit=1
    )[0]

    assert "load_saved_coverage_grid" not in planning
    assert "saved.view()" in planning
    assert "snap.grid.view()" in planning
    assert "cells: &self.cells" in core


def test_explore_navigation_ack_wait_is_tick_driven() -> None:
    source = _source()

    assert "cmd_ack_sub.take()" in source
    assert "goal_lane.advance(" in source
    assert "lingtu_nav_client" not in source


def test_explore_shutdown_reports_terminal_state_and_flushes_outbox() -> None:
    source = _source()
    shutdown = source.split("// Graceful shutdown flush.", maxsplit=1)[1]

    assert "pending.is_some() || pending_seg.is_some()" in shutdown
    assert 'lifecycle.fail(&mut outbox, now_s, "exploration_endpoint_stopped", motion_pending)' in shutdown
    assert "lifecycle.confirm_motion_stop(" in shutdown
    assert "outbox.flush(" in shutdown


def test_explore_status_exposes_run_event_delivery_health() -> None:
    source = _source()
    status = source.split("if mono_s >= next_status_s", maxsplit=1)[1].split(
        "write_status_file(status_path, &payload);", maxsplit=1
    )[0]

    assert "outbox.stats()" in status
    assert '"run_event_outbox"' in status
    assert '"accepted"' in status
    assert '"delivered"' in status
    assert '"delivery_failures"' in status
    assert '"pending"' in status
