from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_RT = ROOT / "src" / "kernels" / "nav" / "nav_rt"
NAVD_LIB = NAV_RT / "src" / "navd.rs"
NAVD_EXEC_GRID = NAV_RT / "src" / "navd" / "execution_grid.rs"
NAVD_BIN = NAV_RT / "src" / "bin" / "navd.rs"
NAVD_GOAL_FLOW = NAV_RT / "src" / "bin" / "navd" / "goal_flow.rs"
NAVD_LIFECYCLE = NAV_RT / "src" / "bin" / "navd" / "lifecycle.rs"
NAVD_LOOP_RUN = NAV_RT / "src" / "bin" / "navd" / "loop_run.rs"
NAVD_CARGO = NAV_RT / "Cargo.toml"
NAVD_E2E = NAV_RT / "tests" / "integration" / "navd_e2e.rs"
BUILD_SCRIPT = ROOT / "scripts" / "build" / "build_nav_endpoint.sh"


def _read(path: Path) -> str:
    assert path.exists(), f"expected file to exist: {path.relative_to(ROOT)}"
    return path.read_text(encoding="utf-8")


def _planner_section() -> str:
    source = _read(NAVD_EXEC_GRID)
    return source.split("pub fn plan_execution_segment(", 1)[1]


def test_declares_transport_free_rolling_segment_planner_files() -> None:
    assert NAVD_LIB.is_file()
    assert NAVD_BIN.is_file()
    assert not (ROOT / "src" / "nav" / "cpp" / "endpoint").exists()


def test_adds_e2e_test_for_rolling_segment_execution() -> None:
    text = _read(NAVD_E2E)
    assert "SEGMENT_CMD_EXECUTE" in text
    assert "SEGMENT_STATE_REACHED" in text
    assert "ExplorationExecutionGrid" in text


def test_cargo_manifest_wires_navd_and_rolling_segment_library() -> None:
    cargo = _read(NAVD_CARGO)
    assert 'name = "lingtu_nav_rt"' in cargo
    assert 'name = "navd"' in cargo
    assert 'path = "src/bin/navd.rs"' in cargo


def test_native_endpoint_handles_rolling_segments_through_dedicated_methods() -> None:
    source = "\n".join(_read(p) for p in (NAVD_BIN, NAVD_GOAL_FLOW, NAVD_LIFECYCLE, NAVD_LOOP_RUN))
    assert "fn handle_segment_request(" in source
    assert "fn cancel_active_goal(" in source
    assert "fn emit_goal_terminal(" in source
    assert "SEGMENT_STATE_CANCELLED" in source
    assert "rt.handle_segment_request(" in source
    assert "plan_execution_segment_3d(" in source
    assert "SEGMENT_STATE_STALE_BINDING" in source


def test_rolling_segment_planner_stays_transport_free() -> None:
    planner = _planner_section()
    for token in (
        "BusSession",
        "TypedPublisher",
        "TypedSubscriber",
        ".publish(",
        "DdsRuntime",
    ):
        assert token not in planner


def test_nav_endpoint_build_script_runs_nav_rt_tests() -> None:
    script = _read(BUILD_SCRIPT)
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in script
