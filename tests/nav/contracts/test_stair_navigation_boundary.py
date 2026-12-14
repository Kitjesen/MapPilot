from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_RECOVERY = ROOT / "src/kernels/nav/nav_ctrl/src/recovery.rs"
NAVD_BIN = ROOT / "src/kernels/nav/nav_rt/src/bin/navd.rs"
NAVD_GOAL_FLOW = ROOT / "src/kernels/nav/nav_rt/src/bin/navd/goal_flow.rs"
MAP_STAIRS = ROOT / "src/kernels/maps/map_dufo/src/stairs.rs"
MAPS_SERVICE = ROOT / "src/kernels/maps/maps_rt/src/service.rs"


def test_stair_recognition_and_kernel_executor_preserve_stair_segments() -> None:
    assert not (ROOT / "src/nav/cpp").exists()
    recovery = NAV_RECOVERY.read_text(encoding="utf-8")
    navd_source = NAVD_BIN.read_text(encoding="utf-8")
    map_stairs = MAP_STAIRS.read_text(encoding="utf-8")
    maps_service = MAPS_SERVICE.read_text(encoding="utf-8")

    assert "pub has_stair_override: u8," in recovery
    assert "pub stair_ordinary: u8," in recovery
    assert "fn ref_route_on_stair(" in navd_source
    assert "fn on_steep_stair(" in navd_source
    assert "pub fn recognize_stair_geometry(" in map_stairs
    for handler in ("list_stairs", "set_stair", "delete_stair"):
        assert handler in maps_service


def test_navd_route_activation_wires_blockage_gate_stair_boundary() -> None:
    navd_source = NAVD_BIN.read_text(encoding="utf-8")
    goal_flow = NAVD_GOAL_FLOW.read_text(encoding="utf-8")

    assert "self.tracker.set_path_with_yaw(" in goal_flow
    assert "base_gate_in.has_stair_override = u8::from(on_stair);" in navd_source
    assert "base_gate_in.stair_ordinary = u8::from(!on_stair);" in navd_source
    assert "self.blockage_gate" in navd_source
