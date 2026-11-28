from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_KERNEL = ROOT / "src/nav/cpp/navigation"
NAVD_BIN = ROOT / "src/kernels/nav/nav_rt/src/bin/navd.rs"
MAP_STAIRS = ROOT / "src/kernels/maps/map_core/src/stairs.rs"
MAPS_SERVICE = ROOT / "src/kernels/maps/maps_rt/src/service.rs"


def test_stair_recognition_and_kernel_executor_preserve_stair_segments() -> None:
    stairs_hdr = (NAV_KERNEL / "stairs.hpp").read_text(encoding="utf-8")
    executor = (NAV_KERNEL / "executor.cpp").read_text(encoding="utf-8")
    map_stairs = MAP_STAIRS.read_text(encoding="utf-8")
    maps_service = MAPS_SERVICE.read_text(encoding="utf-8")

    assert "resolveStairSegments(" in stairs_hdr
    assert "class StairTraversal" in stairs_hdr
    assert "stairs_.setSegments(std::move(value.stairs));" in executor
    assert "stairs_.cancel();" in executor
    assert "pub fn recognize_stair_geometry(" in map_stairs
    for handler in ("list_stairs", "set_stair", "delete_stair"):
        assert handler in maps_service


def test_navd_route_activation_wires_blockage_gate_stair_boundary() -> None:
    navd_source = NAVD_BIN.read_text(encoding="utf-8")

    assert "self.tracker.set_path_with_yaw(" in navd_source
    assert "has_stair_override: 0," in navd_source
    assert "stair_ordinary: 1," in navd_source
    assert "self.blockage_gate" in navd_source
