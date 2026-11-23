from pathlib import Path


NAV_ENDPOINT = Path(__file__).resolve().parents[3] / "src/nav/cpp/endpoint/nav"


def test_navd_route_activation_reads_stair_segments_from_map() -> None:
    source = (NAV_ENDPOINT / "main.cpp").read_text(encoding="utf-8")
    assert '#include "input/stairs.hpp"' in source
    assert "readStairFlights(" in source
    assert "resolveStairSegments(" in source


def test_route_activation_passes_stair_segments_to_executor() -> None:
    source = (NAV_ENDPOINT / "main.cpp").read_text(encoding="utf-8")
    activation = source.split("goal_plan_actions.activate_path =", 1)[1].split(
        "const auto write_start", 1
    )[0]
    assert "route.stairs =" in activation
    assert "resolveStairSegments(" in activation
    assert "executor.setRoute(std::move(route))" in activation
