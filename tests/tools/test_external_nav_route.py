from math import pi

import pytest

from tools.bench.external_nav_route import read_map_route, write_native_route


def test_support_route_keeps_levels_order_and_explicit_turn(tmp_path):
    source = tmp_path / "route.xyz"
    source.write_text("# map metres\n1 2 0\n1 3 0.1\n1 2 2 1.3\n1 2 2 -1.2\n")
    route = read_map_route(source, 0.435)
    assert [pose[:3] for pose in route] == [
        [1, 2, 0.435], [1, 3, 0.535], [1, 2, 2.435], [1, 2, 2.435],
    ]
    assert [pose[3] for pose in route] == pytest.approx([pi / 2, -pi / 2, 1.3, -1.2])
    output = tmp_path / "route.txt"
    write_native_route(output, route)
    lines = output.read_text().splitlines()
    assert int(lines[0]) == len(route)
    assert [list(map(float, line.split())) for line in lines[1:]] == route


@pytest.mark.parametrize("text", ["0 0 0\n", "0 0 0\n1 1 nan\n", "0 0 0\n1 1\n"])
def test_refuses_unusable_route(tmp_path, text):
    source = tmp_path / "route.xyz"
    source.write_text(text)
    with pytest.raises(ValueError):
        read_map_route(source, 0.0)
