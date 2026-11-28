"""Convert an ordered planner route in the map frame to the native execution probe."""

from __future__ import annotations

import argparse
import math
from pathlib import Path


def read_map_route(path: Path, height_offset_m: float, initial_yaw: float = 0.0) -> list[list[float]]:
    """Lift support XYZ to body XYZ; preserve an explicit fourth-column yaw in radians."""
    if not all(map(math.isfinite, (height_offset_m, initial_yaw))):
        raise ValueError("Route offset and initial yaw must be finite")
    points = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
        line = line.partition("#")[0].strip()
        if not line:
            continue
        values = [float(field) for field in line.split()]
        if len(values) not in (3, 4) or not all(map(math.isfinite, values)):
            raise ValueError(f"{path}:{line_number}: expected finite map X Y Z [yaw]")
        points.append(values)
    if len(points) < 2:
        raise ValueError(f"{path}: a route needs at least two poses")

    route = []
    yaw = initial_yaw
    for i, point in enumerate(points):
        x, y, z = point[:3]
        if len(point) == 4:
            yaw = point[3]
        elif i + 1 < len(points):
            dx, dy = points[i + 1][0] - x, points[i + 1][1] - y
            if dx or dy:
                yaw = math.atan2(dy, dx)
        route.append([x, y, z + height_offset_m, yaw])
    return route


def write_native_route(path: Path, route: list[list[float]]) -> None:
    poses = (" ".join(format(v, ".17g") for v in pose) for pose in route)
    path.write_text(f"{len(route)}\n" + "\n".join(poses) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="map-frame metres, X Y Z [yaw in radians]")
    parser.add_argument("output", type=Path, help="count followed by native X Y body-Z yaw")
    parser.add_argument("--height-offset-m", type=float, required=True,
                        help="Use zero for body-Z routes or the measured support-to-body height for ground routes")
    args = parser.parse_args()
    write_native_route(args.output, read_map_route(args.input, args.height_offset_m))
