"""Top-down Amap walking-route PNG renderer for VLM visual map context."""

from __future__ import annotations

import base64
import math

import cv2

from decision.semantic_navigation.route_provider import MacroRoute, WalkFacility
from runtime.msgs.numpy_compat import np


def encode_png_data_url(png_bytes: bytes) -> str:
    return "data:image/png;base64," + base64.b64encode(png_bytes).decode("ascii")


def render_route_map_png(
    route: MacroRoute,
    *,
    robot_xy: tuple[float, float],
    robot_yaw_rad: float = 0.0,
    dest_name: str = "Destination",
    accuracy_m: float | None = None,
    size_px: int = 640,
) -> bytes:
    """Render a crisp top-down ENU navigation map PNG with route polyline and robot heading.

    Coordinates are rendered north-up (+Y up, +X right) so a VLM can compare the
    route geometry directly against panoramic views and True-North heading.
    """
    side = max(256, int(size_px))
    canvas = np.full((side, side, 3), 246, dtype=np.uint8)

    pts = list(route.polyline_xy)
    pts.append((float(robot_xy[0]), float(robot_xy[1])))
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    span = max(max_x - min_x, max_y - min_y, 30.0)
    pad = span * 0.18
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    half_extent = 0.5 * span + pad
    scale = (side - 80) / (2.0 * half_extent)

    def to_px(x: float, y: float) -> tuple[int, int]:
        u = int(round(side * 0.5 + (x - cx) * scale))
        v = int(round(side * 0.52 - (y - cy) * scale))
        return (max(4, min(side - 5, u)), max(36, min(side - 5, v)))

    # Metric background grid (choose clean 10/20/50/100/200 m step).
    grid_step = 10.0
    for cand in (10.0, 20.0, 50.0, 100.0, 200.0, 500.0):
        if (2.0 * half_extent) / cand <= 10.0:
            grid_step = cand
            break
    gx0 = math.floor((cx - half_extent) / grid_step) * grid_step
    gy0 = math.floor((cy - half_extent) / grid_step) * grid_step
    gx = gx0
    while gx <= cx + half_extent:
        u, _ = to_px(gx, cy)
        cv2.line(canvas, (u, 36), (u, side - 4), (228, 232, 236), 1, cv2.LINE_AA)
        gx += grid_step
    gy = gy0
    while gy <= cy + half_extent:
        _, v = to_px(cx, gy)
        cv2.line(canvas, (4, v), (side - 4, v), (228, 232, 236), 1, cv2.LINE_AA)
        gy += grid_step

    # Draw overall route polyline + highlight crosswalks in amber.
    if len(route.polyline_xy) >= 2:
        poly_px = np.array([to_px(x, y) for x, y in route.polyline_xy], dtype=np.int32)
        cv2.polylines(canvas, [poly_px], isClosed=False, color=(215, 130, 35), thickness=7, lineType=cv2.LINE_AA)
        cv2.polylines(canvas, [poly_px], isClosed=False, color=(240, 165, 55), thickness=3, lineType=cv2.LINE_AA)

    for step in route.steps:
        if len(step.polyline_xy) >= 2 and step.facility == WalkFacility.CROSSWALK:
            cw_px = np.array([to_px(x, y) for x, y in step.polyline_xy], dtype=np.int32)
            cv2.polylines(canvas, [cw_px], isClosed=False, color=(20, 165, 245), thickness=8, lineType=cv2.LINE_AA)
        if step.polyline_xy:
            sx, sy = to_px(step.polyline_xy[0][0], step.polyline_xy[0][1])
            cv2.circle(canvas, (sx, sy), 4, (190, 95, 25), -1, cv2.LINE_AA)

    # Destination pin (red) at final route point.
    if route.polyline_xy:
        dest_px = to_px(route.polyline_xy[-1][0], route.polyline_xy[-1][1])
        cv2.circle(canvas, dest_px, 11, (45, 55, 225), -1, cv2.LINE_AA)
        cv2.circle(canvas, dest_px, 11, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            "DEST",
            (min(side - 60, dest_px[0] + 13), max(52, dest_px[1] + 5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (35, 35, 180),
            2,
            cv2.LINE_AA,
        )

    # Robot position, GNSS accuracy circle, and heading arrow (+X=E, +Y=N).
    rob_px = to_px(robot_xy[0], robot_xy[1])
    if accuracy_m is not None and math.isfinite(accuracy_m) and accuracy_m > 0.0:
        acc_r = max(6, min(side // 4, int(round(accuracy_m * scale))))
        overlay = canvas.copy()
        cv2.circle(overlay, rob_px, acc_r, (120, 200, 130), -1, cv2.LINE_AA)
        cv2.addWeighted(overlay, 0.22, canvas, 0.78, 0.0, canvas)
        cv2.circle(canvas, rob_px, acc_r, (70, 155, 80), 1, cv2.LINE_AA)

    arrow_len = 22.0
    tip_u = int(round(rob_px[0] + arrow_len * math.cos(robot_yaw_rad)))
    tip_v = int(round(rob_px[1] - arrow_len * math.sin(robot_yaw_rad)))
    left_a = robot_yaw_rad + 2.45
    right_a = robot_yaw_rad - 2.45
    tri = np.array(
        [
            [tip_u, tip_v],
            [int(round(rob_px[0] + 13.0 * math.cos(left_a))), int(round(rob_px[1] - 13.0 * math.sin(left_a)))],
            [int(round(rob_px[0] + 13.0 * math.cos(right_a))), int(round(rob_px[1] - 13.0 * math.sin(right_a)))],
        ],
        dtype=np.int32,
    )
    cv2.fillConvexPoly(canvas, tri, (45, 155, 55), cv2.LINE_AA)
    cv2.polylines(canvas, [tri], isClosed=True, color=(255, 255, 255), thickness=2, lineType=cv2.LINE_AA)

    # Top banner & North arrow + scale bar.
    cv2.rectangle(canvas, (0, 0), (side, 34), (36, 42, 48), -1)
    safe_dest = "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in dest_name)[:28]
    header = f"Route {route.distance_m:.0f}m | {int(route.duration_s)}s | {safe_dest}"
    cv2.putText(canvas, header, (12, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (240, 244, 248), 1, cv2.LINE_AA)

    # North compass in top-right below banner.
    nc = (side - 30, 62)
    cv2.arrowedLine(canvas, (nc[0], nc[1] + 14), (nc[0], nc[1] - 12), (40, 45, 55), 2, cv2.LINE_AA, tipLength=0.4)
    cv2.putText(canvas, "N", (nc[0] - 6, nc[1] - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (40, 45, 55), 2, cv2.LINE_AA)

    # Scale bar in bottom-left.
    bar_px = max(30, int(round(grid_step * scale)))
    by = side - 18
    cv2.line(canvas, (16, by), (16 + bar_px, by), (40, 45, 55), 3, cv2.LINE_AA)
    cv2.putText(canvas, f"{int(grid_step)} m", (16, by - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (40, 45, 55), 1, cv2.LINE_AA)

    ok, encoded = cv2.imencode(".png", canvas)
    if not ok:
        raise RuntimeError("failed to PNG-encode top-down route map")
    return encoded.tobytes()
