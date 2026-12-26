"""SE(3) camera projection math and vectorized multi-camera image warps.

Coordinate conventions (consistent with MuJoCo right-handed Z-up world frame):
- World frame: +X forward, +Y left, +Z up (meters).
- Camera pose ``(x, y, z, roll, pitch, yaw)`` uses intrinsic Z-Y-X Tait-Bryan
  angles ``R_wc = R_z(yaw) @ R_y(pitch) @ R_x(roll)`` in radians:
  - At ``roll=pitch=yaw=0``: optical axis looks along ``+X`` (forward),
    ``+Y`` points image-left, and ``+Z`` points image-up.
  - Positive ``yaw`` turns left (CCW about ``+Z``).
  - Positive ``pitch`` tilts the optical axis downward (right-hand about ``+Y``).
  - Positive ``roll`` tilts the left side upward (right-hand about ``+X``).
- Image coordinates ``(u, v)`` are continuous viewport coordinates in
  ``[0, width) x [0, height)`` with origin at the top-left corner, optical
  center at ``(width / 2, height / 2)``, ``u`` increasing right, ``v`` down.
- Returned ``depth_m`` is forward optical-axis depth ``Z`` for ``pinhole`` and
  Euclidean 3D range ``||p - c||`` for ``fisheye`` and ``panorama``.
"""

from __future__ import annotations

import functools
import math
from typing import Sequence

import cv2
import numpy as np
from sim.tools.vln_sim.contracts import POS_AXIS_BINS, CameraModelSpec

# (forward_flu, up_flu) unit axes of each 90-degree cubemap face in camera FLU frame.
CUBEMAP_FACE_AXES: dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]] = {
    "front": ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    "right": ((0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
    "back": ((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    "left": ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    "up": ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)),
    "down": ((0.0, 0.0, -1.0), (1.0, 0.0, 0.0)),
}


def pose_to_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return 3x3 world-from-camera FLU rotation ``R_z(yaw) @ R_y(pitch) @ R_x(roll)``."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def pose_to_camera_axes(
    cam_pose_6dof: Sequence[float],
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return ``(pos, forward, left, up)`` world vectors from 6-DoF camera pose."""
    if len(cam_pose_6dof) != 6:
        raise ValueError(f"cam_pose_6dof must have 6 elements, got {len(cam_pose_6dof)}")
    pos = np.array(cam_pose_6dof[:3], dtype=np.float64)
    rot = pose_to_rotation(
        float(cam_pose_6dof[3]), float(cam_pose_6dof[4]), float(cam_pose_6dof[5])
    )
    return pos, rot[:, 0].copy(), rot[:, 1].copy(), rot[:, 2].copy()


def world_to_pixel(
    point_xyz: Sequence[float],
    cam_pose_6dof: Sequence[float],
    camera: CameraModelSpec,
) -> tuple[float, float, float] | None:
    """Project a 3D world point to ``(u_px, v_px, depth_m)`` or ``None`` if outside view."""
    pos, fwd, left, up = pose_to_camera_axes(cam_pose_6dof)
    delta = np.array(point_xyz[:3], dtype=np.float64) - pos

    x_f = float(np.dot(delta, fwd))
    y_l = float(np.dot(delta, left))
    z_u = float(np.dot(delta, up))

    # OpenCV camera axes: X right, Y down, Z forward.
    x_r = -y_l
    y_d = -z_u
    z_f = x_f

    w = float(camera.width)
    h = float(camera.height)
    cx = w * 0.5
    cy = h * 0.5

    if camera.model == "pinhole":
        if z_f <= 1e-6:
            return None
        hfov_rad = math.radians(camera.hfov_deg)
        focal = (w * 0.5) / math.tan(hfov_rad * 0.5)
        u = cx + focal * (x_r / z_f)
        v = cy + focal * (y_d / z_f)
        if not (0.0 <= u < w and 0.0 <= v < h):
            return None
        return (u, v, z_f)

    r_3d = math.sqrt(x_r * x_r + y_d * y_d + z_f * z_f)
    if r_3d <= 1e-6:
        return None

    if camera.model == "fisheye":
        hfov_rad = math.radians(camera.hfov_deg)
        r_xy = math.hypot(x_r, y_d)
        theta = math.atan2(r_xy, z_f)
        if theta > hfov_rad * 0.5 + 1e-9:
            return None
        if r_xy < 1e-12:
            u, v = cx, cy
        else:
            f_eq = w / hfov_rad
            r_img = f_eq * theta
            u = cx + r_img * (x_r / r_xy)
            v = cy + r_img * (y_d / r_xy)
        if not (0.0 <= u < w and 0.0 <= v < h):
            return None
        return (u, v, r_3d)

    if camera.model == "panorama":
        az = math.atan2(x_r, z_f)
        el = math.asin(max(-1.0, min(1.0, z_u / r_3d)))
        u = ((0.5 + az / (2.0 * math.pi)) % 1.0) * w
        v = (0.5 - el / math.pi) * h
        v = max(0.0, min(h - 1e-6, v))
        return (u, v, r_3d)

    raise ValueError(f"unsupported camera model: {camera.model!r}")


def pixel_to_norm1000(u: float, v: float, width: int, height: int) -> tuple[int, int]:
    """Quantize continuous pixel coordinates to LightNav-0.5 ``0..999`` axis bins."""
    if width <= 0 or height <= 0:
        raise ValueError(f"width and height must be positive, got ({width}, {height})")
    nx = int(math.floor((float(u) / float(width)) * POS_AXIS_BINS))
    ny = int(math.floor((float(v) / float(height)) * POS_AXIS_BINS))
    nx = max(0, min(POS_AXIS_BINS - 1, nx))
    ny = max(0, min(POS_AXIS_BINS - 1, ny))
    return (nx, ny)


@functools.lru_cache(maxsize=16)
def _cubemap_lut(
    face_size: int, out_w: int, out_h: int
) -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """Precompute per-face remap coordinates, masks, and planar-to-radial depth scales."""
    cols = (np.arange(out_w, dtype=np.float32) + 0.5) / float(out_w)
    rows = (np.arange(out_h, dtype=np.float32) + 0.5) / float(out_h)
    az = (cols - 0.5) * (2.0 * np.pi)
    el = (0.5 - rows) * np.pi

    cos_el = np.cos(el)[:, None]
    sin_el = np.sin(el)[:, None]
    x_f = cos_el * np.cos(az)[None, :]
    y_l = -cos_el * np.sin(az)[None, :]
    z_u = np.broadcast_to(sin_el, (out_h, out_w))

    ax, ay, az_abs = np.abs(x_f), np.abs(y_l), np.abs(z_u)
    half_s = 0.5 * float(face_size)

    # Disjoint face assignment so every equirectangular pixel maps to exactly one face.
    face_specs = {
        "front": ((x_f >= 0.0) & (ax >= ay) & (ax >= az_abs), -y_l, -z_u, x_f),
        "back": ((x_f < 0.0) & (ax >= ay) & (ax >= az_abs), y_l, -z_u, -x_f),
        "left": ((y_l >= 0.0) & (ay > ax) & (ay >= az_abs), x_f, -z_u, y_l),
        "right": ((y_l < 0.0) & (ay > ax) & (ay >= az_abs), -x_f, -z_u, -y_l),
        "up": ((z_u >= 0.0) & (az_abs > ax) & (az_abs > ay), -y_l, x_f, z_u),
        "down": ((z_u < 0.0) & (az_abs > ax) & (az_abs > ay), -y_l, -x_f, -z_u),
    }

    lut: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
    for name, (mask, xr, yd, zf) in face_specs.items():
        safe_z = np.where(mask, np.maximum(zf, 1e-6), 1.0)
        nx = np.where(mask, xr / safe_z, 0.0)
        ny = np.where(mask, yd / safe_z, 0.0)
        map_x = np.clip(half_s * (1.0 + nx) - 0.5, 0.0, face_size - 1.0).astype(np.float32)
        map_y = np.clip(half_s * (1.0 + ny) - 0.5, 0.0, face_size - 1.0).astype(np.float32)
        radial_scale = np.sqrt(1.0 + nx * nx + ny * ny).astype(np.float32)
        lut[name] = (mask, map_x, map_y, radial_scale)
    return lut


def cubemap_to_equirectangular(
    faces: dict[str, np.ndarray],
    out_w: int,
    out_h: int,
    *,
    is_depth: bool = False,
) -> np.ndarray:
    """Stitch square 90-deg cubemap faces into an equirectangular image via ``cv2.remap``.

    Accepts 6 faces (``front, right, back, left, up, down``) or 4 horizontal faces
    (missing ``up``/``down`` caps remain zero). When ``is_depth=True``, uses
    nearest-neighbor resampling and converts planar face Z-depth to spherical range.
    """
    if not faces or out_w <= 0 or out_h <= 0:
        raise ValueError("faces must be non-empty and out_w/out_h must be positive")

    sample = next(iter(faces.values()))
    face_size = int(sample.shape[0])
    if sample.shape[1] != face_size:
        raise ValueError(f"cubemap faces must be square, got {sample.shape[:2]}")

    out_shape = (out_h, out_w) if sample.ndim == 2 else (out_h, out_w, sample.shape[2])
    out = np.zeros(out_shape, dtype=sample.dtype)
    interp = cv2.INTER_NEAREST if is_depth else cv2.INTER_LINEAR
    lut = _cubemap_lut(face_size, out_w, out_h)

    for name, face in faces.items():
        if name not in lut:
            raise ValueError(f"unknown cubemap face: {name!r}")
        if face.shape[:2] != (face_size, face_size):
            raise ValueError(f"face {name!r} shape {face.shape[:2]} != {(face_size, face_size)}")
        mask, map_x, map_y, radial_scale = lut[name]
        warped = cv2.remap(face, map_x, map_y, interp, borderMode=cv2.BORDER_REPLICATE)
        if is_depth:
            warped = np.where(warped > 0.0, warped * radial_scale, 0.0).astype(sample.dtype)
        out[mask] = warped[mask]
    return out


@functools.lru_cache(maxsize=32)
def _fisheye_lut(
    height: int, width: int, hfov_deg: float, k1: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Precompute inverse equidistant-fisheye remap tables and planar-to-radial scale."""
    hfov_rad = math.radians(hfov_deg)
    f_pin = (0.5 * width) / math.tan(0.5 * hfov_rad)
    f_eq = float(width) / hfov_rad

    dx = (np.arange(width, dtype=np.float32) + 0.5) - (0.5 * width)
    dy = (np.arange(height, dtype=np.float32) + 0.5) - (0.5 * height)
    gx, gy = np.meshgrid(dx, dy)
    r_out = np.hypot(gx, gy)
    theta = r_out / f_eq

    # k1 < 0 adds barrel distortion (matches OpenCV sign); k1 == 0 is exact equidistant.
    denom = np.maximum(0.2, 1.0 + float(k1) * (theta * theta))
    theta_src = theta / denom
    valid = theta_src < (0.5 * math.pi - 1e-3)

    safe_r = np.where(r_out > 1e-6, r_out, 1.0)
    r_pin = np.where(valid, f_pin * np.tan(np.minimum(theta_src, 0.5 * math.pi - 1e-3)), -1.0)
    scale = np.where(r_out > 1e-6, r_pin / safe_r, 0.0)

    map_x = np.where(valid, 0.5 * width + gx * scale - 0.5, -2.0).astype(np.float32)
    map_y = np.where(valid, 0.5 * height + gy * scale - 0.5, -2.0).astype(np.float32)
    radial_scale = np.where(
        valid, 1.0 / np.maximum(np.cos(np.minimum(theta_src, 0.5 * math.pi - 1e-3)), 1e-4), 0.0
    ).astype(np.float32)
    return map_x, map_y, radial_scale


def pinhole_to_fisheye(
    rgb: np.ndarray,
    hfov_deg: float,
    k1: float = 0.0,
    *,
    is_depth: bool = False,
) -> np.ndarray:
    """Warp a wide-FOV pinhole image into an equidistant fisheye projection via ``cv2.remap``."""
    if rgb.ndim not in (2, 3):
        raise ValueError(f"expected 2D or 3D image, got shape {rgb.shape}")
    if not (10.0 <= hfov_deg < 179.0):
        raise ValueError(f"pinhole hfov_deg must be in [10, 179), got {hfov_deg}")

    height, width = int(rgb.shape[0]), int(rgb.shape[1])
    map_x, map_y, radial_scale = _fisheye_lut(height, width, round(float(hfov_deg), 4), round(float(k1), 6))
    interp = cv2.INTER_NEAREST if is_depth else cv2.INTER_LINEAR
    warped = cv2.remap(rgb, map_x, map_y, interp, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    if is_depth:
        warped = np.where(warped > 0.0, warped * radial_scale, 0.0).astype(rgb.dtype)
    return warped
