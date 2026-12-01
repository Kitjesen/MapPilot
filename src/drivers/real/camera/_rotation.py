"""Shared image and camera-intrinsics rotation helpers for camera drivers."""

from __future__ import annotations

from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import CameraIntrinsics

_VALID_ROTATIONS = frozenset({0, 90, 180, 270})


def normalize_camera_rotation(rotate: int | None) -> int:
    """Validate and return one discrete image rotation in degrees."""
    value = int(rotate or 0)
    if value not in _VALID_ROTATIONS:
        raise ValueError(f"camera rotation must be one of 0, 90, 180, 270; got {rotate!r}")
    return value


def rotate_image_array(arr: np.ndarray, rotate: int) -> np.ndarray:
    """Rotate an HxW or HxWxC image clockwise by 0/90/180/270 degrees."""
    if rotate == 90:
        return np.rot90(arr, k=3)
    if rotate == 180:
        return np.rot90(arr, k=2)
    if rotate == 270:
        return np.rot90(arr, k=1)
    return arr


def rotate_nv12_array(nv12: np.ndarray, width: int, height: int, rotate: int) -> np.ndarray:
    """Rotate a packed (H*3//2, W) NV12 frame while keeping [U, V] pairs intact."""
    if rotate == 0:
        return nv12
    y_rot = rotate_image_array(nv12[:height, :width], rotate)
    uv_pairs = nv12[height : height + height // 2, :width].reshape(height // 2, width // 2, 2)
    uv_rot = rotate_image_array(uv_pairs, rotate)
    return np.vstack([y_rot, uv_rot.reshape(uv_rot.shape[0], y_rot.shape[1])])


def rotate_camera_intrinsics(intrinsics: CameraIntrinsics, rotate: int) -> CameraIntrinsics:
    """Adjust pixel centers and image dimensions to match ``rotate_image_array``."""
    if rotate == 0:
        return intrinsics
    w, h = intrinsics.width, intrinsics.height
    fx, fy = intrinsics.fx, intrinsics.fy
    cx, cy = intrinsics.cx, intrinsics.cy
    if rotate == 90:
        new_w, new_h, new_fx, new_fy = h, w, fy, fx
        new_cx, new_cy = float(h - 1 - cy), float(cx)
    elif rotate == 180:
        new_w, new_h, new_fx, new_fy = w, h, fx, fy
        new_cx, new_cy = float(w - 1 - cx), float(h - 1 - cy)
    elif rotate == 270:
        new_w, new_h, new_fx, new_fy = h, w, fy, fx
        new_cx, new_cy = float(cy), float(w - 1 - cx)
    else:
        return intrinsics
    return CameraIntrinsics(
        fx=new_fx,
        fy=new_fy,
        cx=new_cx,
        cy=new_cy,
        width=new_w,
        height=new_h,
        frame_id=intrinsics.frame_id,
        depth_scale=intrinsics.depth_scale,
        dist_k1=intrinsics.dist_k1,
        dist_k2=intrinsics.dist_k2,
        dist_p1=intrinsics.dist_p1,
        dist_p2=intrinsics.dist_p2,
        dist_k3=intrinsics.dist_k3,
        ts=intrinsics.ts,
        source_generation=intrinsics.source_generation,
        source_sequence=intrinsics.source_sequence,
    )
