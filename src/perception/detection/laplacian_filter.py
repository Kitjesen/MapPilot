"""Laplacian variance blur detector (originally adapted from LOVON).

Skips motion-blurred frames caused by quadruped gait vibration so detectors
process sharp frames. Dispatches to native Rust ``lingtu_vision_core`` when
available, with a pure-Python/OpenCV fallback when disabled or absent.
"""

from __future__ import annotations

import numpy as np

from kernels.perception.vision_core.loader import load_vision_fn


def _py_laplacian_variance(image: np.ndarray) -> float:
    """Reference 3x3 4-neighbor reflect-101 Laplacian variance for 2D gray or 3D BGR images."""
    arr = np.asarray(image)
    if arr.size == 0:
        return 0.0
    if arr.ndim == 3:
        if arr.shape[2] != 3:
            raise ValueError("3D image for laplacian_variance must have 3 BGR channels")
        try:
            import cv2

            gray = cv2.cvtColor(arr, cv2.COLOR_BGR2GRAY)
        except ImportError:
            b = arr[:, :, 0].astype(np.uint32)
            g = arr[:, :, 1].astype(np.uint32)
            r = arr[:, :, 2].astype(np.uint32)
            gray = ((3735 * b + 19235 * g + 9798 * r + 16384) >> 15).astype(np.uint8)
    elif arr.ndim == 2:
        gray = arr
    else:
        raise ValueError("laplacian_variance expects a 2D grayscale or 3D BGR image")

    try:
        import cv2

        src = gray if gray.dtype in (np.uint8, np.uint16, np.int16, np.float64) else gray.astype(np.float64)
        return float(cv2.Laplacian(src, cv2.CV_64F).var())
    except ImportError:
        h, w = gray.shape
        if h == 1 and w == 1:
            return 0.0
        g = gray.astype(np.float64)
        mode = "reflect" if (h > 1 and w > 1) else "edge"
        if h > 1 and w > 1:
            gp = np.pad(g, 1, mode=mode)
        else:
            pad_h = 1 if h > 1 else 0
            pad_w = 1 if w > 1 else 0
            gp = g
            if pad_h:
                gp = np.pad(gp, ((1, 1), (0, 0)), mode="reflect")
            else:
                gp = np.pad(gp, ((1, 1), (0, 0)), mode="edge")
            if pad_w:
                gp = np.pad(gp, ((0, 0), (1, 1)), mode="reflect")
            else:
                gp = np.pad(gp, ((0, 0), (1, 1)), mode="edge")
        lap = gp[:-2, 1:-1] + gp[2:, 1:-1] + gp[1:-1, :-2] + gp[1:-1, 2:] - 4.0 * gp[1:-1, 1:-1]
        return float(lap.var())


_laplacian_variance = load_vision_fn("laplacian_variance", _py_laplacian_variance)


def compute_laplacian_variance(gray: np.ndarray) -> float:
    """Return Laplacian variance (sharpness score) for a 2D grayscale or 3D BGR image."""
    return float(_laplacian_variance(gray))


def is_blurry(image: np.ndarray, threshold: float = 100.0) -> bool:
    """Return True when the image's Laplacian variance falls below ``threshold``."""
    return float(_laplacian_variance(image)) < threshold
