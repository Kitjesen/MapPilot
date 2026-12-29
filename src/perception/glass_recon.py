"""Depth-prior alignment and vertical glass plane extraction for GlassGuard."""

from __future__ import annotations

import ctypes
import logging
import math
import os
import tempfile
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
from scipy import ndimage

from perception.glass_observation import GlassInstance2D, encode_mask_rle

logger = logging.getLogger(__name__)

WORK_MAX_W = 160
WORK_MAX_H = 120
DEFAULT_DEPTH_MODEL = "/var/lib/lingtu/models/depth_anything_v2_vits.onnx"
DEFAULT_TRT_CACHE_DIR = "/var/lib/lingtu/trt_cache"

_MIN_RAW_DEPTH_M = 0.25
_MAX_RAW_DEPTH_M = 8.0
_MIN_GLASS_DEPTH_M = 0.35
_MAX_GLASS_DEPTH_M = 4.8
_PASS_THROUGH_MARGIN_M = 0.35
_MIN_RECON_AREA_FRAC = 0.02
_MIN_WALL_HEIGHT_M = 0.20

_MIN_HOLE_AREA_FRAC = 0.025
_MIN_HOLE_H_FRAC = 0.25
_MIN_HOLE_W_FRAC = 0.10
_MIN_EDGE_DEPTH_M = 0.45
_MAX_EDGE_DEPTH_M = 4.0
_MAX_EDGE_DIFF_M = 0.60
_MIN_EDGE_COV = 0.40


def _downsample_stride(width: int, height: int) -> int:
    return max(1, math.ceil(width / WORK_MAX_W), math.ceil(height / WORK_MAX_H))


def _to_meters(depth_m: np.ndarray, depth_scale: float) -> np.ndarray | None:
    arr = np.asarray(depth_m)
    if arr.ndim != 2 or arr.shape[0] < 12 or arr.shape[1] < 16:
        return None
    if np.issubdtype(arr.dtype, np.integer):
        return arr.astype(np.float32) * float(depth_scale)
    return arr.astype(np.float32, copy=False)


def _resize_nearest(src: np.ndarray, out_h: int, out_w: int) -> np.ndarray:
    in_h, in_w = src.shape[:2]
    if in_h == out_h and in_w == out_w:
        return src
    ys = np.clip((np.arange(out_h) * in_h) // out_h, 0, in_h - 1)
    xs = np.clip((np.arange(out_w) * in_w) // out_w, 0, in_w - 1)
    return src[ys[:, None], xs[None, :]]


def _resize_bilinear_rgb(src: np.ndarray, out_h: int, out_w: int) -> np.ndarray:
    in_h, in_w = src.shape[:2]
    if in_h == out_h and in_w == out_w:
        return src
    ys = np.linspace(0.0, float(in_h - 1), out_h)
    xs = np.linspace(0.0, float(in_w - 1), out_w)
    y0 = np.floor(ys).astype(np.intp)
    x0 = np.floor(xs).astype(np.intp)
    y1 = np.minimum(y0 + 1, in_h - 1)
    x1 = np.minimum(x0 + 1, in_w - 1)
    wy = (ys - y0)[:, None, None].astype(np.float32)
    wx = (xs - x0)[None, :, None].astype(np.float32)
    top = src[y0[:, None], x0[None, :]] * (1.0 - wx) + src[y0[:, None], x1[None, :]] * wx
    bot = src[y1[:, None], x0[None, :]] * (1.0 - wx) + src[y1[:, None], x1[None, :]] * wx
    return top * (1.0 - wy) + bot * wy


def _trt_cache_dir() -> str:
    env_dir = os.getenv("LINGTU_TRT_CACHE_DIR", "").strip()
    candidates = [Path(env_dir)] if env_dir else []
    candidates.append(Path(DEFAULT_TRT_CACHE_DIR))
    for path in candidates:
        try:
            path.mkdir(parents=True, exist_ok=True)
            if os.access(path, os.W_OK):
                return str(path)
        except OSError:
            continue
    fallback = Path(tempfile.gettempdir()) / "lingtu_trt_cache"
    try:
        fallback.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        logger.warning("glass TRT fallback cache dir %s unavailable: %s", fallback, exc)
    else:
        logger.warning(
            "glass TRT cache dir %s unwritable; using ephemeral fallback %s",
            DEFAULT_TRT_CACHE_DIR,
            fallback,
        )
    return str(fallback)


class _TrtTensorMeta:
    def __init__(self, name: str, shape: tuple[int, ...]) -> None:
        self.name = name
        self.shape = list(shape)
        self.type = "tensor(float)"


class _TrtEngineSession:
    """Thin ctypes wrapper around liblingtu_glass_trt.so matching ORT session API."""

    def __init__(self, engine_path: str, lib_path: Path) -> None:
        lib = ctypes.CDLL(str(lib_path))
        lib.glass_trt_create.argtypes = [ctypes.c_char_p]
        lib.glass_trt_create.restype = ctypes.c_void_p
        lib.glass_trt_dims.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
        ]
        lib.glass_trt_dims.restype = ctypes.c_int
        lib.glass_trt_infer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        lib.glass_trt_infer.restype = ctypes.c_int
        lib.glass_trt_destroy.argtypes = [ctypes.c_void_p]
        lib.glass_trt_destroy.restype = None

        handle = lib.glass_trt_create(engine_path.encode())
        if not handle:
            raise RuntimeError(f"failed to load TensorRT glass engine: {engine_path}")
        in_d = (ctypes.c_int32 * 4)()
        out_d = (ctypes.c_int32 * 4)()
        if lib.glass_trt_dims(handle, in_d, out_d) != 0:
            lib.glass_trt_destroy(handle)
            raise RuntimeError(f"failed to query TensorRT dims: {engine_path}")
        self._lib = lib
        self._handle: int | None = int(handle)
        self._in_shape = tuple(int(v) for v in in_d)
        self._out_shape = tuple(int(v) for v in out_d)

    def get_inputs(self) -> list[_TrtTensorMeta]:
        return [_TrtTensorMeta("input", self._in_shape)]

    def get_outputs(self) -> list[_TrtTensorMeta]:
        return [_TrtTensorMeta("output", self._out_shape)]

    def run(self, _output_names: Any, inputs: dict[str, np.ndarray]) -> list[np.ndarray]:
        if not self._handle:
            raise RuntimeError("TensorRT glass session is closed")
        blob = np.ascontiguousarray(next(iter(inputs.values())), dtype=np.float32)
        out = np.empty(self._out_shape, dtype=np.float32)
        rc = self._lib.glass_trt_infer(
            self._handle,
            blob.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        )
        if rc != 0:
            raise RuntimeError(f"TensorRT glass infer failed with rc={rc}")
        return [out]

    def close(self) -> None:
        handle, self._handle = self._handle, None
        if handle:
            self._lib.glass_trt_destroy(handle)


def _find_glass_trt_lib(engine_path: Path) -> Path | None:
    env_lib = os.getenv("LINGTU_GLASS_TRT_LIB", "").strip()
    candidates = [Path(env_lib)] if env_lib else []
    candidates.extend(
        [
            engine_path.with_name("liblingtu_glass_trt.so"),
            Path("/var/lib/lingtu/models/liblingtu_glass_trt.so"),
            Path("/opt/lingtu/current/lib/liblingtu_glass_trt.so"),
        ]
    )
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


def _create_ort_session(model_path: str) -> Any | None:
    if not model_path or not Path(model_path).is_file():
        return None
    path = Path(model_path)
    if path.suffix.lower() in {".engine", ".trt"}:
        lib_path = _find_glass_trt_lib(path)
        if lib_path is None:
            raise RuntimeError(f"liblingtu_glass_trt.so not found for {path}")
        return _TrtEngineSession(str(path), lib_path)
    import onnxruntime as ort  # type: ignore[import-not-found]

    avail = set(ort.get_available_providers())
    providers: list[Any] = []
    if "TensorrtExecutionProvider" in avail:
        providers.append(
            (
                "TensorrtExecutionProvider",
                {
                    "trt_fp16_enable": True,
                    "trt_engine_cache_enable": True,
                    "trt_engine_cache_path": _trt_cache_dir(),
                },
            )
        )
    if "CUDAExecutionProvider" in avail:
        providers.append("CUDAExecutionProvider")
    if "CPUExecutionProvider" in avail:
        providers.append("CPUExecutionProvider")
    return ort.InferenceSession(model_path, providers=providers or None)


def _fit_affine_1d(x: np.ndarray, y: np.ndarray) -> tuple[float, float] | None:
    n = x.size
    if n < 2:
        return None
    mx = float(np.mean(x))
    my = float(np.mean(y))
    dx = x - mx
    var_x = float(np.dot(dx, dx))
    if var_x / n <= 1e-8:
        return None
    s = float(np.dot(dx, y - my)) / var_x
    if not math.isfinite(s) or s <= 1e-9:
        return None
    t = my - s * mx
    if not math.isfinite(t):
        return None
    return s, t


def _score_affine(
    p_all: np.ndarray,
    r_all: np.ndarray,
    s: float,
    t: float,
    tau_m: float,
    prior_is_inverse: bool,
) -> tuple[np.ndarray, float, int, float]:
    # Depth-scaled tolerance and asymmetric penalty kill flat background-hijack fits
    # where clean D435i pass-through glass reads far behind the predicted glass plane.
    tau = np.maximum(tau_m, 0.06 * r_all)
    neg_tol = np.maximum(0.25, 0.12 * r_all)
    if prior_is_inverse:
        denom = s * p_all + t
        ok = denom > 1e-4
        safe = np.where(ok, denom, 1.0)
        d_pred = 1.0 / safe
    else:
        d_pred = s * p_all + t
        ok = d_pred > 1e-4
    err = np.abs(d_pred - r_all)
    inliers = ok & (err < tau)
    neg_out = (~ok) | ((d_pred - r_all) >= neg_tol)
    count = int(np.count_nonzero(inliers))
    neg_count = int(np.count_nonzero(neg_out))
    score = float(count) - 2.0 * float(neg_count)
    mae = float(np.mean(err[inliers])) if count > 0 else float("inf")
    return inliers, score, count, mae


def align_depth_local_ransac(
    d_prior: np.ndarray,
    d_raw: np.ndarray,
    *,
    grid: tuple[int, int] = (8, 6),
    tau_m: float = 0.15,
    min_valid: int = 16,
    prior_is_inverse: bool = True,
    exclude_mask: np.ndarray | None = None,
) -> tuple[float, float, float] | None:
    """Align a relative or inverse depth prior to metric RGB-D depth via local RANSAC."""
    p_arr = np.asarray(d_prior)
    r_arr = np.asarray(d_raw)
    if p_arr.ndim != 2 or r_arr.ndim != 2 or p_arr.shape != r_arr.shape:
        return None
    h, w = r_arr.shape
    if h < 4 or w < 4:
        return None

    stride = _downsample_stride(w, h)
    p_sub = p_arr[::stride, ::stride].astype(np.float64, copy=False)
    r_sub = r_arr[::stride, ::stride].astype(np.float64, copy=False)
    valid = (
        np.isfinite(r_sub)
        & (r_sub > _MIN_RAW_DEPTH_M)
        & (r_sub < _MAX_RAW_DEPTH_M)
        & np.isfinite(p_sub)
    )
    if exclude_mask is not None:
        ex_arr = np.asarray(exclude_mask, dtype=bool)
        if ex_arr.ndim == 2:
            ex_sub = (
                ex_arr[::stride, ::stride]
                if ex_arr.shape == r_arr.shape
                else _resize_nearest(ex_arr.astype(np.uint8), p_sub.shape[0], p_sub.shape[1]).astype(bool)
            )
            valid &= ~ex_sub

    total_valid = int(np.count_nonzero(valid))
    if total_valid < min_valid:
        return None

    p_all = p_sub[valid]
    r_all = r_sub[valid]
    y_all = (1.0 / r_all) if prior_is_inverse else r_all

    candidates: list[tuple[float, float]] = []
    gx = max(1, int(grid[0]))
    gy = max(1, int(grid[1]))
    xs = np.linspace(0, p_sub.shape[1], gx + 1, dtype=int)
    ys = np.linspace(0, p_sub.shape[0], gy + 1, dtype=int)
    for iy in range(gy):
        y0, y1 = int(ys[iy]), int(ys[iy + 1])
        for ix in range(gx):
            x0, x1 = int(xs[ix]), int(xs[ix + 1])
            patch_mask = valid[y0:y1, x0:x1]
            if int(np.count_nonzero(patch_mask)) < min_valid:
                continue
            xp = p_sub[y0:y1, x0:x1][patch_mask]
            rp = r_sub[y0:y1, x0:x1][patch_mask]
            yp = (1.0 / rp) if prior_is_inverse else rp
            fit = _fit_affine_1d(xp, yp)
            if fit is not None:
                candidates.append(fit)

    # Deterministic 2-point global proposals avoid flat fronto-parallel wall degeneracy.
    q25, q75 = np.percentile(p_all, (25.0, 75.0))
    min_dp = max(1e-3, 0.05 * float(q75 - q25))
    rng = np.random.default_rng(0)
    for _ in range(64):
        i0, i1 = rng.choice(total_valid, size=2, replace=False)
        dp = float(p_all[i1] - p_all[i0])
        if abs(dp) < min_dp:
            continue
        s = float(y_all[i1] - y_all[i0]) / dp
        if not math.isfinite(s) or s <= 1e-9:
            continue
        t = float(y_all[i0]) - s * float(p_all[i0])
        if math.isfinite(t):
            candidates.append((s, t))

    best_inliers: np.ndarray | None = None
    best_score = float("-inf")
    best_count = 0
    best_mae = float("inf")

    for s_cand, t_cand in candidates:
        inliers, score, count, mae = _score_affine(
            p_all, r_all, s_cand, t_cand, tau_m, prior_is_inverse
        )
        if score > best_score or (score == best_score and mae < best_mae):
            best_inliers = inliers
            best_score = score
            best_count = count
            best_mae = mae

    min_inliers = max(min_valid, int(0.15 * total_valid))
    if best_inliers is None or best_count < min_inliers:
        return None

    refit = _fit_affine_1d(p_all[best_inliers], y_all[best_inliers])
    if refit is None:
        return None
    s_star, t_star = refit
    _, _, final_count, _ = _score_affine(p_all, r_all, s_star, t_star, tau_m, prior_is_inverse)
    if final_count < min_inliers:
        return None
    return float(s_star), float(t_star), float(final_count) / float(total_valid)


def apply_depth_align(
    d_prior: np.ndarray,
    s: float,
    t: float,
    *,
    prior_is_inverse: bool = True,
) -> np.ndarray:
    """Apply fitted affine parameters to produce metric aligned depth."""
    p = np.asarray(d_prior, dtype=np.float64)
    out = np.full(p.shape, np.nan, dtype=np.float32)
    finite = np.isfinite(p)
    if prior_is_inverse:
        denom = s * p + t
        ok = finite & (denom > 1e-4)
        out[ok] = (1.0 / denom[ok]).astype(np.float32)
    else:
        val = s * p + t
        ok = finite & (val > 1e-4)
        out[ok] = val[ok].astype(np.float32)
    return out


_ADE20K_GLASS_CLASS_IDS = (8, 27, 58, 147)  # windowpane, mirror, screen door, glass.
_TRANS10K_GLASS_CLASS_IDS = (3, 5, 7, 9)  # window, freezer, door, wall.


def _parse_class_ids(raw: str | None) -> tuple[int, ...]:
    if not raw:
        return _ADE20K_GLASS_CLASS_IDS
    ids = []
    for tok in raw.split(","):
        tok = tok.strip()
        if not tok:
            continue
        try:
            ids.append(int(tok))
        except ValueError:
            continue
    return tuple(ids) if ids else _ADE20K_GLASS_CLASS_IDS


def _dynamic_resize_hw(orig_h: int, orig_w: int, max_side: int, multiple: int = 14) -> tuple[int, int]:
    scale = float(max_side) / float(max(orig_h, orig_w, 1))
    h = max(multiple, int(round((orig_h * scale) / multiple)) * multiple)
    w = max(multiple, int(round((orig_w * scale) / multiple)) * multiple)
    return h, w


def _decode_mask_rle(width: int, height: int, runs: tuple[int, ...]) -> np.ndarray:
    if width <= 0 or height <= 0 or not runs:
        return np.zeros((0, 0), dtype=bool)
    flat = np.zeros(width * height, dtype=bool)
    pos = 0
    for i, run in enumerate(runs):
        r = int(run)
        if i % 2 == 1 and r > 0:
            flat[pos : pos + r] = True
        pos += r
    return flat.reshape((height, width))


def _bbox_iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    x0 = max(a[0], b[0])
    y0 = max(a[1], b[1])
    x1 = min(a[2], b[2])
    y1 = min(a[3], b[3])
    iw = max(0.0, x1 - x0)
    ih = max(0.0, y1 - y0)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    aa = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    bb = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = aa + bb - inter
    return inter / union if union > 0.0 else 0.0


class OnnxDepthPrior:
    """Lazy optional ONNX runner for monocular inverse-depth estimation."""

    def __init__(self, model_path: str | None = None, *, max_side: int | None = None) -> None:
        raw = model_path if model_path is not None else os.getenv("LINGTU_GLASS_DEPTH_MODEL", "")
        self._model_path = raw.strip() or DEFAULT_DEPTH_MODEL
        if max_side is None:
            env_side = os.getenv("LINGTU_GLASS_DEPTH_MAX_SIDE", "392").strip()
            try:
                parsed = int(env_side) if env_side else 392
            except ValueError:
                parsed = 392
            self._max_side = max(140, parsed)
        else:
            self._max_side = max(140, int(max_side))
        self._session: Any | None = None
        self._input_name = ""
        self._input_dtype: Any = np.float32
        self._input_hw = (518, 518)
        self._dynamic_hw = False
        self._unavailable = False
        self._lock = threading.Lock()
        self._warming_up = False

    @property
    def available(self) -> bool:
        return (not self._unavailable) and (
            self._session is not None or Path(self._model_path).is_file()
        )

    @property
    def warming_up(self) -> bool:
        return self._warming_up

    def start_warmup(self) -> None:
        """Build/load the ORT/TRT session on a background thread so frame 1 never stalls."""
        if self._session is not None or self._unavailable or self._warming_up:
            return
        if not Path(self._model_path).is_file():
            self._unavailable = True
            return
        self._warming_up = True

        def _bg() -> None:
            try:
                self._ensure_session()
            finally:
                self._warming_up = False

        threading.Thread(target=_bg, name="glass-depth-onnx-warmup", daemon=True).start()

    def _ensure_session(self) -> Any | None:
        if self._session is not None:
            return self._session
        if self._unavailable:
            return None
        with self._lock:
            if self._session is not None:
                return self._session
            if self._unavailable:
                return None
            try:
                sess = _create_ort_session(self._model_path)
                if sess is None:
                    self._unavailable = True
                    return None
                inp = sess.get_inputs()[0]
                self._input_name = inp.name
                self._input_dtype = (
                    np.float16 if "float16" in str(getattr(inp, "type", "")).lower() else np.float32
                )
                shape = inp.shape
                if len(shape) == 4 and isinstance(shape[2], int) and isinstance(shape[3], int):
                    self._input_hw = (int(shape[2]), int(shape[3]))
                    self._dynamic_hw = False
                else:
                    self._dynamic_hw = True
                self._session = sess
                return sess
            except Exception as exc:
                self._unavailable = True
                logger.warning("glass depth ONNX unavailable (%s): %s", self._model_path, exc)
                return None

    def __call__(self, color_bgr: np.ndarray) -> np.ndarray | None:
        if self._warming_up and self._session is None:
            return None
        sess = self._ensure_session()
        if sess is None:
            return None
        img = np.asarray(color_bgr)
        if img.ndim != 3 or img.shape[2] != 3 or img.shape[0] < 12 or img.shape[1] < 16:
            return None
        orig_h, orig_w = int(img.shape[0]), int(img.shape[1])
        in_h, in_w = (
            _dynamic_resize_hw(orig_h, orig_w, self._max_side, 14)
            if self._dynamic_hw
            else self._input_hw
        )
        try:
            import cv2  # type: ignore[import-not-found]

            rgb_u8 = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            resized = cv2.resize(rgb_u8, (in_w, in_h), interpolation=cv2.INTER_LINEAR).astype(
                np.float32
            ) * (1.0 / 255.0)
        except Exception:
            rgb = img[:, :, ::-1].astype(np.float32) * (1.0 / 255.0)
            resized = _resize_bilinear_rgb(rgb, in_h, in_w)
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        blob = np.transpose((resized - mean) / std, (2, 0, 1))[None, ...].astype(self._input_dtype)
        try:
            out = sess.run(None, {self._input_name: blob})[0]
        except Exception as exc:
            self._unavailable = True
            logger.warning("glass depth ONNX inference failed; disabling model: %s", exc)
            return None
        prior = np.squeeze(np.asarray(out, dtype=np.float32))
        if prior.ndim != 2:
            return None
        return _resize_nearest(prior, orig_h, orig_w)

    def close(self) -> None:
        sess, self._session = self._session, None
        close_fn = getattr(sess, "close", None)
        if callable(close_fn):
            close_fn()


class OnnxGlassMaskSegmenter:
    """Optional ONNX 2D glass mask sidecar supporting binary and multi-class models."""

    def __init__(
        self,
        model_path: str | None = None,
        *,
        threshold: float = 0.5,
        class_ids: tuple[int, ...] | None = None,
    ) -> None:
        raw = model_path if model_path is not None else os.getenv("LINGTU_GLASS_MASK_MODEL", "")
        self._model_path = raw.strip()
        self._threshold = float(threshold)
        env_ids = os.getenv("LINGTU_GLASS_MASK_CLASS_IDS", "").strip()
        self._explicit_class_ids = (class_ids is not None) or bool(env_ids)
        self._class_ids = (
            tuple(int(c) for c in class_ids)
            if class_ids is not None
            else _parse_class_ids(env_ids or None)
        )
        self._session: Any | None = None
        self._input_name = ""
        self._input_dtype: Any = np.float32
        self._input_hw = (384, 384)
        self._multiclass = ("segformer" in self._model_path.lower()) or ("ade" in self._model_path.lower())
        self._unavailable = not bool(self._model_path)
        self._lock = threading.Lock()
        self._warming_up = False

    @property
    def available(self) -> bool:
        return (not self._unavailable) and (
            self._session is not None or (bool(self._model_path) and Path(self._model_path).is_file())
        )

    @property
    def warming_up(self) -> bool:
        return self._warming_up

    def start_warmup(self) -> None:
        """Build/load the mask ORT/TRT session asynchronously off the hot path."""
        if self._session is not None or self._unavailable or self._warming_up:
            return
        if not self._model_path or not Path(self._model_path).is_file():
            self._unavailable = True
            return
        self._warming_up = True

        def _bg() -> None:
            try:
                self._ensure_session()
            finally:
                self._warming_up = False

        threading.Thread(target=_bg, name="glass-mask-onnx-warmup", daemon=True).start()

    def _ensure_session(self) -> Any | None:
        if self._session is not None:
            return self._session
        if self._unavailable:
            return None
        with self._lock:
            if self._session is not None:
                return self._session
            if self._unavailable:
                return None
            try:
                sess = _create_ort_session(self._model_path)
                if sess is None:
                    self._unavailable = True
                    return None
                inp = sess.get_inputs()[0]
                self._input_name = inp.name
                self._input_dtype = (
                    np.float16 if "float16" in str(getattr(inp, "type", "")).lower() else np.float32
                )
                shape = inp.shape
                if len(shape) == 4 and isinstance(shape[2], int) and isinstance(shape[3], int):
                    self._input_hw = (int(shape[2]), int(shape[3]))
                elif self._multiclass:
                    self._input_hw = (512, 512)
                out_shape = sess.get_outputs()[0].shape
                if len(out_shape) == 4 and isinstance(out_shape[1], int) and out_shape[1] >= 10:
                    self._multiclass = True
                self._session = sess
                return sess
            except Exception as exc:
                self._unavailable = True
                logger.warning("glass mask ONNX unavailable (%s): %s", self._model_path, exc)
                return None

    def segment(
        self,
        color_bgr: np.ndarray,
        *,
        max_instances: int = 8,
    ) -> tuple[tuple[GlassInstance2D, ...], np.ndarray | None]:
        if self._warming_up and self._session is None:
            return (), None
        sess = self._ensure_session()
        if sess is None:
            return (), None
        img = np.asarray(color_bgr)
        if img.ndim != 3 or img.shape[2] != 3 or img.shape[0] < 12 or img.shape[1] < 16:
            return (), None
        orig_h, orig_w = int(img.shape[0]), int(img.shape[1])
        in_h, in_w = self._input_hw
        try:
            import cv2  # type: ignore[import-not-found]

            rgb_u8 = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            resized = cv2.resize(rgb_u8, (in_w, in_h), interpolation=cv2.INTER_LINEAR).astype(
                np.float32
            ) * (1.0 / 255.0)
        except Exception:
            rgb = img[:, :, ::-1].astype(np.float32) * (1.0 / 255.0)
            resized = _resize_bilinear_rgb(rgb, in_h, in_w)
        if self._multiclass:
            mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
            std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
            resized = (resized - mean) / std
        blob = np.transpose(resized, (2, 0, 1))[None, ...].astype(self._input_dtype)
        try:
            out = sess.run(None, {self._input_name: blob})[0]
        except Exception as exc:
            self._unavailable = True
            logger.warning("glass mask ONNX inference failed; disabling model: %s", exc)
            return (), None
        raw = np.asarray(out, dtype=np.float32)
        logits = np.squeeze(raw)
        probs_c: np.ndarray | None = None
        if logits.ndim == 3 and logits.shape[0] >= 10:
            self._multiclass = True
            shifted = logits - np.max(logits, axis=0, keepdims=True)
            exp_l = np.exp(np.clip(shifted, -30.0, 0.0))
            probs_c = exp_l / np.maximum(np.sum(exp_l, axis=0, keepdims=True), 1e-8)
            target_ids = (
                _TRANS10K_GLASS_CLASS_IDS
                if (not self._explicit_class_ids and probs_c.shape[0] == 12)
                else self._class_ids
            )
            valid_ids = [cid for cid in target_ids if 0 <= cid < probs_c.shape[0]]
            if not valid_ids:
                return (), None
            probs = np.sum(probs_c[valid_ids], axis=0)
        elif logits.ndim == 3 and logits.shape[0] == 2:
            # 2-class [bg, glass] logits: take foreground class 1 softmax probability.
            diff = np.clip(logits[1] - logits[0], -20.0, 20.0)
            probs = 1.0 / (1.0 + np.exp(-diff))
        else:
            if logits.ndim == 3:
                logits = logits[0]
            if logits.ndim != 2:
                return (), None
            probs = 1.0 / (1.0 + np.exp(-np.clip(logits, -20.0, 20.0))) if (
                logits.min() < 0.0 or logits.max() > 1.0
            ) else logits
        stride = _downsample_stride(orig_w, orig_h)
        sub_h = max(1, math.ceil(orig_h / stride))
        sub_w = max(1, math.ceil(orig_w / stride))
        prob_sub = _resize_nearest(probs, sub_h, sub_w)
        door_sub = (
            _resize_nearest(probs_c[7], sub_h, sub_w)
            if (probs_c is not None and probs_c.shape[0] == 12)
            else None
        )
        binary = prob_sub >= self._threshold
        if not np.any(binary):
            return (), None
        labeled, num = ndimage.label(binary)
        counts = np.bincount(labeled.ravel())[1:]
        order = np.argsort(-counts)
        min_area = max(12, int(math.ceil(_MIN_RECON_AREA_FRAC * sub_h * sub_w)))
        instances: list[GlassInstance2D] = []
        for idx in order:
            area = int(counts[idx])
            if area < min_area:
                break
            comp = labeled == (int(idx) + 1)
            ys, xs = np.nonzero(comp)
            conf = float(np.mean(prob_sub[comp]))
            label = (
                "glass_door"
                if (door_sub is not None and float(np.mean(door_sub[comp])) >= 0.5 * conf)
                else "glass_wall"
            )
            mask_w, mask_h, mask_rle = encode_mask_rle(comp)
            bbox = (
                float(xs.min() * stride),
                float(ys.min() * stride),
                float(min(orig_w, (xs.max() + 1) * stride)),
                float(min(orig_h, (ys.max() + 1) * stride)),
            )
            instances.append(
                GlassInstance2D(
                    instance_id=len(instances) + 1,
                    label=label,
                    confidence=min(0.95, max(0.45, conf)),
                    bbox=bbox,
                    mask_w=mask_w,
                    mask_h=mask_h,
                    mask_rle=mask_rle,
                    plane_3d=None,
                )
            )
            if len(instances) >= max_instances:
                break
        full_mask = _resize_nearest(binary.astype(np.uint8), orig_h, orig_w).astype(bool)
        return tuple(instances), full_mask

    def close(self) -> None:
        sess, self._session = self._session, None
        close_fn = getattr(sess, "close", None)
        if callable(close_fn):
            close_fn()


def _read_intrinsics(
    intrinsics: Any,
    full_w: int,
    full_h: int,
) -> tuple[float, float, float, float, float, float] | None:
    if intrinsics is None:
        return None
    vals = []
    for name in ("fx", "fy", "cx", "cy"):
        raw = getattr(intrinsics, name, None)
        if not isinstance(raw, (int, float, np.number)) or isinstance(raw, bool):
            return None
        val = float(raw)
        if not math.isfinite(val):
            return None
        vals.append(val)
    fx, fy, cx, cy = vals
    if fx <= 1.0 or fy <= 1.0:
        return None
    iw_raw = getattr(intrinsics, "width", full_w)
    ih_raw = getattr(intrinsics, "height", full_h)
    iw = float(iw_raw) if isinstance(iw_raw, (int, float, np.number)) and float(iw_raw) > 0 else float(full_w)
    ih = float(ih_raw) if isinstance(ih_raw, (int, float, np.number)) and float(ih_raw) > 0 else float(full_h)
    return fx, fy, cx, cy, iw / float(full_w), ih / float(full_h)


def _read_transform(map_from_camera: Any) -> np.ndarray | None:
    if map_from_camera is None:
        return None
    try:
        tf = np.asarray(map_from_camera, dtype=np.float64)
    except (TypeError, ValueError):
        return None
    if tf.shape != (4, 4) or not np.all(np.isfinite(tf)):
        return None
    return tf


def _backproject_pts(
    us_sub: np.ndarray,
    vs_sub: np.ndarray,
    depths: np.ndarray,
    stride: int,
    intr: tuple[float, float, float, float, float, float],
    tf: np.ndarray,
) -> np.ndarray:
    fx, fy, cx, cy, sx, sy = intr
    u = us_sub.astype(np.float64) * (stride * sx)
    v = vs_sub.astype(np.float64) * (stride * sy)
    z = depths.astype(np.float64)
    pts_cam = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    return (tf[:3, :3] @ pts_cam.T).T + tf[:3, 3]


def _backproject_one(
    u_sub: float,
    v_sub: float,
    depth: float,
    stride: int,
    intr: tuple[float, float, float, float, float, float],
    tf: np.ndarray,
) -> np.ndarray:
    fx, fy, cx, cy, sx, sy = intr
    u = u_sub * (stride * sx)
    v = v_sub * (stride * sy)
    p_cam = np.array([(u - cx) * depth / fx, (v - cy) * depth / fy, depth], dtype=np.float64)
    return tf[:3, :3] @ p_cam + tf[:3, 3]


def _fit_vert_plane(
    pts: np.ndarray,
    cam_xy: np.ndarray,
    *,
    dist_thresh: float = 0.06,
    horiz_nz_max: float = 0.35,
    iters: int = 48,
) -> tuple[np.ndarray, np.ndarray, float, float, np.ndarray, float, np.ndarray] | None:
    """Two-stage SVD-refined RANSAC: reject floor/ceiling ribbons, fit coherent vertical wall."""
    n_pts = pts.shape[0]
    if n_pts < 12:
        return None

    rng = np.random.default_rng(0)
    work = pts[np.linspace(0, n_pts - 1, 512, dtype=int)] if n_pts > 512 else pts
    m = work.shape[0]

    # Stage 1: dominant 3D plane check with non-degenerate triangle area + SVD refit.
    best_3d_count = 0
    best_3d_normal: np.ndarray | None = None
    best_3d_d = 0.0
    for _ in range(iters * 2):
        i0, i1, i2 = rng.choice(m, size=3, replace=False)
        n_vec = np.cross(work[i1] - work[i0], work[i2] - work[i0])
        n_norm = float(np.linalg.norm(n_vec))
        if n_norm < 0.01:
            continue
        n_unit = n_vec / n_norm
        d_val = -float(np.dot(n_unit, work[i0]))
        count = int(np.count_nonzero(np.abs(work @ n_unit + d_val) < dist_thresh))
        if count > best_3d_count:
            best_3d_count = count
            best_3d_normal = n_unit
            best_3d_d = d_val
            if count >= int(0.95 * m):
                break

    if best_3d_normal is None:
        return None
    in3d_mask = np.abs(pts @ best_3d_normal + best_3d_d) < dist_thresh
    inliers_3d = pts[in3d_mask]
    if inliers_3d.shape[0] < 12:
        return None
    # SVD-refine 3D normal and enforce minimum vertical height (reject glossy floor strips).
    c3 = inliers_3d.mean(axis=0)
    _, _, vh3 = np.linalg.svd(inliers_3d - c3, full_matrices=False)
    n3_refined = vh3[2]
    if abs(float(n3_refined[2])) > horiz_nz_max:
        return None
    z3 = inliers_3d[:, 2]
    z3_lo, z3_hi = (float(v) for v in np.percentile(z3, (1.0, 99.0))) if z3.size >= 50 else (float(z3.min()), float(z3.max()))
    if (z3_hi - z3_lo) < _MIN_WALL_HEIGHT_M:
        return None

    # Stage 2: vertical 2D line RANSAC on `inliers_3d[:, :2]` + 2D SVD refit.
    xy = inliers_3d[:, :2]
    work_xy = xy[np.linspace(0, xy.shape[0] - 1, 512, dtype=int)] if xy.shape[0] > 512 else xy
    mw = work_xy.shape[0]
    best_2d_count = 0
    best_n2: np.ndarray | None = None
    best_p0: np.ndarray | None = None
    for _ in range(iters * 2):
        j0, j1 = rng.choice(mw, size=2, replace=False)
        diff = work_xy[j1] - work_xy[j0]
        seg_len = float(np.linalg.norm(diff))
        if seg_len < 0.15:
            continue
        n2 = np.array([-diff[1], diff[0]], dtype=np.float64) / seg_len
        count = int(np.count_nonzero(np.abs((work_xy - work_xy[j0]) @ n2) < dist_thresh))
        if count > best_2d_count:
            best_2d_count = count
            best_n2 = n2
            best_p0 = work_xy[j0]
            if count >= int(0.95 * mw):
                break

    if best_n2 is None or best_p0 is None:
        return None

    in2_mask = np.abs((xy - best_p0) @ best_n2) < dist_thresh
    if int(np.count_nonzero(in2_mask)) < 12:
        return None
    in_xy_init = xy[in2_mask]
    center = in_xy_init.mean(axis=0)
    _, _, vh = np.linalg.svd(in_xy_init - center, full_matrices=False)
    tangent = vh[0]
    normal = vh[1]
    if float(np.dot(normal, cam_xy - center)) < 0.0:
        normal = -normal

    # Re-evaluate coherent final inlier mask against the SVD-refined line intersected with Stage 1.
    final_mask = in3d_mask & (np.abs((pts[:, :2] - center) @ normal) < dist_thresh)
    inliers = pts[final_mask]
    plane_ratio = float(inliers.shape[0]) / float(n_pts)
    if inliers.shape[0] < 12 or plane_ratio < 0.50:
        return None

    in_xy = inliers[:, :2]
    proj = (in_xy - center) @ tangent
    z_vals = inliers[:, 2]
    if proj.size >= 50:
        s0, s1 = (float(v) for v in np.percentile(proj, (1.0, 99.0)))
        z_min, z_max = (float(v) for v in np.percentile(z_vals, (1.0, 99.0)))
    else:
        s0, s1 = float(proj.min()), float(proj.max())
        z_min, z_max = float(z_vals.min()), float(z_vals.max())

    p0 = center + s0 * tangent
    p1 = center + s1 * tangent
    span = float(np.linalg.norm(p1 - p0))
    if not (0.35 <= span <= 6.5) or (z_max - z_min) < _MIN_WALL_HEIGHT_M:
        return None
    return p0, p1, z_min, z_max, normal, plane_ratio, final_mask


def _open_floor_vetoed(
    d_sub: np.ndarray,
    disc: np.ndarray,
    comp_plane: np.ndarray,
    p0: np.ndarray,
    p1: np.ndarray,
    normal_cam: np.ndarray,
    stride: int,
    intr: tuple[float, float, float, float, float, float],
    tf: np.ndarray,
) -> bool:
    sh, sw = d_sub.shape
    ys_p, xs_p = np.nonzero(comp_plane)
    if xs_p.size == 0:
        return False
    y_bot = np.full(sw, -1, dtype=int)
    np.maximum.at(y_bot, xs_p, ys_p)
    col_mask = y_bot >= 0
    row_grid = np.arange(sh)[:, None]
    below_mask = (
        col_mask[None, :]
        & (row_grid > y_bot[None, :])
        & (~disc)
        & np.isfinite(d_sub)
        & (d_sub > _MIN_RAW_DEPTH_M)
        & (d_sub < _MAX_RAW_DEPTH_M)
    )
    by, bx = np.nonzero(below_mask)
    if bx.size < 6:
        return False

    bot_start = int(0.65 * sh)
    f_mask = (~disc[bot_start:, :]) & np.isfinite(d_sub[bot_start:, :]) & (d_sub[bot_start:, :] > _MIN_RAW_DEPTH_M) & (d_sub[bot_start:, :] < _MAX_RAW_DEPTH_M)
    fy_rel, fx_f = np.nonzero(f_mask)
    cam_z = float(tf[2, 3])
    if fx_f.size >= 16:
        fy_f = fy_rel + bot_start
        floor_pts = _backproject_pts(fx_f, fy_f, d_sub[fy_f, fx_f], stride, intr, tf)
        z_floor = min(float(np.percentile(floor_pts[:, 2], 5.0)), cam_z - 0.10)
    else:
        z_floor = cam_z - 0.5

    pts_b = _backproject_pts(bx, by, d_sub[by, bx], stride, intr, tf)
    span = float(np.linalg.norm(p1 - p0))
    if span < 1e-4:
        return False
    tangent = (p1 - p0) / span
    n_away = -normal_cam
    mid = 0.5 * (p0 + p1)
    s = (pts_b[:, :2] - p0) @ tangent
    on_span = (s >= 0.0) & (s <= span) & (pts_b[:, 2] >= z_floor - 0.20) & (pts_b[:, 2] <= z_floor + 0.25)
    sel = pts_b[on_span]
    if sel.shape[0] < 6:
        return False
    sd = (sel[:, :2] - mid) @ n_away
    far_frac = float(np.count_nonzero(sd > 0.35)) / float(sel.shape[0])
    return far_frac >= 0.25 or float(np.median(sd)) > 0.35


def _plane_3d_dict(
    p0: np.ndarray,
    p1: np.ndarray,
    z_min: float,
    z_max: float,
    normal: np.ndarray,
    hole_ratio: float,
    pass_ratio: float,
    source: str,
) -> dict[str, Any]:
    return {
        "p0": [round(float(p0[0]), 4), round(float(p0[1]), 4)],
        "p1": [round(float(p1[0]), 4), round(float(p1[1]), 4)],
        "z_min": round(float(z_min), 4),
        "z_max": round(float(z_max), 4),
        "normal": [round(float(normal[0]), 4), round(float(normal[1]), 4)],
        "hole_ratio": round(float(hole_ratio), 4),
        "pass_through_ratio": round(float(pass_ratio), 4),
        "source": source,
    }


def extract_rgbd_depth_hole_instances(
    depth_m: np.ndarray,
    intrinsics: Any,
    map_from_camera: np.ndarray,
    *,
    depth_scale: float = 1.0,
    max_instances: int = 8,
) -> tuple[GlassInstance2D, ...]:
    """Zero-model fallback detecting framed vertical RGB-D depth holes."""
    depth_f = _to_meters(depth_m, depth_scale)
    if depth_f is None or max_instances <= 0:
        return ()
    full_h, full_w = depth_f.shape
    intr = _read_intrinsics(intrinsics, full_w, full_h)
    tf = _read_transform(map_from_camera)
    if intr is None or tf is None:
        return ()

    stride = _downsample_stride(full_w, full_h)
    d_sub = depth_f[::stride, ::stride]
    sh, sw = d_sub.shape
    min_area = max(12, int(math.ceil(_MIN_HOLE_AREA_FRAC * sh * sw)))
    strip_w = max(3, int(round(0.05 * sw)))

    hole = (~np.isfinite(d_sub)) | (d_sub <= 0.0)
    labeled, num_labels = ndimage.label(hole)
    if num_labels <= 0:
        return ()

    counts = np.bincount(labeled.ravel())[1:]
    order = np.argsort(-counts)
    cam_xy = tf[:2, 3]
    out: list[GlassInstance2D] = []

    for idx in order:
        area = int(counts[idx])
        if area < min_area:
            break
        cid = int(idx) + 1
        comp = labeled == cid
        ys, xs = np.nonzero(comp)
        y0, y1 = int(ys.min()), int(ys.max())
        x0, x1 = int(xs.min()), int(xs.max())
        comp_h = y1 - y0 + 1
        comp_w = x1 - x0 + 1
        if comp_h < _MIN_HOLE_H_FRAC * sh or comp_w < _MIN_HOLE_W_FRAC * sw:
            continue
        if x0 <= 0 or x1 + 1 >= sw:
            continue

        left_strip = d_sub[y0 : y1 + 1, max(0, x0 - strip_w) : x0]
        right_strip = d_sub[y0 : y1 + 1, x1 + 1 : min(sw, x1 + 1 + strip_w)]
        if left_strip.size == 0 or right_strip.size == 0:
            continue
        left_valid = np.isfinite(left_strip) & (left_strip >= _MIN_EDGE_DEPTH_M) & (left_strip <= _MAX_EDGE_DEPTH_M)
        right_valid = np.isfinite(right_strip) & (right_strip >= _MIN_EDGE_DEPTH_M) & (right_strip <= _MAX_EDGE_DEPTH_M)
        if (
            float(np.count_nonzero(left_valid)) / left_strip.size < _MIN_EDGE_COV
            or float(np.count_nonzero(right_valid)) / right_strip.size < _MIN_EDGE_COV
        ):
            continue

        d_left = float(np.median(left_strip[left_valid]))
        d_right = float(np.median(right_strip[right_valid]))
        if abs(d_left - d_right) > _MAX_EDGE_DIFF_M:
            continue
        d_plane = 0.5 * (d_left + d_right)

        below = d_sub[y1 + 1 : sh, x0 : x1 + 1]
        if below.size > 0:
            b_valid = np.isfinite(below) & (below > 0.0)
            b_vals = below[b_valid]
            if b_vals.size >= 6:
                far_frac = float(np.count_nonzero(b_vals > d_plane + 0.35)) / float(b_vals.size)
                if far_frac >= 0.25 or float(np.median(b_vals)) > d_plane + 0.35:
                    continue

        sill = d_sub[y1 + 1 : min(sh, y1 + 5), x0 : x1 + 1]
        has_solid_sill = False
        if sill.size > 0:
            s_valid = np.isfinite(sill) & (sill > 0.0)
            if float(np.count_nonzero(s_valid)) / float(sill.size) >= 0.40:
                has_solid_sill = abs(float(np.median(sill[s_valid])) - d_plane) <= 0.45

        v_mid = 0.5 * (y0 + y1)
        p0_3d = _backproject_one(float(x0), v_mid, d_left, stride, intr, tf)
        p1_3d = _backproject_one(float(x1), v_mid, d_right, stride, intr, tf)
        p0, p1 = p0_3d[:2], p1_3d[:2]
        span = float(np.linalg.norm(p1 - p0))
        if not (0.35 <= span <= 4.5):
            continue

        corners = np.stack(
            (
                _backproject_one(float(x0), float(y0), d_left, stride, intr, tf),
                _backproject_one(float(x0), float(y1), d_left, stride, intr, tf),
                _backproject_one(float(x1), float(y0), d_right, stride, intr, tf),
                _backproject_one(float(x1), float(y1), d_right, stride, intr, tf),
            ),
            axis=0,
        )
        z_min = float(corners[:, 2].min())
        z_max = float(corners[:, 2].max())
        if (z_max - z_min) < _MIN_WALL_HEIGHT_M:
            continue

        tangent = (p1 - p0) / span
        normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
        if float(np.dot(normal, cam_xy - 0.5 * (p0 + p1))) < 0.0:
            normal = -normal

        hole_ratio = float(area) / float(comp_h * comp_w)
        mask_w, mask_h, mask_rle = encode_mask_rle(comp)
        bbox = (
            float(x0 * stride),
            float(y0 * stride),
            float(min(full_w, (x1 + 1) * stride)),
            float(min(full_h, (y1 + 1) * stride)),
        )
        plane_3d = _plane_3d_dict(p0, p1, z_min, z_max, normal, hole_ratio, 0.0, "rgbd_hole")
        plane_3d["has_solid_sill"] = bool(has_solid_sill)
        out.append(
            GlassInstance2D(
                instance_id=len(out) + 1,
                label="glass_wall",
                confidence=0.65,
                bbox=bbox,
                mask_w=mask_w,
                mask_h=mask_h,
                mask_rle=mask_rle,
                plane_3d=plane_3d,
            )
        )
        if len(out) >= max_instances:
            break
    return tuple(out)


def extract_glass_recon_instances(
    color_bgr: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: Any,
    map_from_camera: np.ndarray,
    *,
    depth_prior_fn: Callable[[np.ndarray], np.ndarray | None] | None = None,
    depth_scale: float = 1.0,
    max_instances: int = 8,
    prior_is_inverse: bool = True,
    exclude_mask: np.ndarray | None = None,
) -> tuple[GlassInstance2D, ...]:
    """Extract vertical 3D glass plane instances via depth-prior alignment or hole fallback."""
    if max_instances <= 0:
        return ()
    depth_f = _to_meters(depth_m, depth_scale)
    if depth_f is None:
        return ()

    prior_raw: np.ndarray | None = None
    if depth_prior_fn is not None:
        prior_raw = depth_prior_fn(color_bgr)
    if prior_raw is None:
        return extract_rgbd_depth_hole_instances(
            depth_f,
            intrinsics,
            map_from_camera,
            depth_scale=1.0,
            max_instances=max_instances,
        )

    full_h, full_w = depth_f.shape
    intr = _read_intrinsics(intrinsics, full_w, full_h)
    tf = _read_transform(map_from_camera)
    if intr is None or tf is None:
        return ()

    prior_arr = np.asarray(prior_raw, dtype=np.float32)
    if prior_arr.ndim != 2 or prior_arr.size == 0:
        return extract_rgbd_depth_hole_instances(
            depth_f,
            intrinsics,
            map_from_camera,
            depth_scale=1.0,
            max_instances=max_instances,
        )

    stride = _downsample_stride(full_w, full_h)
    d_sub = depth_f[::stride, ::stride]
    sh, sw = d_sub.shape
    p_sub = (
        prior_arr[::stride, ::stride]
        if prior_arr.shape == depth_f.shape
        else _resize_nearest(prior_arr, sh, sw)
    )
    ex_sub: np.ndarray | None = None
    if exclude_mask is not None:
        ex_arr = np.asarray(exclude_mask, dtype=bool)
        if ex_arr.ndim == 2:
            ex_sub = (
                ex_arr[::stride, ::stride]
                if ex_arr.shape == depth_f.shape
                else _resize_nearest(ex_arr.astype(np.uint8), sh, sw).astype(bool)
            )

    aligned = align_depth_local_ransac(
        p_sub, d_sub, prior_is_inverse=prior_is_inverse, exclude_mask=ex_sub
    )
    if aligned is None:
        return extract_rgbd_depth_hole_instances(
            depth_f,
            intrinsics,
            map_from_camera,
            depth_scale=1.0,
            max_instances=max_instances,
        )
    s_star, t_star, inlier_ratio = aligned
    d_aligned = apply_depth_align(p_sub, s_star, t_star, prior_is_inverse=prior_is_inverse)

    finite_raw = np.isfinite(d_sub)
    is_hole = (~finite_raw) | (d_sub <= 0.0)
    pass_margin = np.maximum(_PASS_THROUGH_MARGIN_M, 0.15 * np.where(np.isfinite(d_aligned), d_aligned, 0.0))
    is_pass = finite_raw & (d_sub > 0.0) & ((d_sub - d_aligned) >= pass_margin)
    disc_raw = (
        np.isfinite(d_aligned)
        & (d_aligned >= _MIN_GLASS_DEPTH_M)
        & (d_aligned <= _MAX_GLASS_DEPTH_M)
        & (is_hole | is_pass)
    )
    cross = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=bool)
    disc = ndimage.binary_opening(disc_raw, structure=cross)

    labeled, num_labels = ndimage.label(disc)
    if num_labels <= 0:
        return ()

    min_area = max(12, int(math.ceil(_MIN_RECON_AREA_FRAC * sh * sw)))
    counts = np.bincount(labeled.ravel())[1:]
    order = np.argsort(-counts)
    cam_xy = tf[:2, 3]
    cam_z = float(tf[2, 3])
    bot_start = int(0.65 * sh)
    f_mask = (
        (~disc[bot_start:, :])
        & np.isfinite(d_sub[bot_start:, :])
        & (d_sub[bot_start:, :] > _MIN_RAW_DEPTH_M)
        & (d_sub[bot_start:, :] < _MAX_RAW_DEPTH_M)
    )
    fy_rel, fx_f = np.nonzero(f_mask)
    if fx_f.size >= 16:
        fy_f = fy_rel + bot_start
        floor_pts = _backproject_pts(fx_f, fy_f, d_sub[fy_f, fx_f], stride, intr, tf)
        z_floor = min(float(np.percentile(floor_pts[:, 2], 5.0)), cam_z - 0.10)
    else:
        z_floor = cam_z - 0.50
    out: list[GlassInstance2D] = []

    for idx in order:
        area = int(counts[idx])
        if area < min_area:
            break
        cid = int(idx) + 1
        comp = labeled == cid
        ys, xs = np.nonzero(comp)
        d_comp = d_aligned[ys, xs]
        pts = _backproject_pts(xs, ys, d_comp, stride, intr, tf)
        # Strip glossy floor glare touching the base of glass doors before vertical plane fit.
        above_floor = pts[:, 2] >= (z_floor + 0.14)
        if int(np.count_nonzero(above_floor)) >= 16 and not np.all(above_floor):
            ys = ys[above_floor]
            xs = xs[above_floor]
            d_comp = d_comp[above_floor]
            pts = pts[above_floor]
        dist_thresh = max(0.06, 0.04 * float(np.median(d_comp)))
        fit = _fit_vert_plane(pts, cam_xy, dist_thresh=dist_thresh)
        if fit is None:
            continue
        p0, p1, z_min, z_max, normal, plane_ratio, in_mask = fit
        comp_plane = np.zeros_like(comp)
        comp_plane[ys[in_mask], xs[in_mask]] = True
        if _open_floor_vetoed(d_sub, disc, comp_plane, p0, p1, normal, stride, intr, tf):
            continue

        pys, pxs = np.nonzero(comp_plane)
        p_area = int(pxs.size)
        if p_area < 12:
            continue
        hole_ratio = float(np.count_nonzero(is_hole & comp_plane)) / float(p_area)
        pass_ratio = float(np.count_nonzero(is_pass & comp_plane)) / float(p_area)
        # Filter narrow RealSense stereo left/right border dead-zones on solid side walls.
        comp_w = int(pxs.max()) - int(pxs.min()) + 1
        if (
            (int(pxs.min()) <= 1 or int(pxs.max()) >= sw - 2)
            and pass_ratio < 0.15
            and comp_w < 0.15 * sw
        ):
            continue
        conf = min(0.95, max(0.55, 0.5 * inlier_ratio + 0.5 * plane_ratio))
        mask_w, mask_h, mask_rle = encode_mask_rle(comp_plane)
        bbox = (
            float(pxs.min() * stride),
            float(pys.min() * stride),
            float(min(full_w, (pxs.max() + 1) * stride)),
            float(min(full_h, (pys.max() + 1) * stride)),
        )
        out.append(
            GlassInstance2D(
                instance_id=len(out) + 1,
                label="glass_wall",
                confidence=conf,
                bbox=bbox,
                mask_w=mask_w,
                mask_h=mask_h,
                mask_rle=mask_rle,
                plane_3d=_plane_3d_dict(
                    p0,
                    p1,
                    z_min,
                    z_max,
                    normal,
                    hole_ratio,
                    pass_ratio,
                    "glass_recon",
                ),
            )
        )
        if len(out) >= max_instances:
            break
    return tuple(out)


def fit_masked_glass_planes_3d(
    instances: tuple[GlassInstance2D, ...],
    depth_m: np.ndarray,
    intrinsics: Any,
    map_from_camera: np.ndarray,
    *,
    depth_scale: float = 1.0,
) -> tuple[GlassInstance2D, ...]:
    """Fit vertical 3D glass planes from solid frame rings surrounding 2D glass masks."""
    if not instances or all(ins.plane_3d is not None for ins in instances):
        return instances
    depth_f = _to_meters(depth_m, depth_scale)
    if depth_f is None:
        return instances
    full_h, full_w = depth_f.shape
    intr = _read_intrinsics(intrinsics, full_w, full_h)
    tf = _read_transform(map_from_camera)
    if intr is None or tf is None:
        return instances

    stride = _downsample_stride(full_w, full_h)
    d_sub = depth_f[::stride, ::stride]
    sh, sw = d_sub.shape
    fx, fy, cx, cy, sx, sy = intr
    cam_pos = tf[:3, 3]
    cam_xy = cam_pos[:2]
    cam_z = float(cam_pos[2])

    decoded: list[np.ndarray | None] = []
    union_mask = np.zeros((sh, sw), dtype=bool)
    for ins in instances:
        if ins.mask_w >= 3 and ins.mask_h >= 3 and ins.mask_rle:
            m = _decode_mask_rle(ins.mask_w, ins.mask_h, ins.mask_rle)
            if m.shape != (sh, sw):
                m = _resize_nearest(m.astype(np.uint8), sh, sw) > 0
            decoded.append(m)
            union_mask |= m
        else:
            decoded.append(None)

    if not np.any(union_mask):
        return instances

    bot_start = int(0.65 * sh)
    f_mask = (
        (~union_mask[bot_start:, :])
        & np.isfinite(d_sub[bot_start:, :])
        & (d_sub[bot_start:, :] > _MIN_RAW_DEPTH_M)
        & (d_sub[bot_start:, :] < _MAX_RAW_DEPTH_M)
    )
    fy_rel, fx_f = np.nonzero(f_mask)
    if fx_f.size >= 16:
        fy_f = fy_rel + bot_start
        floor_pts = _backproject_pts(fx_f, fy_f, d_sub[fy_f, fx_f], stride, intr, tf)
        z_floor = min(float(np.percentile(floor_pts[:, 2], 5.0)), cam_z - 0.10)
    else:
        z_floor = cam_z - 0.50

    out: list[GlassInstance2D] = []
    for ins, comp in zip(instances, decoded):
        if ins.plane_3d is not None or comp is None or int(np.count_nonzero(comp)) < 12:
            out.append(ins)
            continue

        outer = ndimage.binary_dilation(comp, iterations=4)
        inner = ndimage.binary_dilation(comp, iterations=1)
        ring = outer & (~inner) & (~union_mask)
        ring_valid = ring & np.isfinite(d_sub) & (d_sub >= 0.35) & (d_sub <= 5.5)
        ry, rx = np.nonzero(ring_valid)
        if rx.size < 16:
            out.append(ins)
            continue
        d_ring = d_sub[ry, rx]
        p35 = float(np.percentile(d_ring, 35.0))
        keep_d = d_ring <= (p35 + 0.80)
        ry, rx, d_keep = ry[keep_d], rx[keep_d], d_ring[keep_d]
        if rx.size < 12:
            out.append(ins)
            continue

        pts = _backproject_pts(rx, ry, d_keep, stride, intr, tf)
        above_floor = pts[:, 2] >= (z_floor + 0.15)
        pts = pts[above_floor]
        d_keep = d_keep[above_floor]
        if pts.shape[0] < 12:
            out.append(ins)
            continue

        dist_thresh = max(0.06, 0.04 * float(np.median(d_keep)))
        fit = _fit_vert_plane(pts, cam_xy, dist_thresh=dist_thresh)
        if fit is None:
            out.append(ins)
            continue
        p0_r, p1_r, zm_r, zx_r, normal, _plane_ratio, _in_mask = fit

        # Verify interior mask pixels show IR dropout or pass-through beyond fitted frame plane.
        iy, ix = np.nonzero(comp)
        u_in = ix.astype(np.float64) * (stride * sx)
        v_in = iy.astype(np.float64) * (stride * sy)
        rays_cam = np.column_stack(((u_in - cx) / fx, (v_in - cy) / fy, np.ones_like(u_in)))
        rays_w = (tf[:3, :3] @ rays_cam.T).T
        mid3 = np.array([0.5 * (p0_r[0] + p1_r[0]), 0.5 * (p0_r[1] + p1_r[1]), 0.5 * (zm_r + zx_r)])
        n3 = np.array([normal[0], normal[1], 0.0], dtype=np.float64)
        denom = rays_w @ n3
        front_hit = denom < -1e-3
        if int(np.count_nonzero(front_hit)) < 12:
            out.append(ins)
            continue
        rhs = -float(np.dot(cam_pos - mid3, n3))
        t_hit = np.zeros(rays_w.shape[0], dtype=np.float64)
        t_hit[front_hit] = rhs / denom[front_hit]
        ok_hit = front_hit & (t_hit >= _MIN_GLASS_DEPTH_M) & (t_hit <= 5.5)
        if int(np.count_nonzero(ok_hit)) < 12:
            out.append(ins)
            continue

        d_exp = t_hit[ok_hit]
        d_in = d_sub[iy[ok_hit], ix[ok_hit]].astype(np.float64)
        fin_in = np.isfinite(d_in)
        is_hole = (~fin_in) | (d_in <= 0.0)
        pass_margin = np.maximum(0.30, 0.12 * d_exp)
        is_pass = fin_in & (d_in > 0.0) & (d_in > d_exp + pass_margin)
        is_on = fin_in & (d_in > 0.0) & (np.abs(d_in - d_exp) <= 0.20)
        n_ok = float(d_exp.size)
        hole_ratio = float(np.count_nonzero(is_hole)) / n_ok
        pass_ratio = float(np.count_nonzero(is_pass)) / n_ok
        on_ratio = float(np.count_nonzero(is_on)) / n_ok
        if (hole_ratio + pass_ratio) < 0.45 or on_ratio > 0.30:
            out.append(ins)
            continue

        pts_hit = cam_pos[None, :] + t_hit[ok_hit, None] * rays_w[ok_hit]
        tangent = np.array([normal[1], -normal[0]], dtype=np.float64)
        ctr = mid3[:2]
        proj = (pts_hit[:, :2] - ctr) @ tangent
        zv = pts_hit[:, 2]
        if proj.size >= 50:
            s0, s1 = (float(v) for v in np.percentile(proj, (1.0, 99.0)))
            z_min, z_max = (float(v) for v in np.percentile(zv, (1.0, 99.0)))
        else:
            s0, s1 = float(proj.min()), float(proj.max())
            z_min, z_max = float(zv.min()), float(zv.max())
        p0 = ctr + s0 * tangent
        p1 = ctr + s1 * tangent
        span = float(np.linalg.norm(p1 - p0))
        if not (0.35 <= span <= 6.5) or (z_max - z_min) < _MIN_WALL_HEIGHT_M:
            out.append(ins)
            continue
        if _open_floor_vetoed(d_sub, union_mask, comp, p0, p1, normal, stride, intr, tf):
            out.append(ins)
            continue

        out.append(
            GlassInstance2D(
                instance_id=ins.instance_id,
                label=ins.label,
                confidence=ins.confidence,
                bbox=ins.bbox,
                mask_w=ins.mask_w,
                mask_h=ins.mask_h,
                mask_rle=ins.mask_rle,
                plane_3d=_plane_3d_dict(
                    p0, p1, z_min, z_max, normal, hole_ratio, pass_ratio, "mask_frame_ring"
                ),
            )
        )
    return tuple(out)


def _bbox_area(b: tuple[float, float, float, float]) -> float:
    return max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])


def _merge_mask_and_recon(
    mask_obs: tuple[GlassInstance2D, ...],
    recon_obs: tuple[GlassInstance2D, ...],
    max_instances: int,
) -> tuple[GlassInstance2D, ...]:
    if not mask_obs:
        return recon_obs[:max_instances]
    if not recon_obs:
        return mask_obs[:max_instances]
    merged: list[GlassInstance2D] = list(recon_obs)
    for m_ins in mask_obs:
        dup_idx = next(
            (i for i, r_ins in enumerate(merged) if _bbox_iou(m_ins.bbox, r_ins.bbox) >= 0.40),
            None,
        )
        if dup_idx is None:
            merged.append(m_ins)
        elif m_ins.plane_3d is not None and (
            merged[dup_idx].plane_3d is None
            or _bbox_area(m_ins.bbox) >= _bbox_area(merged[dup_idx].bbox)
        ):
            merged[dup_idx] = m_ins
    renumbered = [
        GlassInstance2D(
            instance_id=idx,
            label=ins.label,
            confidence=ins.confidence,
            bbox=ins.bbox,
            mask_w=ins.mask_w,
            mask_h=ins.mask_h,
            mask_rle=ins.mask_rle,
            plane_3d=ins.plane_3d,
        )
        for idx, ins in enumerate(merged[:max_instances], start=1)
    ]
    return tuple(renumbered)


class GlassReconExtractor:
    """Reusable glass extractor wrapping optional rate-limited ONNX depth/mask models."""

    def __init__(
        self,
        *,
        depth_prior: Callable[[np.ndarray], np.ndarray | None] | None = None,
        mask_segmenter: OnnxGlassMaskSegmenter | None = None,
        max_instances: int = 8,
        prior_is_inverse: bool = True,
        min_prior_interval_s: float | None = None,
        use_depth_prior: bool | None = None,
    ) -> None:
        self._explicit_depth_prior = depth_prior is not None
        self._depth_prior = depth_prior if depth_prior is not None else OnnxDepthPrior()
        self._mask_segmenter = (
            mask_segmenter if mask_segmenter is not None else OnnxGlassMaskSegmenter()
        )
        if use_depth_prior is None:
            env_dp = os.getenv("LINGTU_GLASS_USE_DEPTH_PRIOR", "").strip().lower()
            self._use_depth_prior_with_mask = self._explicit_depth_prior or env_dp in (
                "1",
                "true",
                "yes",
                "on",
            )
        else:
            self._use_depth_prior_with_mask = bool(use_depth_prior)
        self._max_instances = int(max_instances)
        self._prior_is_inverse = bool(prior_is_inverse)
        if min_prior_interval_s is None:
            raw = os.getenv("LINGTU_GLASS_RECON_MIN_INTERVAL_S", "0.25").strip()
            try:
                val = float(raw) if raw else 0.25
            except ValueError:
                val = 0.25
            self._min_interval_s = 0.0 if depth_prior is not None else max(0.0, val)
        else:
            self._min_interval_s = max(0.0, float(min_prior_interval_s))
        self._last_prior_s = float("-inf")
        self.last_was_throttled = False

    @property
    def has_depth_prior(self) -> bool:
        avail = getattr(self._depth_prior, "available", None)
        return True if avail is None else bool(avail)

    @property
    def has_mask_model(self) -> bool:
        return bool(getattr(self._mask_segmenter, "available", False))

    def start_warmup(self) -> None:
        """Warm up configured ONNX/TRT models asynchronously without blocking frame 1."""
        for model in (self._depth_prior, self._mask_segmenter):
            fn = getattr(model, "start_warmup", None)
            if callable(fn):
                fn()

    def is_throttled(self) -> bool:
        if self._min_interval_s <= 0.0:
            return False
        if not (self.has_depth_prior or self.has_mask_model):
            return False
        return (time.monotonic() - self._last_prior_s) < self._min_interval_s

    def extract(
        self,
        color_bgr: np.ndarray,
        depth_m: np.ndarray,
        intrinsics: Any,
        map_from_camera: np.ndarray,
        *,
        depth_scale: float = 1.0,
    ) -> tuple[GlassInstance2D, ...]:
        self.last_was_throttled = False
        if self.is_throttled():
            # Never re-stamp stale cached masks/planes with a newer frame pose.
            self.last_was_throttled = True
            return ()

        # While background TRT warmup is still building engines, skip blocking inference.
        depth_warming = bool(getattr(self._depth_prior, "warming_up", False))
        mask_warming = bool(getattr(self._mask_segmenter, "warming_up", False))
        if depth_warming or mask_warming:
            self.last_was_throttled = True
            return ()

        ran_model = self.has_depth_prior or self.has_mask_model
        try:
            mask_obs: tuple[GlassInstance2D, ...] = ()
            exclude_mask: np.ndarray | None = None
            if self.has_mask_model and color_bgr.size > 0:
                mask_obs, exclude_mask = self._mask_segmenter.segment(
                    color_bgr, max_instances=self._max_instances
                )
                if mask_obs:
                    mask_obs = fit_masked_glass_planes_3d(
                        mask_obs,
                        depth_m,
                        intrinsics,
                        map_from_camera,
                        depth_scale=depth_scale,
                    )
            run_depth_prior = (not self.has_mask_model) or self._use_depth_prior_with_mask
            if run_depth_prior:
                recon_obs = extract_glass_recon_instances(
                    color_bgr,
                    depth_m,
                    intrinsics,
                    map_from_camera,
                    depth_prior_fn=self._depth_prior,
                    depth_scale=depth_scale,
                    max_instances=self._max_instances,
                    prior_is_inverse=self._prior_is_inverse,
                    exclude_mask=exclude_mask,
                )
            else:
                recon_obs = ()
            return _merge_mask_and_recon(mask_obs, recon_obs, self._max_instances)
        finally:
            if ran_model:
                # Stamp completion time so slow CPU fallback still respects cooldown.
                self._last_prior_s = time.monotonic()

    def close(self) -> None:
        close_fn = getattr(self._depth_prior, "close", None)
        if callable(close_fn):
            close_fn()
        mask_close = getattr(self._mask_segmenter, "close", None)
        if callable(mask_close):
            mask_close()
