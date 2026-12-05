"""
BPU YOLO detector adapter for D-Robotics Nash BPU.

This module loads HBM models through HB_HBMRuntime and exposes a DetectorBase
implementation for COCO-class detection and optional segmentation masks.

Supported model families:
  - YOLO v8n/11n/11s/12n/12s detection models
  - YOLO 11s segmentation models
  - YOLOE end-to-end segmentation format
  - YOLOE prompt-free 4585-class segmentation models
  - COCO/custom-vocabulary prompt filtering through text_prompt
"""

import logging
import math
import os

import numpy as np

from .detector_base import Detection2D, DetectorBase


def _require_cv2():
    """Lazy cv2 import; raises ImportError with a clear message at runtime.

    Kept out of module top-level so the module can be imported (and its
    classes patched) in environments without opencv-python installed,
    e.g. unit test CI that mocks BPUDetector entirely.
    """
    import cv2

    return cv2


logger = logging.getLogger(__name__)

# COCO 80 class names used by Ultralytics-compatible YOLO models.
COCO_NAMES = [
    "person",
    "bicycle",
    "car",
    "motorcycle",
    "airplane",
    "bus",
    "train",
    "truck",
    "boat",
    "traffic light",
    "fire hydrant",
    "stop sign",
    "parking meter",
    "bench",
    "bird",
    "cat",
    "dog",
    "horse",
    "sheep",
    "cow",
    "elephant",
    "bear",
    "zebra",
    "giraffe",
    "backpack",
    "umbrella",
    "handbag",
    "tie",
    "suitcase",
    "frisbee",
    "skis",
    "snowboard",
    "sports ball",
    "kite",
    "baseball bat",
    "baseball glove",
    "skateboard",
    "surfboard",
    "tennis racket",
    "bottle",
    "wine glass",
    "cup",
    "fork",
    "knife",
    "spoon",
    "bowl",
    "banana",
    "apple",
    "sandwich",
    "orange",
    "broccoli",
    "carrot",
    "hot dog",
    "pizza",
    "donut",
    "cake",
    "chair",
    "couch",
    "potted plant",
    "bed",
    "dining table",
    "toilet",
    "tv",
    "laptop",
    "mouse",
    "remote",
    "keyboard",
    "cell phone",
    "microwave",
    "oven",
    "toaster",
    "sink",
    "refrigerator",
    "book",
    "clock",
    "vase",
    "scissors",
    "teddy bear",
    "hair drier",
    "toothbrush",
]

# COCO class-name to class-id lookup.
_COCO_NAME_TO_ID = {name: i for i, name in enumerate(COCO_NAMES)}

# Small prompt synonym groups mapped to COCO labels.
_SYNONYM_GROUPS = [
    {"person", "people", "human", "pedestrian"},
    {"desk", "table", "dining table"},
    {"sofa", "couch"},
    {"monitor", "screen", "tv", "television"},
    {"plant", "potted plant", "flower"},
    {"phone", "cell phone", "mobile"},
    {"fridge", "refrigerator"},
    {"motorbike", "motorcycle"},
    {"aeroplane", "airplane"},
    {"bin", "trash can", "recycling bin"},
    {"bus", "truck"},  # Useful for ambiguous vehicle prompts.
]
# Expanded synonym lookup.
_SYNONYM_EXPAND: dict = {}
for _group in _SYNONYM_GROUPS:
    for _word in _group:
        _SYNONYM_EXPAND[_word] = _group

# Direct aliases to canonical COCO labels.
_SYNONYMS = {
    "desk": "dining table",
    "table": "dining table",
    "sofa": "couch",
    "monitor": "tv",
    "screen": "tv",
    "plant": "potted plant",
    "flower": "potted plant",
    "phone": "cell phone",
    "mobile": "cell phone",
    "fridge": "refrigerator",
    "bin": "trash can",  # Not a COCO class; mapped to trash can wording.
    "motorbike": "motorcycle",
    "aeroplane": "airplane",
    "couch": "couch",
    "television": "tv",
    "laptop computer": "laptop",
}


def _compute_iou_one_to_many(box: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    ix1 = np.maximum(box[0], boxes[:, 0])
    iy1 = np.maximum(box[1], boxes[:, 1])
    ix2 = np.minimum(box[2], boxes[:, 2])
    iy2 = np.minimum(box[3], boxes[:, 3])
    inter = np.maximum(ix2 - ix1, 0) * np.maximum(iy2 - iy1, 0)
    a1 = (box[2] - box[0]) * (box[3] - box[1])
    a2 = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    return inter / np.maximum(a1 + a2 - inter, 1e-6)


def _nms_by_class(
    boxes: np.ndarray,
    scores: np.ndarray,
    classes: np.ndarray,
    iou_thr: float,
) -> list[int]:
    """Run greedy class-aware NMS on xyxy boxes and return kept indices."""
    if (
        boxes is None
        or scores is None
        or classes is None
        or boxes.ndim != 2
        or boxes.shape[1] < 4
        or scores.ndim != 1
        or classes.ndim != 1
    ):
        return []
    n = min(len(boxes), len(scores), len(classes))
    if n == 0:
        return []
    b_all = np.asarray(boxes[:n, :4], dtype=np.float32)
    s_all = np.asarray(scores[:n], dtype=np.float32)
    c_all = np.asarray(classes[:n], dtype=np.int64)
    if not (np.isfinite(b_all).all() and np.isfinite(s_all).all()):
        return []

    keep: list[int] = []
    for cid in np.unique(c_all):
        idx = np.flatnonzero(c_all == cid)
        if len(idx) == 0:
            continue
        b = b_all[idx]
        s = s_all[idx]
        order = np.argsort(-s, kind="mergesort")
        picked: list[int] = []
        while len(order) > 0:
            i = int(order[0])
            picked.append(int(idx[i]))
            if len(order) == 1:
                break
            rest = order[1:]
            ious = _compute_iou_one_to_many(b[i], b[rest])
            order = rest[ious < iou_thr]
        keep.extend(picked)
    return keep


def _decode_yoloe_detections(
    det_out: np.ndarray,
    allowed: set[int],
    scale: float,
    pad_x: int,
    pad_y: int,
    h0: int,
    w0: int,
    threshold: float,
    min_box_size_px: int,
    max_detections: int,
    proto_h: int,
    proto_w: int,
) -> tuple[
    list[tuple[float, int, int, float, float, float, float]],
    list[tuple[int, int, int, int] | None],
    tuple[int, int, int, int],
]:
    """Decode YOLOE [N, >=6] rows into ranked candidates and optional proto crop bounds."""
    if (
        det_out is None
        or det_out.ndim != 2
        or det_out.shape[1] < 6
        or h0 <= 0
        or w0 <= 0
        or not (math.isfinite(scale) and scale > 0.0)
    ):
        return [], [], (0, 0, 0, 0)

    h0_f = float(h0)
    w0_f = float(w0)
    pad_x_f = float(pad_x)
    pad_y_f = float(pad_y)
    min_sz = float(min_box_size_px)
    has_allowed = len(allowed) > 0
    candidates: list[tuple[float, int, int, float, float, float, float]] = []

    for i in range(det_out.shape[0]):
        row = det_out[i]
        score = float(row[4])
        if not (score >= threshold):
            continue
        r0 = float(row[0])
        r1 = float(row[1])
        r2 = float(row[2])
        r3 = float(row[3])
        r5 = float(row[5])
        if not (
            math.isfinite(r0)
            and math.isfinite(r1)
            and math.isfinite(r2)
            and math.isfinite(r3)
            and math.isfinite(score)
            and math.isfinite(r5)
            and abs(r5) <= 1e9
        ):
            continue

        cid = int(r5)
        x1 = max(0.0, min((r0 - pad_x_f) / scale, w0_f))
        y1 = max(0.0, min((r1 - pad_y_f) / scale, h0_f))
        x2 = max(0.0, min((r2 - pad_x_f) / scale, w0_f))
        y2 = max(0.0, min((r3 - pad_y_f) / scale, h0_f))

        if (x2 - x1) < min_sz or (y2 - y1) < min_sz:
            continue
        if has_allowed and cid not in allowed:
            continue
        candidates.append((score, i, cid, x1, y1, x2, y2))

    if not candidates:
        return [], [], (0, 0, 0, 0)

    candidates.sort(key=lambda item: item[0], reverse=True)
    if max_detections > 0:
        candidates = candidates[:max_detections]

    proto_bounds: list[tuple[int, int, int, int] | None] = [None] * len(candidates)
    if proto_h <= 0 or proto_w <= 0:
        return candidates, proto_bounds, (0, 0, 0, 0)

    pw_f = float(proto_w)
    ph_f = float(proto_h)
    min_x, min_y, max_x, max_y = proto_w, proto_h, 0, 0
    for idx, (_, _, _, x1, y1, x2, y2) in enumerate(candidates):
        fx1 = (x1 * scale + pad_x_f) * 0.25
        fy1 = (y1 * scale + pad_y_f) * 0.25
        fx2 = (x2 * scale + pad_x_f) * 0.25
        fy2 = (y2 * scale + pad_y_f) * 0.25
        if not (math.isfinite(fx1) and math.isfinite(fy1) and math.isfinite(fx2) and math.isfinite(fy2)):
            continue
        bx1 = 0 if fx1 <= 0.0 else (proto_w if fx1 >= pw_f else int(fx1))
        by1 = 0 if fy1 <= 0.0 else (proto_h if fy1 >= ph_f else int(fy1))
        bx2 = 0 if fx2 <= -1.0 else (proto_w if fx2 >= pw_f else min(proto_w, int(fx2) + 1))
        by2 = 0 if fy2 <= -1.0 else (proto_h if fy2 >= ph_f else min(proto_h, int(fy2) + 1))
        if bx2 > bx1 and by2 > by1:
            proto_bounds[idx] = (bx1, by1, bx2, by2)
            if bx1 < min_x:
                min_x = bx1
            if by1 < min_y:
                min_y = by1
            if bx2 > max_x:
                max_x = bx2
            if by2 > max_y:
                max_y = by2

    if max_x > min_x and max_y > min_y:
        return candidates, proto_bounds, (min_x, min_y, max_x, max_y)
    return candidates, proto_bounds, (0, 0, 0, 0)


def _decode_dfl_heads(
    heads: list[tuple[int, np.ndarray, np.ndarray, np.ndarray | None, np.ndarray | None]],
    scale: float,
    pad_x: int,
    pad_y: int,
    orig_h: int,
    orig_w: int,
    threshold: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None]:
    """Pure-Python 3-stride DFL softmax + box decode fallback."""
    thr = float(threshold)
    if not (thr < 1.0) or not (math.isfinite(scale) and scale > 0.0):
        return (
            np.empty((0, 4), dtype=np.float32),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.int64),
            None,
        )
    if thr <= 1e-37:
        logit_thr = -np.inf
    else:
        thr_safe = min(thr, 1.0 - 1e-6)
        logit_thr = float(np.log(thr_safe / (1.0 - thr_safe)) - 1e-4)

    dfl_weights = np.arange(16, dtype=np.float32)
    all_boxes: list[np.ndarray] = []
    all_scores: list[np.ndarray] = []
    all_classes: list[np.ndarray] = []
    all_mask_coeffs: list[np.ndarray] = []

    for stride, cls_logits, bbox_raw, bbox_scale, mask_arr in heads:
        max_logits = cls_logits.max(axis=-1)
        mask = max_logits > logit_thr
        if not mask.any():
            continue

        ys, xs = np.where(mask)
        valid_logits = cls_logits[ys, xs].astype(np.float32)
        valid_cls = 1.0 / (1.0 + np.exp(-valid_logits))
        valid_max = valid_cls.max(axis=-1)
        exact = valid_max > threshold
        if not exact.any():
            continue
        if not exact.all():
            ys = ys[exact]
            xs = xs[exact]
            valid_cls = valid_cls[exact]
            valid_max = valid_max[exact]

        valid_bbox = bbox_raw[ys, xs]
        valid_cids = valid_cls.argmax(axis=-1).astype(np.int64, copy=False)

        valid_mc = mask_arr[ys, xs] if mask_arr is not None else None

        if bbox_scale is not None:
            bbox_f = valid_bbox.astype(np.float32) * bbox_scale
        else:
            bbox_f = valid_bbox.astype(np.float32)
        bbox_f = bbox_f.reshape(-1, 4, 16)
        bbox_exp = np.exp(bbox_f - bbox_f.max(axis=-1, keepdims=True))
        bbox_sm = bbox_exp / bbox_exp.sum(axis=-1, keepdims=True)
        dist = (bbox_sm * dfl_weights).sum(axis=-1)

        cx = (xs.astype(np.float32) + 0.5) * stride
        cy = (ys.astype(np.float32) + 0.5) * stride

        x1 = np.clip((cx - dist[:, 0] * stride - pad_x) / scale, 0, orig_w).astype(np.float32)
        y1 = np.clip((cy - dist[:, 1] * stride - pad_y) / scale, 0, orig_h).astype(np.float32)
        x2 = np.clip((cx + dist[:, 2] * stride - pad_x) / scale, 0, orig_w).astype(np.float32)
        y2 = np.clip((cy + dist[:, 3] * stride - pad_y) / scale, 0, orig_h).astype(np.float32)

        all_boxes.append(np.stack([x1, y1, x2, y2], axis=-1))
        all_scores.append(valid_max.astype(np.float32, copy=False))
        all_classes.append(valid_cids)
        if valid_mc is not None:
            all_mask_coeffs.append(valid_mc.astype(np.float32, copy=False))

    if not all_boxes:
        return (
            np.empty((0, 4), dtype=np.float32),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.int64),
            None,
        )

    return (
        np.concatenate(all_boxes),
        np.concatenate(all_scores),
        np.concatenate(all_classes),
        np.concatenate(all_mask_coeffs) if all_mask_coeffs else None,
    )


def _decode_proto_masks(
    proto: np.ndarray,
    coeffs: np.ndarray,
    boxes: np.ndarray,
    scale: float,
    pad_x: int,
    pad_y: int,
    is_chw: bool | None = None,
) -> list[np.ndarray | None]:
    """Pure-Python prototype mask crop matmul + clip([-50, 50]) + sigmoid fallback."""
    boxes_arr = np.asarray(boxes, dtype=np.float64)
    coeffs_arr = np.asarray(coeffs, dtype=np.float32)
    proto_arr = np.asarray(proto, dtype=np.float32)
    if boxes_arr.ndim != 2 or coeffs_arr.ndim != 2 or proto_arr.ndim != 3 or boxes_arr.shape[1] < 4:
        return [None] * (boxes_arr.shape[0] if boxes_arr.ndim >= 1 else 0)
    k = min(boxes_arr.shape[0], coeffs_arr.shape[0])
    if k == 0:
        return []
    c_ch = coeffs_arr.shape[1]
    chw = (proto_arr.shape[0] == c_ch and proto_arr.shape[2] != c_ch) if is_chw is None else bool(is_chw)
    if chw:
        p_ch, ph, pw = proto_arr.shape
    else:
        ph, pw, p_ch = proto_arr.shape
    if p_ch != c_ch or not (math.isfinite(scale) and scale > 0.0):
        return [None] * k

    proto_bounds: list[tuple[int, int, int, int] | None] = [None] * k
    min_x, min_y, max_x, max_y = pw, ph, 0, 0
    for idx in range(k):
        box = boxes_arr[idx]
        fx1 = (box[0] * scale + pad_x) * 0.25
        fy1 = (box[1] * scale + pad_y) * 0.25
        fx2 = (box[2] * scale + pad_x) * 0.25
        fy2 = (box[3] * scale + pad_y) * 0.25
        if not (math.isfinite(fx1) and math.isfinite(fy1) and math.isfinite(fx2) and math.isfinite(fy2)):
            continue
        bx1 = 0 if fx1 <= 0.0 else (pw if fx1 >= pw else int(fx1))
        by1 = 0 if fy1 <= 0.0 else (ph if fy1 >= ph else int(fy1))
        bx2 = 0 if fx2 <= -1.0 else (pw if fx2 >= pw else min(pw, int(fx2) + 1))
        by2 = 0 if fy2 <= -1.0 else (ph if fy2 >= ph else min(ph, int(fy2) + 1))
        if bx2 > bx1 and by2 > by1:
            proto_bounds[idx] = (bx1, by1, bx2, by2)
            min_x = min(min_x, bx1)
            min_y = min(min_y, by1)
            max_x = max(max_x, bx2)
            max_y = max(max_y, by2)

    if max_x <= min_x or max_y <= min_y:
        return [None] * k

    if chw:
        proto_sub = np.ascontiguousarray(
            np.transpose(proto_arr[:, min_y:max_y, min_x:max_x], (1, 2, 0))
        )
    else:
        proto_sub = proto_arr[min_y:max_y, min_x:max_x]

    out: list[np.ndarray | None] = [None] * k
    for idx in range(k):
        bounds = proto_bounds[idx]
        if bounds is None:
            continue
        bx1, by1, bx2, by2 = bounds
        crop_raw = (
            proto_sub[by1 - min_y : by2 - min_y, bx1 - min_x : bx2 - min_x]
            @ coeffs_arr[idx]
        )
        np.clip(crop_raw, -50.0, 50.0, out=crop_raw)
        out[idx] = (1.0 / (1.0 + np.exp(-crop_raw))).astype(np.float32, copy=False)
    return out


def _py_letterbox_resize(
    image: np.ndarray,
    target_size: int,
    pad_value: int = 114,
) -> tuple[np.ndarray, float, int, int]:
    """Pure-Python/OpenCV reference for bilinear letterbox resize."""
    cv2 = _require_cv2()
    arr = np.asarray(image, dtype=np.uint8)
    h0, w0 = arr.shape[:2]
    sz = int(target_size)
    scale = min(sz / h0, sz / w0)
    nh, nw = max(1, min(sz, int(h0 * scale))), max(1, min(sz, int(w0 * scale)))
    pad_x, pad_y = (sz - nw) // 2, (sz - nh) // 2
    out_shape = (sz, sz) if arr.ndim == 2 else (sz, sz, arr.shape[2])
    canvas = np.full(out_shape, int(pad_value), dtype=np.uint8)
    resized = arr if (nw == w0 and nh == h0) else cv2.resize(arr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized
    return canvas, scale, pad_x, pad_y


def _py_letterbox_nv12(
    nv12_arr: np.ndarray,
    h0: int,
    w0: int,
    target_size: int,
    pad_y_val: int = 114,
    pad_uv_val: int = 128,
) -> tuple[np.ndarray, np.ndarray, float, int, int]:
    """Pure-Python/OpenCV reference for packed NV12 letterbox resize."""
    sz = int(target_size)
    half = sz // 2
    scale = min(sz / h0, sz / w0)
    nw = max(2, int(w0 * scale) & ~1)
    nh = max(2, int(h0 * scale) & ~1)
    pad_x = ((sz - nw) // 2) & ~1
    pad_y = ((sz - nh) // 2) & ~1

    y_buf = np.full((1, sz, sz, 1), int(pad_y_val), dtype=np.uint8)
    uv_buf = np.full((1, half, half, 2), int(pad_uv_val), dtype=np.uint8)

    y_src = nv12_arr[:h0, :w0]
    uv_src = nv12_arr[h0 : h0 + h0 // 2, :w0].reshape(h0 // 2, w0 // 2, 2)
    if nw == w0 and nh == h0:
        y_buf[0, pad_y : pad_y + nh, pad_x : pad_x + nw, 0] = y_src
        uv_buf[
            0,
            pad_y // 2 : pad_y // 2 + nh // 2,
            pad_x // 2 : pad_x // 2 + nw // 2,
            :,
        ] = uv_src
    else:
        cv2 = _require_cv2()
        cv2.resize(
            y_src,
            (nw, nh),
            dst=y_buf[0, pad_y : pad_y + nh, pad_x : pad_x + nw, 0],
            interpolation=cv2.INTER_LINEAR,
        )
        cv2.resize(
            uv_src,
            (nw // 2, nh // 2),
            dst=uv_buf[
                0,
                pad_y // 2 : pad_y // 2 + nh // 2,
                pad_x // 2 : pad_x // 2 + nw // 2,
                :,
            ],
            interpolation=cv2.INTER_LINEAR,
        )
    return y_buf, uv_buf, scale, pad_x, pad_y


def _py_letterbox_bgr_to_nv12(
    bgr: np.ndarray,
    target_size: int,
    pad_value: int = 114,
) -> tuple[np.ndarray, np.ndarray, float, int, int]:
    """Pure-Python/OpenCV reference for BGR letterbox + BT.601 I420->NV12."""
    cv2 = _require_cv2()
    sz = int(target_size)
    canvas, scale, pad_x, pad_y = _py_letterbox_resize(bgr, sz, pad_value)
    yuv = cv2.cvtColor(canvas, cv2.COLOR_BGR2YUV_I420)
    y_plane = np.ascontiguousarray(yuv[:sz, :].reshape(1, sz, sz, 1))
    half = sz // 2
    u = yuv[sz : sz + sz // 4, :].reshape(half, half)
    v = yuv[sz + sz // 4 :, :].reshape(half, half)
    uv_buf = np.empty((1, half, half, 2), dtype=np.uint8)
    uv_buf[0, :, :, 0] = u
    uv_buf[0, :, :, 1] = v
    return y_plane, uv_buf, scale, pad_x, pad_y


class BPUDetector(DetectorBase):
    """D-Robotics Nash BPU YOLO detector adapter.
    Supports COCO-class detection, optional segmentation masks, and prompt to
    class-id filtering for the perception pipeline.
    """

    _MODEL_DIR = os.environ.get("LINGTU_MODEL_DIR", "/var/lib/lingtu/models")
    MODEL_CANDIDATES = [
        os.path.join(_MODEL_DIR, "yoloe26s_seg_nav125_nashe_640x640_nv12.hbm"),
        "/opt/hobot/model/s100/basic/yoloe_11s_seg_pf_nashe_640x640_nv12.hbm",
        os.path.join(_MODEL_DIR, "yolo11s_seg_nashe_640x640_nv12.hbm"),
        os.path.join(_MODEL_DIR, "yolo12s_detect_nashe_640x640_nv12.hbm"),
        os.path.join(_MODEL_DIR, "yolo12n_detect_nashe_640x640_nv12.hbm"),
        os.path.join(_MODEL_DIR, "yolo11s_detect_nashe_640x640_nv12.hbm"),
        os.path.join(_MODEL_DIR, "yolo11n_detect_nashe_640x640_nv12.hbm"),
        os.path.join(_MODEL_DIR, "yolov8n_detect_nashe_640x640_nv12.hbm"),
    ]
    INPUT_SIZE = 640
    STRIDES = [8, 16, 32]
    SYSTEM_YOLOE_VOCAB = "/app/res/labels/coco_extended.names"

    def __init__(
        self,
        confidence: float = 0.25,
        iou_threshold: float = 0.45,
        model_path: str | None = None,
        max_detections: int = 64,
        min_box_size_px: int = 12,
    ):
        self._conf_thr = confidence
        self._iou_thr = iou_threshold
        self._model_path = model_path
        self._max_detections = max(int(max_detections), 0)
        self._min_box_size_px = max(int(min_box_size_px), 1)
        self._rt = None
        self._mname = None
        self._output_map = []
        self._proto_name = None
        self._bbox_scales = {}
        self._dfl_weights = np.arange(16, dtype=np.float32)
        self.has_seg = False
        self._model_name_short = ""
        self._prompt_cache_key = ""
        self._allowed_cids: set = set()
        self._custom_vocab: dict[int, str] | None = None
        self._canvas: np.ndarray | None = None
        self._canvas_roi: tuple[int, int, int, int] | None = None
        self._uv_buf: np.ndarray | None = None
        self._nv12_y: np.ndarray | None = None
        self._nv12_uv: np.ndarray | None = None
        self._nv12_roi: tuple[int, int, int, int] | None = None

    def load_model(self) -> None:
        """Load the BPU .hbm model."""
        import glob as _glob

        from hbm_runtime import HB_HBMRuntime

        path = self._model_path
        if not path:
            for pattern in self.MODEL_CANDIDATES:
                if "*" in pattern:
                    matches = sorted(_glob.glob(pattern))
                    if matches:
                        path = matches[-1]  # Use the last sorted candidate match.
                        break
                elif os.path.exists(pattern):
                    path = pattern
                    break
            if path is None:
                raise FileNotFoundError(f"No BPU YOLO model found. Searched: {self.MODEL_CANDIDATES}")

        self._custom_vocab = self._load_custom_vocab(path, _glob)

        base = os.path.basename(path)
        self._model_name_short = (
            base.replace("_nashe_640x640_nv12.hbm", "").replace("_detect", "").replace("_seg", "-seg")
        )
        self.has_seg = "_seg_" in base

        self._rt = HB_HBMRuntime(path)
        self._mname = self._rt.model_names[0]

        y = np.zeros((1, self.INPUT_SIZE, self.INPUT_SIZE, 1), dtype=np.uint8)
        uv = np.zeros((1, self.INPUT_SIZE // 2, self.INPUT_SIZE // 2, 2), dtype=np.uint8)
        dummy_out = self._rt.run({"images_y": y, "images_uv": uv})[self._mname]

        _candidate_cls_ch = set()
        for _name, arr in dummy_out.items():
            ch = arr.shape[-1]
            if ch not in (64, 32, 1) and ch != self.INPUT_SIZE // 4:
                _candidate_cls_ch.add(ch)
        if self._custom_vocab and len(self._custom_vocab) in _candidate_cls_ch:
            self._num_classes = len(self._custom_vocab)
        elif 80 in _candidate_cls_ch:
            self._num_classes = 80
            if self._custom_vocab:
                print(f"[BPU] WARNING: vocab has {len(self._custom_vocab)} classes but model has 80; using COCO-80")
                self._custom_vocab = None
        elif _candidate_cls_ch:
            self._num_classes = max(_candidate_cls_ch)
        else:
            self._num_classes = 80

        self._is_yoloe = False
        self._yoloe_det_name = None
        self._yoloe_proto_name = None

        for name, arr in dummy_out.items():
            if arr.ndim == 3 and arr.shape[1] <= 300 and arr.shape[2] > 4:
                self._is_yoloe = True
                self._yoloe_det_name = name
                # 38 = 4(bbox) + 1(score) + 1(class) + 32(mask_coeffs)
                self._num_classes = len(self._custom_vocab) if self._custom_vocab else 80
                print(f"[BPU] YOLOE end-to-end format: {name} shape={arr.shape}")

        if self._is_yoloe:
            for name, arr in dummy_out.items():
                if name != self._yoloe_det_name and arr.ndim == 4:
                    self._yoloe_proto_name = name
                    print(f"[BPU] YOLOE proto: {name} shape={arr.shape}")
            self._output_map = []
            self._proto_name = self._yoloe_proto_name
        else:
            cls_outs = {}
            bbox_outs = {}
            mask_outs = {}
            self._proto_name = None
            for name, arr in dummy_out.items():
                gs = arr.shape[1]
                ch = arr.shape[-1]
                if ch == self._num_classes:
                    cls_outs[gs] = name
                elif ch == 64:
                    bbox_outs[gs] = name
                elif ch == 32:
                    if gs == self.INPUT_SIZE // 4:
                        self._proto_name = name
                    else:
                        mask_outs[gs] = name

            self._output_map = []
            for stride in self.STRIDES:
                gs = self.INPUT_SIZE // stride
                mc = mask_outs.get(gs)
                self._output_map.append((cls_outs[gs], bbox_outs[gs], mc))

        self._bbox_scales = {}
        try:
            oq = self._rt.output_quants[self._mname]
            for _, bbox_name, _ in self._output_map:
                qp = oq[bbox_name]
                if len(qp.scale) > 0:
                    self._bbox_scales[bbox_name] = qp.scale.astype(np.float32)
        except Exception:
            pass

        seg_info = f", proto={self._proto_name}" if self._proto_name else ""
        print(f"[BPU] {self._model_name_short} loaded (seg={self.has_seg}{seg_info})")

    def _load_custom_vocab(self, model_path: str, glob_module) -> dict[int, str] | None:
        """Load a model-aligned JSON or newline-delimited vocabulary."""
        import json

        model_stem = model_path.replace(".hbm", "").replace("_nashe_640x640_nv12", "")
        candidates = list(glob_module.glob(model_stem + "*_vocab.json"))
        if "yoloe_11s_seg_pf" in os.path.basename(model_path):
            candidates.append(self.SYSTEM_YOLOE_VOCAB)
        if not candidates:
            model_dir = os.path.dirname(model_path)
            candidates.extend(glob_module.glob(os.path.join(model_dir, "*_vocab.json")))

        for vocab_path in dict.fromkeys(candidates):
            if not os.path.isfile(vocab_path):
                continue
            try:
                if vocab_path.endswith(".json"):
                    with open(vocab_path, encoding="utf-8") as f:
                        raw_names = json.load(f).get("names", {})
                    if isinstance(raw_names, list):
                        vocab = {i: str(name) for i, name in enumerate(raw_names)}
                    else:
                        vocab = {int(key): str(name) for key, name in raw_names.items()}
                else:
                    with open(vocab_path, encoding="utf-8") as f:
                        names = [line.strip() for line in f if line.strip()]
                    vocab = {i: name for i, name in enumerate(names)}
                if vocab:
                    print(f"[BPU] Custom vocabulary loaded: {len(vocab)} classes from {vocab_path}")
                    return vocab
            except (OSError, ValueError, TypeError, AttributeError) as exc:
                logger.warning("Failed to load BPU vocabulary %s: %s", vocab_path, exc)
        return None

    supports_nv12: bool = True

    @property
    def confidence(self) -> float:
        return self._conf_thr

    def detect(
        self, rgb: np.ndarray, text_prompt: str, *, min_confidence: float | None = None,
    ) -> list[Detection2D]:
        """Run BPU inference on an HxWx3 uint8 BGR frame."""
        if self._rt is None:
            raise RuntimeError("Model not loaded. Call load_model() first.")
        h0, w0 = rgb.shape[:2]
        y_plane, uv_plane, scale, pad_x, pad_y = self._preprocess(rgb)
        return self._detect_prepared(
            y_plane, uv_plane, scale, pad_x, pad_y, h0, w0,
            text_prompt, min_confidence=min_confidence,
        )

    def detect_nv12(
        self,
        nv12: np.ndarray,
        text_prompt: str,
        *,
        height: int | None = None,
        width: int | None = None,
        min_confidence: float | None = None,
    ) -> list[Detection2D]:
        """Run BPU inference directly from packed NV12 without BGR roundtrips."""
        if self._rt is None:
            raise RuntimeError("Model not loaded. Call load_model() first.")
        arr = np.asarray(nv12)
        h0 = int(height) if height is not None else (int(arr.shape[0]) * 2) // 3
        w0 = int(width) if width is not None else int(arr.shape[1])
        y_plane, uv_plane, scale, pad_x, pad_y = self._preprocess_nv12(arr, h0, w0)
        return self._detect_prepared(
            y_plane, uv_plane, scale, pad_x, pad_y, h0, w0,
            text_prompt, min_confidence=min_confidence,
        )

    def _detect_prepared(
        self,
        y_plane: np.ndarray,
        uv_plane: np.ndarray,
        scale: float,
        pad_x: int,
        pad_y: int,
        h0: int,
        w0: int,
        text_prompt: str,
        *,
        min_confidence: float | None = None,
    ) -> list[Detection2D]:
        allowed = self._parse_prompt(text_prompt)
        outputs = self._rt.run({"images_y": y_plane, "images_uv": uv_plane})[self._mname]

        threshold = self._conf_thr if min_confidence is None else float(min_confidence)
        if self._is_yoloe:
            return self._detect_yoloe(outputs, allowed, scale, pad_x, pad_y, h0, w0, threshold)

        raw, kept_mc = self._postprocess(outputs, scale, pad_x, pad_y, h0, w0, threshold)
        if not raw:
            return []

        masks_list = self._generate_masks(raw, kept_mc, outputs, scale, pad_x, pad_y)

        results: list[Detection2D] = []
        for i, (box, score, cid) in enumerate(raw):
            cid = int(cid)
            if allowed and cid not in allowed:
                continue
            x1, y1, x2, y2 = box.astype(int).tolist()
            bw, bh = x2 - x1, y2 - y1
            # Keep smaller far-field targets instead of hard-coding a 20px cutoff.
            if not self._is_box_large_enough(bw, bh):
                continue

            mask = None
            if masks_list[i] is not None:
                mask_crop, mx, my = masks_list[i]
                full_mask = np.zeros((h0, w0), dtype=bool)
                mh, mw = mask_crop.shape[:2]
                ix1 = max(0, mx)
                iy1 = max(0, my)
                ix2 = min(w0, mx + mw)
                iy2 = min(h0, my + mh)
                if ix2 > ix1 and iy2 > iy1:
                    full_mask[iy1:iy2, ix1:ix2] = mask_crop[iy1 - my : iy2 - my, ix1 - mx : ix2 - mx]
                mask = full_mask

            if self._custom_vocab and cid in self._custom_vocab:
                label = self._custom_vocab[cid]
            elif cid < len(COCO_NAMES):
                label = COCO_NAMES[cid]
            else:
                label = f"class_{cid}"

            results.append(
                Detection2D(
                    bbox=np.array([x1, y1, x2, y2], dtype=np.float32),
                    score=float(score),
                    label=label,
                    class_id=cid,
                    mask=mask,
                )
            )

        return self._limit_detection_results(results)

    def _is_box_large_enough(self, width: float, height: float) -> bool:
        """Keep smaller far-field targets instead of hard-coding a 20px cutoff."""
        return width >= self._min_box_size_px and height >= self._min_box_size_px

    def _limit_detection_results(self, results: list[Detection2D]) -> list[Detection2D]:
        """Sort globally by confidence before truncation to avoid class-order bias."""
        if not results:
            return []

        ranked = sorted(results, key=lambda det: float(det.score), reverse=True)
        if self._max_detections > 0:
            return ranked[: self._max_detections]
        return ranked

    def _sort_and_limit_indices(self, scores: np.ndarray, keep: list[int]) -> list[int]:
        if not keep:
            return []

        ranked = sorted(keep, key=lambda idx: float(scores[idx]), reverse=True)
        if self._max_detections > 0:
            return ranked[: self._max_detections]
        return ranked

    def shutdown(self) -> None:
        """Release BPU runtime resources."""
        self._rt = None

    # ================================================================
    # ================================================================

    def _detect_yoloe(self, outputs, allowed, scale, pad_x, pad_y, h0, w0, threshold):
        """Decode YOLOE end-to-end output [1, 300, 38] into detections."""
        det_out = outputs[self._yoloe_det_name][0]  # (300, 38)
        proto = None
        proto_h = proto_w = 0
        if self._yoloe_proto_name and self._yoloe_proto_name in outputs:
            p_cand = outputs[self._yoloe_proto_name][0]  # (32, 160, 160)
            if p_cand.ndim == 3:
                proto = p_cand
                proto_h, proto_w = int(proto.shape[1]), int(proto.shape[2])

        candidates, _proto_bounds, union_bounds = _decode_yoloe_detections(
            det_out,
            set(allowed) if allowed else set(),
            float(scale),
            int(pad_x),
            int(pad_y),
            int(h0),
            int(w0),
            float(threshold),
            int(self._min_box_size_px),
            int(self._max_detections),
            proto_h,
            proto_w,
        )
        if not candidates:
            return []

        u_bx1, u_by1, u_bx2, u_by2 = union_bounds
        mask_crops: list[np.ndarray | None] | None = None
        if proto is not None and u_bx2 > u_bx1 and u_by2 > u_by1:
            cv2 = _require_cv2()
            cand_boxes = np.array(
                [[x1, y1, x2, y2] for (_, _, _, x1, y1, x2, y2) in candidates],
                dtype=np.float64,
            )
            cand_coeffs = np.ascontiguousarray(
                det_out[[row_idx for (_, row_idx, *_rest) in candidates], 6:38],
                dtype=np.float32,
            )
            mask_crops = _decode_proto_masks(
                proto,
                cand_coeffs,
                cand_boxes,
                float(scale),
                int(pad_x),
                int(pad_y),
                True,
            )
        else:
            cv2 = None

        results: list[Detection2D] = []
        for idx, (score, _row_idx, cid, x1, y1, x2, y2) in enumerate(candidates):
            # Prefer custom vocab labels, then COCO labels.
            if self._custom_vocab and cid in self._custom_vocab:
                label = self._custom_vocab[cid]
            elif cid < len(COCO_NAMES):
                label = COCO_NAMES[cid]
            else:
                label = f"class_{cid}"

            mask = None
            crop = mask_crops[idx] if mask_crops is not None else None
            if crop is not None and cv2 is not None:
                cw, ch = max(1, int(x2 - x1)), max(1, int(y2 - y1))
                mask_resized = cv2.resize(crop, (cw, ch), interpolation=cv2.INTER_LINEAR)
                full_mask = np.zeros((h0, w0), dtype=bool)
                ix1, iy1 = max(0, int(x1)), max(0, int(y1))
                ix2 = min(w0, ix1 + cw)
                iy2 = min(h0, iy1 + ch)
                mw = ix2 - ix1
                mh = iy2 - iy1
                if mw > 0 and mh > 0:
                    full_mask[iy1:iy2, ix1:ix2] = mask_resized[:mh, :mw] > 0.5
                    mask = full_mask

            results.append(
                Detection2D(
                    bbox=np.array([x1, y1, x2, y2], dtype=np.float32),
                    score=score,
                    label=label,
                    class_id=cid,
                    mask=mask,
                )
            )

        return results

    def _parse_prompt(self, text_prompt: str) -> set:
        """Parse a dot-separated prompt into allowed class ids.

        Matching order:
        1. direct class-name match;
        2. synonym lookup for COCO labels;
        3. substring fallback.
        """
        if text_prompt == self._prompt_cache_key:
            return self._allowed_cids

        self._prompt_cache_key = text_prompt
        labels = [label.strip().lower() for label in text_prompt.split(".") if label.strip()]
        expanded = set(labels)
        for label in labels:
            if label in _SYNONYM_EXPAND:
                expanded.update(_SYNONYM_EXPAND[label])
        labels = list(expanded)
        if not labels:
            self._allowed_cids = set()
            return self._allowed_cids

        if self._custom_vocab:
            name_to_id = {v.lower(): k for k, v in self._custom_vocab.items()}
        else:
            name_to_id = _COCO_NAME_TO_ID

        matched = set()
        for label in labels:
            if label in name_to_id:
                matched.add(name_to_id[label])
                continue
            if not self._custom_vocab and label in _SYNONYMS:
                syn = _SYNONYMS[label]
                if syn in name_to_id:
                    matched.add(name_to_id[syn])
                    continue
            for name, cid in name_to_id.items():
                if label in name or name in label:
                    matched.add(cid)

        self._allowed_cids = matched
        return self._allowed_cids

    # ================================================================
    # ================================================================

    def _preprocess(self, bgr):
        if _letterbox_bgr_to_nv12 is not _py_letterbox_bgr_to_nv12:
            return _letterbox_bgr_to_nv12(bgr, self.INPUT_SIZE, 114)
        cv2 = _require_cv2()
        h0, w0 = bgr.shape[:2]
        sz = self.INPUT_SIZE
        scale = min(sz / h0, sz / w0)
        nh, nw = int(h0 * scale), int(w0 * scale)
        pad_x, pad_y = (sz - nw) // 2, (sz - nh) // 2

        roi = (pad_x, pad_y, nw, nh)
        canvas = getattr(self, "_canvas", None)
        if canvas is None or canvas.shape != (sz, sz, 3):
            canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
            self._canvas = canvas
            self._canvas_roi = roi
        elif getattr(self, "_canvas_roi", None) != roi:
            canvas.fill(114)
            self._canvas_roi = roi

        cv2.resize(
            bgr,
            (nw, nh),
            dst=canvas[pad_y : pad_y + nh, pad_x : pad_x + nw],
            interpolation=cv2.INTER_LINEAR,
        )

        yuv = cv2.cvtColor(canvas, cv2.COLOR_BGR2YUV_I420)
        y_plane = yuv[:sz, :].reshape(1, sz, sz, 1)
        half = sz // 2
        u = yuv[sz : sz + sz // 4, :].reshape(half, half)
        v = yuv[sz + sz // 4 :, :].reshape(half, half)
        uv_buf = getattr(self, "_uv_buf", None)
        if uv_buf is None or uv_buf.shape != (1, half, half, 2):
            uv_buf = np.empty((1, half, half, 2), dtype=np.uint8)
            self._uv_buf = uv_buf
        uv_buf[0, :, :, 0] = u
        uv_buf[0, :, :, 1] = v

        return (
            np.ascontiguousarray(y_plane),
            uv_buf,
            scale,
            pad_x,
            pad_y,
        )

    def _preprocess_nv12(self, nv12_arr: np.ndarray, h0: int, w0: int):
        if _letterbox_nv12 is not _py_letterbox_nv12:
            return _letterbox_nv12(nv12_arr, h0, w0, self.INPUT_SIZE, 114, 128)
        sz = self.INPUT_SIZE
        half = sz // 2
        scale = min(sz / h0, sz / w0)
        nw = max(2, int(w0 * scale) & ~1)
        nh = max(2, int(h0 * scale) & ~1)
        pad_x = ((sz - nw) // 2) & ~1
        pad_y = ((sz - nh) // 2) & ~1
        roi = (pad_x, pad_y, nw, nh)

        y_buf = self._nv12_y
        uv_buf = self._nv12_uv
        if y_buf is None or uv_buf is None or y_buf.shape != (1, sz, sz, 1):
            y_buf = np.full((1, sz, sz, 1), 114, dtype=np.uint8)
            uv_buf = np.full((1, half, half, 2), 128, dtype=np.uint8)
            self._nv12_y = y_buf
            self._nv12_uv = uv_buf
            self._nv12_roi = roi
        elif self._nv12_roi != roi:
            y_buf.fill(114)
            uv_buf.fill(128)
            self._nv12_roi = roi

        y_src = nv12_arr[:h0, :w0]
        uv_src = nv12_arr[h0 : h0 + h0 // 2, :w0].reshape(h0 // 2, w0 // 2, 2)
        if nw == w0 and nh == h0:
            y_buf[0, pad_y : pad_y + nh, pad_x : pad_x + nw, 0] = y_src
            uv_buf[
                0,
                pad_y // 2 : pad_y // 2 + nh // 2,
                pad_x // 2 : pad_x // 2 + nw // 2,
                :,
            ] = uv_src
        else:
            cv2 = _require_cv2()
            cv2.resize(
                y_src,
                (nw, nh),
                dst=y_buf[0, pad_y : pad_y + nh, pad_x : pad_x + nw, 0],
                interpolation=cv2.INTER_LINEAR,
            )
            cv2.resize(
                uv_src,
                (nw // 2, nh // 2),
                dst=uv_buf[
                    0,
                    pad_y // 2 : pad_y // 2 + nh // 2,
                    pad_x // 2 : pad_x // 2 + nw // 2,
                    :,
                ],
                interpolation=cv2.INTER_LINEAR,
            )
        return y_buf, uv_buf, scale, pad_x, pad_y

    # ================================================================
    # ================================================================

    def _postprocess(self, outputs, scale, pad_x, pad_y, orig_h, orig_w, threshold):
        thr = float(threshold)
        if not (thr < 1.0):
            return [], None

        heads = []
        for i, stride in enumerate(self.STRIDES):
            cls_name, bbox_name, mask_name = self._output_map[i]
            cls_logits = outputs[cls_name][0]
            bbox_raw = outputs[bbox_name][0]
            bbox_scale = self._bbox_scales.get(bbox_name)
            mask_arr = outputs[mask_name][0] if (mask_name and mask_name in outputs) else None
            heads.append((stride, cls_logits, bbox_raw, bbox_scale, mask_arr))

        boxes, scores, classes, mask_coeffs = _decode_dfl_heads(
            heads,
            float(scale),
            int(pad_x),
            int(pad_y),
            int(orig_h),
            int(orig_w),
            thr,
        )
        if len(boxes) == 0:
            return [], None

        keep = self._sort_and_limit_indices(scores, self._nms(boxes, scores, classes))
        results = [(boxes[i], scores[i], classes[i]) for i in keep]
        kept_mc = mask_coeffs[keep] if mask_coeffs is not None else None
        return results, kept_mc

    def _nms(self, boxes, scores, classes):
        return _nms_by_class(boxes, scores, classes, float(self._iou_thr))

    @staticmethod
    def _compute_iou(box, boxes):
        return _compute_iou_one_to_many(box, boxes)

    # ================================================================
    # ================================================================

    def _generate_masks(self, raw, kept_mc, outputs, scale, pad_x, pad_y):
        """Decode instance masks from proto tensors and mask coefficients.

        Returns ``None`` masks when coefficients or proto tensors are absent.
        Otherwise applies sigmoid, resizes to each bbox, and clips to the bbox.
        """
        masks_list = [None] * len(raw)
        if kept_mc is None:
            return masks_list

        # Resolve proto tensor name: primary, then override fallback.
        proto_key: str | None = None
        if self._proto_name and self._proto_name in outputs:
            proto_key = self._proto_name
        else:
            override = getattr(self, "_proto_tensor_name_override", None)
            if override and override in outputs:
                proto_key = override

        if proto_key is None:
            if not getattr(self, "_proto_missing_logged", False):
                logger.error(
                    "Proto tensor not found in model outputs (tried '%s' and "
                    "override '%s'). Masks will be None; instance segmentation "
                    "disabled.",
                    self._proto_name,
                    getattr(self, "_proto_tensor_name_override", None),
                )
                self._proto_missing_logged = True
            return masks_list
        # Accept both (ph, pw, 32) and (32, ph, pw) layouts without full-canvas matmul.
        proto = outputs[proto_key][0]
        is_chw = proto.ndim == 3 and proto.shape[0] == 32 and proto.shape[-1] != 32
        proto_ch = proto.shape[0] if is_chw else proto.shape[-1]
        if proto_ch != kept_mc.shape[-1]:
            logger.error(
                "BPUDetector._generate_masks: proto channels=%d != kept_mc channels=%d",
                proto_ch,
                kept_mc.shape[-1],
            )
            return masks_list

        boxes_arr = np.array([item[0] for item in raw], dtype=np.float64)
        crops = _decode_proto_masks(
            proto,
            kept_mc,
            boxes_arr,
            float(scale),
            int(pad_x),
            int(pad_y),
            is_chw,
        )

        try:
            import cv2 as _cv2
        except ImportError:
            _cv2 = None

        for idx, crop in enumerate(crops):
            if crop is None:
                continue
            ox1, oy1, ox2, oy2 = raw[idx][0].astype(int)
            cw, ch = max(1, ox2 - ox1), max(1, oy2 - oy1)
            if crop.size == 0:
                mask_resized = np.zeros((ch, cw), dtype=np.float32)
            elif _cv2 is not None:
                mask_resized = _cv2.resize(
                    crop.astype(np.float32, copy=False),
                    (cw, ch),
                    interpolation=_cv2.INTER_LINEAR,
                )
            else:
                # numpy nearest-neighbour fallback for dev without cv2.
                ys = (np.arange(ch) * crop.shape[0] / ch).astype(int)
                xs = (np.arange(cw) * crop.shape[1] / cw).astype(int)
                mask_resized = crop[np.ix_(ys, xs)]
            masks_list[idx] = (mask_resized > 0.5, ox1, oy1)

        return masks_list


from kernels.perception.vision_core.loader import load_vision_fn

_py_nms_by_class = _nms_by_class
_py_decode_yoloe_detections = _decode_yoloe_detections
_py_decode_dfl_heads = _decode_dfl_heads
_py_decode_proto_masks = _decode_proto_masks
_nms_by_class = load_vision_fn("nms_by_class", _py_nms_by_class)
_decode_yoloe_detections = load_vision_fn("decode_yoloe_detections", _py_decode_yoloe_detections)
_decode_dfl_heads = load_vision_fn("decode_dfl_heads", _py_decode_dfl_heads)
_decode_proto_masks = load_vision_fn("decode_proto_masks", _py_decode_proto_masks)
_letterbox_resize = load_vision_fn("letterbox_resize", _py_letterbox_resize)
_letterbox_nv12 = load_vision_fn("letterbox_nv12", _py_letterbox_nv12)
_letterbox_bgr_to_nv12 = load_vision_fn("letterbox_bgr_to_nv12", _py_letterbox_bgr_to_nv12)
