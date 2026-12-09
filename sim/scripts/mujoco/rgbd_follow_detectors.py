"""Detectors for MuJoCo RGB-D pedestrian follow verification."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np

from kernels.perception.vision_core.loader import load_vision_core
from perception.detection.detector_base import Detection2D


def _ort_providers() -> list[str]:
    import onnxruntime as ort

    available = ort.get_available_providers()
    if os.environ.get("LINGTU_ORT_CPU", "").strip() != "1" and "CUDAExecutionProvider" in available:
        return ["CUDAExecutionProvider", "CPUExecutionProvider"]
    return ["CPUExecutionProvider"]


def _paste_mask_crops(
    crops: list[np.ndarray | None],
    boxes_xyxy: np.ndarray,
    img_w: int,
    img_h: int,
) -> list[np.ndarray | None]:
    masks: list[np.ndarray | None] = []
    for idx, box in enumerate(boxes_xyxy):
        crop = crops[idx] if idx < len(crops) else None
        if crop is None:
            masks.append(None)
            continue
        x1, y1, x2, y2 = float(box[0]), float(box[1]), float(box[2]), float(box[3])
        cw, ch = max(1, int(x2 - x1)), max(1, int(y2 - y1))
        mask_resized = cv2.resize(
            np.asarray(crop, dtype=np.float32),
            (cw, ch),
            interpolation=cv2.INTER_LINEAR,
        )
        full_mask = np.zeros((img_h, img_w), dtype=bool)
        ix1, iy1 = max(0, int(x1)), max(0, int(y1))
        ix2 = min(img_w, ix1 + cw)
        iy2 = min(img_h, iy1 + ch)
        mw = ix2 - ix1
        mh = iy2 - iy1
        if mw > 0 and mh > 0:
            full_mask[iy1:iy2, ix1:ix2] = mask_resized[:mh, :mw] > 0.5
            masks.append(full_mask)
        else:
            masks.append(None)
    return masks


class OnnxYoloPersonDetector:
    """YOLO / YOLOE COCO-person ONNX detector backed by Rust decode and proto-mask kernels."""

    name = "yolov8n_onnx_rust"

    def __init__(
        self,
        model_path: str | Path | None = None,
        *,
        min_score: float = 0.25,
        iou_threshold: float = 0.45,
        min_box_px: int = 12,
        max_detections: int = 32,
    ) -> None:
        default_path = Path(__file__).resolve().parents[3] / "build" / "yolov8n.onnx"
        env_path = os.environ.get("LINGTU_YOLO_ONNX", "").strip()
        self._model_path = Path(model_path or env_path or default_path)
        self.name = (
            "yolov8n_onnx_rust"
            if self._model_path.stem == "yolov8n"
            else f"{self._model_path.stem}_onnx_rust"
        )
        self._min_score = float(min_score)
        self._iou_threshold = float(iou_threshold)
        self._min_box_px = int(min_box_px)
        self._max_detections = int(max_detections)
        self._session = None
        self._input_name = "images"
        self._output_name = "output0"
        self._output_names = ["output0"]
        self._vc = None

    def load(self) -> None:
        if not self._model_path.is_file():
            raise FileNotFoundError(f"YOLO ONNX model not found: {self._model_path}")
        vc = load_vision_core()
        if vc is None:
            raise RuntimeError("OnnxYoloPersonDetector requires built lingtu_vision_core")
        import onnxruntime as ort

        self._vc = vc
        opts = ort.SessionOptions()
        threads = min(4, max(2, (os.cpu_count() or 4) // 2))
        opts.intra_op_num_threads = threads
        opts.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(self._model_path), sess_options=opts, providers=_ort_providers()
        )
        self._input_name = self._session.get_inputs()[0].name
        self._output_names = [out.name for out in self._session.get_outputs()]
        self._output_name = self._output_names[0]

    def close(self) -> None:
        self._session = None

    def _decode_seg_outputs(
        self,
        outputs: list[np.ndarray],
        img_w: int,
        img_h: int,
        scale: float,
        left: int,
        top: int,
    ) -> list[Detection2D]:
        proto = next(
            (np.asarray(o) for o in outputs if getattr(o, "ndim", 0) == 4 and o.shape[0] == 1),
            None,
        )
        det_out = next(
            (np.asarray(o) for o in outputs if getattr(o, "ndim", 0) == 3 and o.shape[0] == 1),
            None,
        )
        if proto is None or det_out is None:
            return []
        proto_3d = np.ascontiguousarray(proto[0], dtype=np.float32)
        mask_ch, proto_h, proto_w = (
            int(proto_3d.shape[0]),
            int(proto_3d.shape[1]),
            int(proto_3d.shape[2]),
        )
        if mask_ch <= 0 or proto_h <= 0 or proto_w <= 0:
            return []

        det_2d = np.ascontiguousarray(det_out[0], dtype=np.float32)
        # End-to-end YOLOE exports (1, N, 6 + mask_ch); standard YOLO-seg exports (1, 4 + C + mask_ch, N).
        if det_2d.ndim == 2 and det_2d.shape[1] == 6 + mask_ch and det_2d.shape[0] != 5 + mask_ch:
            candidates, _proto_bounds, _union_bounds = self._vc.decode_yoloe_detections(
                det_2d,
                {0},
                float(scale),
                int(left),
                int(top),
                int(img_h),
                int(img_w),
                float(self._min_score),
                int(self._min_box_px),
                int(self._max_detections),
                proto_h,
                proto_w,
            )
            if not candidates:
                return []
            boxes_f64 = np.ascontiguousarray(
                [[x1, y1, x2, y2] for (_score, _row, _cid, x1, y1, x2, y2) in candidates],
                dtype=np.float64,
            )
            row_indices = [int(row_idx) for (_score, row_idx, *_rest) in candidates]
            coeffs = np.ascontiguousarray(det_2d[row_indices, 6 : 6 + mask_ch], dtype=np.float32)
            scores_out = [float(score) for (score, *_rest) in candidates]
            crops = self._vc.decode_proto_masks(
                proto_3d, coeffs, boxes_f64, float(scale), int(left), int(top), True
            )
            masks = _paste_mask_crops(crops, boxes_f64, img_w, img_h)
            return [
                Detection2D(
                    bbox=np.asarray(boxes_f64[idx], dtype=np.float32),
                    label="person",
                    score=scores_out[idx],
                    class_id=0,
                    mask=masks[idx],
                )
                for idx in range(len(candidates))
            ]

        if det_2d.ndim != 2 or det_2d.shape[0] < 5 + mask_ch or det_2d.shape[1] == 0:
            return []
        num_classes = int(det_2d.shape[0]) - 4 - mask_ch
        if num_classes < 1:
            return []

        person_scores = det_2d[4]
        valid_mask = np.isfinite(person_scores) & (person_scores >= self._min_score)
        cand_cols = np.flatnonzero(valid_mask)
        if cand_cols.size == 0:
            return []

        cx = det_2d[0, cand_cols]
        cy = det_2d[1, cand_cols]
        bw = det_2d[2, cand_cols]
        bh = det_2d[3, cand_cols]
        finite_box = np.isfinite(cx) & np.isfinite(cy) & np.isfinite(bw) & np.isfinite(bh)
        if not np.any(finite_box):
            return []
        cand_cols = cand_cols[finite_box]
        cx, cy, bw, bh = cx[finite_box], cy[finite_box], bw[finite_box], bh[finite_box]

        inv_scale = np.float32(1.0 / scale)
        l_f = np.float32(left)
        t_f = np.float32(top)
        x1 = np.clip((cx - bw * np.float32(0.5) - l_f) * inv_scale, 0.0, float(img_w))
        y1 = np.clip((cy - bh * np.float32(0.5) - t_f) * inv_scale, 0.0, float(img_h))
        x2 = np.clip((cx + bw * np.float32(0.5) - l_f) * inv_scale, 0.0, float(img_w))
        y2 = np.clip((cy + bh * np.float32(0.5) - t_f) * inv_scale, 0.0, float(img_h))
        size_ok = ((x2 - x1) >= self._min_box_px) & ((y2 - y1) >= self._min_box_px)
        if not np.any(size_ok):
            return []

        cand_cols = cand_cols[size_ok]
        boxes_f32 = np.ascontiguousarray(
            np.stack([x1[size_ok], y1[size_ok], x2[size_ok], y2[size_ok]], axis=1),
            dtype=np.float32,
        )
        scores_f32 = np.ascontiguousarray(det_2d[4, cand_cols], dtype=np.float32)
        classes_i64 = np.zeros(len(cand_cols), dtype=np.int64)
        keep = self._vc.nms_by_class(boxes_f32, scores_f32, classes_i64, self._iou_threshold)
        if not keep:
            return []
        keep_idx = np.asarray(keep[: self._max_detections], dtype=np.int64)
        kept_boxes_f32 = boxes_f32[keep_idx]
        kept_scores = scores_f32[keep_idx]
        kept_cols = cand_cols[keep_idx]
        boxes_f64 = np.ascontiguousarray(kept_boxes_f32, dtype=np.float64)
        coeffs = np.ascontiguousarray(
            det_2d[4 + num_classes : 4 + num_classes + mask_ch, kept_cols].T,
            dtype=np.float32,
        )
        crops = self._vc.decode_proto_masks(
            proto_3d, coeffs, boxes_f64, float(scale), int(left), int(top), True
        )
        masks = _paste_mask_crops(crops, boxes_f64, img_w, img_h)
        return [
            Detection2D(
                bbox=np.ascontiguousarray(kept_boxes_f32[idx], dtype=np.float32),
                label="person",
                score=float(kept_scores[idx]),
                class_id=0,
                mask=masks[idx],
            )
            for idx in range(len(kept_boxes_f32))
        ]

    def detect(self, image: np.ndarray, prompt: str = "person") -> list[Detection2D]:
        del prompt
        if image is None or image.ndim != 3 or image.shape[2] < 3:
            return []
        if self._session is None or self._vc is None:
            self.load()
        bgr = np.ascontiguousarray(image[:, :, :3], dtype=np.uint8)
        h, w = bgr.shape[:2]
        nchw, scale, left, top = self._vc.letterbox_bgr_to_nchw_f32(bgr, 640, 114)
        output_names = getattr(self, "_output_names", [self._output_name])
        outputs = self._session.run(output_names, {self._input_name: nchw})
        if len(outputs) >= 2:
            return self._decode_seg_outputs(outputs, w, h, scale, int(left), int(top))
        raw = outputs[0]
        decoded = json.loads(
            self._vc.decode_yolo_person(
                raw,
                w,
                h,
                scale,
                int(left),
                int(top),
                self._min_score,
                self._iou_threshold,
                self._min_box_px,
                self._max_detections,
            )
        )
        return [
            Detection2D(
                bbox=np.asarray(item["bbox"], dtype=np.float32),
                label="person",
                score=float(item["score"]),
            )
            for item in decoded
        ]


class OnnxDinoEncoder:
    """DINOv2 ViT-S/14 ONNX descriptor encoder backed by Rust crop preprocessing."""

    name = "dino_vits14_onnx_rust"

    def __init__(
        self,
        model_path: str | Path | None = None,
        *,
        input_size: int = 336,
    ) -> None:
        import onnxruntime as ort

        env_path = os.environ.get("LINGTU_DINO_ONNX", "").strip()
        default_path = Path(__file__).resolve().parents[3] / "build" / "dino_vits14.onnx"
        path = Path(model_path) if model_path else (Path(env_path) if env_path else default_path)
        if not path.is_file():
            raise FileNotFoundError(f"DINO ONNX model not found: {path}")
        self.model_path = path
        self.input_size = int(input_size)
        self._vc = load_vision_core()
        if self._vc is None:
            raise RuntimeError("OnnxDinoEncoder requires built lingtu_vision_core extension")
        opts = ort.SessionOptions()
        threads = min(4, max(2, (os.cpu_count() or 4) // 2))
        opts.intra_op_num_threads = threads
        opts.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(path), sess_options=opts, providers=_ort_providers()
        )
        self._input_name = self._session.get_inputs()[0].name
        self._output_name = self._session.get_outputs()[0].name

    def extract(self, bgr: np.ndarray, bbox_xyxy) -> list[float] | None:
        if self._session is None or bgr is None or getattr(bgr, "ndim", 0) != 3 or bgr.size == 0:
            return None
        h, w = bgr.shape[:2]
        x1 = max(0, min(w - 1, int(round(float(bbox_xyxy[0])))))
        y1 = max(0, min(h - 1, int(round(float(bbox_xyxy[1])))))
        x2 = max(x1 + 1, min(w, int(round(float(bbox_xyxy[2])))))
        y2 = max(y1 + 1, min(h, int(round(float(bbox_xyxy[3])))))
        if x2 - x1 < 4 or y2 - y1 < 4:
            return None
        crop = np.ascontiguousarray(bgr[y1:y2, x1:x2], dtype=np.uint8)
        nchw = self._vc.preprocess_dino_crop(crop, self.input_size)
        out = self._session.run([self._output_name], {self._input_name: nchw})[0]
        vec = np.asarray(out[0], dtype=np.float32).reshape(-1)
        norm = float(np.linalg.norm(vec))
        if norm > 1e-12:
            vec = vec / norm
        return [float(v) for v in vec.tolist()]

    def close(self) -> None:
        self._session = None


class FixturePersonPixelDetector:
    """Pixel-only magenta fixture detector reserved for isolated color unit tests."""

    name = "fixture_rgb_person"

    def load(self) -> None:
        pass

    def close(self) -> None:
        pass

    def detect(self, image: np.ndarray, prompt: str = "person") -> list[Detection2D]:
        del prompt
        if image is None or image.ndim != 3 or image.shape[2] < 3:
            return []
        rgb = image[:, :, :3]
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)
        mask = ((r > 110) & (b > 80) & ((r - g) > 55) & ((b - g) > 35)).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return []
        best = max(contours, key=cv2.contourArea)
        if cv2.contourArea(best) < 20.0:
            return []
        x, y, w, h = cv2.boundingRect(best)
        img_h, img_w = rgb.shape[:2]
        x1 = max(0.0, float(x) - 0.15 * w)
        x2 = min(float(img_w - 1), float(x + w) + 0.15 * w)
        y1 = max(0.0, float(y) - 0.55 * h)
        y2 = min(float(img_h - 1), float(y + h) + 1.45 * h)
        return [
            Detection2D(
                bbox=np.asarray([x1, y1, x2, y2], dtype=np.float32),
                label="person",
                score=0.95,
            )
        ]
