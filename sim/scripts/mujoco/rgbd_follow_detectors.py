"""Detectors for MuJoCo RGB-D pedestrian follow verification."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np

from kernels.perception.vision_core.loader import load_vision_core
from perception.detection.detector_base import Detection2D


class OnnxYoloPersonDetector:
    """YOLOv8n COCO-person ONNX detector backed by Rust letterbox and decode kernels."""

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
        self._min_score = float(min_score)
        self._iou_threshold = float(iou_threshold)
        self._min_box_px = int(min_box_px)
        self._max_detections = int(max_detections)
        self._session = None
        self._input_name = "images"
        self._output_name = "output0"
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
        opts.intra_op_num_threads = 2
        opts.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(self._model_path), sess_options=opts, providers=["CPUExecutionProvider"]
        )
        self._input_name = self._session.get_inputs()[0].name
        self._output_name = self._session.get_outputs()[0].name

    def close(self) -> None:
        self._session = None

    def detect(self, image: np.ndarray, prompt: str = "person") -> list[Detection2D]:
        del prompt
        if image is None or image.ndim != 3 or image.shape[2] < 3:
            return []
        if self._session is None or self._vc is None:
            self.load()
        bgr = np.ascontiguousarray(image[:, :, :3], dtype=np.uint8)
        h, w = bgr.shape[:2]
        nchw, scale, left, top = self._vc.letterbox_bgr_to_nchw_f32(bgr, 640, 114)
        raw = self._session.run([self._output_name], {self._input_name: nchw})[0]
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
