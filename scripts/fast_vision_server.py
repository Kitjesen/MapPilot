"""Local CUDA Fast-Vision sidecar combining open-vocabulary YOLO-World + CLIP Semantic Value Map."""

from __future__ import annotations

import argparse
import base64
import json
import logging
import re
import threading
import time
from collections.abc import Sequence
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import cv2
import numpy as np

logger = logging.getLogger("fast_vision_server")

_COLOR_TERMS: tuple[tuple[tuple[str, ...], str], ...] = (
    (("橙", "橘", "orange"), "orange"),
    (("蓝", "blue"), "blue"),
    (("黄", "yellow", "gold"), "yellow"),
    (("红", "red"), "red"),
    (("绿", "green"), "green"),
    (("白", "white"), "white"),
    (("黑", "black"), "black"),
    (("灰", "gray", "grey"), "gray"),
    (("棕", "褐", "brown"), "brown"),
)

_CATEGORY_TERMS: tuple[tuple[tuple[str, ...], str, tuple[str, ...]], ...] = (
    (("集装箱", "货柜", "shipping container", "container"), "shipping container", ("shipping container", "container")),
    (("桶", "油桶", "barrel", "drum"), "cylindrical barrel", ("barrel", "drum")),
    (("木箱", "板条箱", "货箱", "crate", "box"), "crate or box", ("crate", "box")),
    (("绿植", "盆栽", "植物", "花盆", "potted plant", "houseplant", "plant"), "potted plant", ("potted plant", "houseplant", "plant")),
    (("电视", "television", "tv", "monitor"), "television", ("television", "tv", "monitor")),
    (("洗手池", "水槽", "水池", "sink"), "sink", ("sink",)),
    (("马桶", "坐便器", "toilet"), "toilet", ("toilet",)),
    (("沙发", "sofa", "couch"), "sofa", ("sofa", "couch")),
    (("椅子", "座椅", "armchair", "chair", "stool"), "chair", ("chair", "armchair", "stool")),
    (("桌子", "茶几", "餐桌", "书桌", "dining table", "table", "desk"), "table", ("table", "desk", "dining table")),
    (("冰箱", "refrigerator", "fridge"), "refrigerator", ("refrigerator",)),
    (("床", "bed"), "bed", ("bed",)),
    (("人", "行人", "person", "human"), "person", ("person",)),
    (("瓶", "水瓶", "bottle"), "bottle", ("bottle",)),
    (("门", "door"), "door", ("door",)),
    (("工具车", "工具柜", "tool cart", "rolling cart", "cart"), "tool cart", ("tool cart", "rolling cart", "cart", "cabinet")),
    (("服务器机柜", "机柜", "server rack"), "server rack", ("server rack", "server cabinet", "cabinet")),
    (("货架", "储物架", "storage rack", "warehouse rack", "shelf", "rack"), "storage rack", ("storage rack", "shelf", "rack")),
    (("工作台", "实验台", "workbench", "workstation"), "workbench", ("workbench", "table", "desk")),
    (("三坐标", "测量机", "cmm machine", "metrology"), "cmm machine", ("cmm machine", "industrial machine", "machine")),
    (("机床", "数控机床", "cnc machine", "machining center"), "cnc machine", ("cnc machine", "industrial machine", "machine")),
    (("叉车", "forklift"), "forklift", ("forklift", "vehicle", "machine")),
    (("配电柜", "开关柜", "高压柜", "electrical cabinet", "switchgear"), "electrical cabinet", ("electrical cabinet", "cabinet", "panel")),
    (("充电桩", "充电站", "charging station", "charger"), "charging station", ("charging station", "kiosk", "charger")),
    (("传送带", "流水线", "conveyor belt", "conveyor"), "conveyor belt", ("conveyor belt", "conveyor", "machine")),
    (("灭火器", "fire extinguisher"), "fire extinguisher", ("fire extinguisher", "red cylinder")),
    (("售货机", "自动售货机", "vending machine"), "vending machine", ("vending machine", "kiosk")),
    (("栈板", "托盘", "pallet"), "pallet", ("pallet", "crate", "box")),
    (("楼梯", "staircase", "stairs"), "staircase", ("staircase", "stairs")),
    (("卡车", "货车", "delivery truck", "truck"), "delivery truck", ("delivery truck", "truck")),
    (("汽车", "轿车", "parked car", "car"), "parked car", ("car", "vehicle")),
    (("机器", "设备", "machine", "equipment"), "industrial machine", ("machine", "cabinet")),
)

_HUE_BUCKETS: tuple[tuple[str, tuple[tuple[int, int], ...]], ...] = (
    ("orange_red", ((0, 18), (165, 180))),
    ("yellow", ((19, 38),)),
    ("green", ((39, 85),)),
    ("blue_cyan", ((86, 135),)),
    ("purple", ((136, 164),)),
)

_COLOR_TO_HUE_BUCKET: dict[str, str] = {
    "orange": "orange_red",
    "red": "orange_red",
    "yellow": "yellow",
    "green": "green",
    "blue": "blue_cyan",
}

_DISTRACTOR_NEGATIVES: dict[str, tuple[str, ...]] = {
    "storage rack": (
        "a waist-high rolling tool cart with drawers",
        "a low wheeled tool cabinet",
        "a flat workbench",
        "an enclosed black server rack cabinet",
    ),
    "server rack": (
        "an open orange warehouse pallet storage rack",
        "an industrial workbench",
    ),
    "tool cart": (
        "a tall multi-tier warehouse storage rack",
        "an open pallet shelving unit",
    ),
    "forklift": (
        "a small rolling tool cart",
        "a stack of wooden pallets",
    ),
    "charging station": (
        "a red beverage vending machine",
        "a grey high-voltage electrical cabinet",
    ),
    "fire extinguisher": (
        "a large 200-liter industrial barrel drum",
        "an orange traffic cone",
    ),
    "sofa": ("a single-seat armchair", "a dining chair"),
    "television": (
        "a framed painting or wall art",
        "a laptop or small desktop monitor",
        "a bright window or glass pane",
    ),
    "potted plant": ("a table lamp or floor lamp", "a wooden side table"),
    "bed": ("a living room sofa or couch",),
}

_VALUE_NEG_PROMPTS: tuple[str, ...] = (
    "a blank wall or empty corner",
    "empty floor and hallway",
    "a closed dead end",
)

_LANDMARK_CLASSES: tuple[str, ...] = (
    "bed",
    "sofa",
    "chair",
    "dining table",
    "television",
    "toilet",
    "sink",
    "refrigerator",
    "microwave",
    "stove",
    "bathtub",
    "shower",
    "desk",
    "doorway",
)

_INDUSTRIAL_LANDMARK_CLASSES: tuple[str, ...] = (
    "tool cart",
    "storage rack",
    "workbench",
    "cnc machine",
    "industrial machine",
    "staircase",
    "safety fence",
    "doorway",
)

_CAMPUS_LANDMARK_CLASSES: tuple[str, ...] = (
    "tool cart",
    "storage rack",
    "workbench",
    "cnc machine",
    "cmm machine",
    "forklift",
    "server rack",
    "electrical cabinet",
    "charging station",
    "conveyor belt",
    "sofa",
    "desk",
    "refrigerator",
    "vending machine",
    "fire extinguisher",
    "doorway",
)


def _decode_image_b64(img_b64: str) -> np.ndarray:
    raw = base64.b64decode(img_b64)
    arr = np.frombuffer(raw, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None or bgr.size == 0:
        raise ValueError("invalid base64 image payload")
    return bgr


def _article(word: str) -> str:
    return "an" if word[:1].lower() in "aeiou" else "a"


def _extract_color(instruction: str) -> str:
    text = str(instruction or "").strip()
    lower = text.lower()
    for aliases, eng in _COLOR_TERMS:
        if any(a in lower or a in text for a in aliases):
            return eng
    return ""


def _strip_query_prefixes(text: str) -> str:
    cleaned = re.sub(
        r"^(?:请|麻烦|帮我|能不能|可以|帮忙)?(?:帮我)?(?:找一下|找一找|找到|找|去|前往|搜一下|搜索|定位|看看)?",
        "",
        text.strip(),
    )
    cleaned = re.sub(
        r"^(?:please\s+)?(?:find|locate|look\s+for|search\s+for|go\s+to)\s+",
        "",
        cleaned.strip(),
        flags=re.IGNORECASE,
    )
    cleaned = re.sub(r"^(?:a|an|the)\s+", "", cleaned.strip(), flags=re.IGNORECASE)
    return cleaned.strip(" \t,.!?;:，。！？、")


def _build_clip_prompts(instruction: str) -> tuple[list[str], list[str], list[str]]:
    """Build open-vocabulary positive prompts, general contrastive negatives, and YOLO-World classes."""
    text = str(instruction or "").strip()
    lower = text.lower()
    color = _extract_color(text)

    category = ""
    yw_classes: list[str] = []
    target_phrase = _strip_query_prefixes(text).lower()
    for aliases, eng_cat, cls_list in _CATEGORY_TERMS:
        if target_phrase and any(target_phrase == a or target_phrase == eng_cat for a in aliases):
            category = eng_cat
            yw_classes = list(cls_list)
            break
    if not category:
        for aliases, eng_cat, cls_list in _CATEGORY_TERMS:
            if any(
                (re.search(rf"\b{re.escape(a)}\b", lower) if a.isascii() else (a in text))
                for a in aliases
            ):
                category = eng_cat
                yw_classes = list(cls_list)
                break

    if not category:
        ascii_words = "".join(ch if (ch.isascii() and (ch.isalnum() or ch.isspace())) else " " for ch in lower).strip()
        ascii_words = _strip_query_prefixes(ascii_words)
        if color and ascii_words.startswith(color + " "):
            ascii_words = ascii_words[len(color) + 1 :].strip()
        category = ascii_words or "target object"
        yw_classes = [category]

    ascii_clean = " ".join(
        "".join(ch if (ch.isascii() and (ch.isalnum() or ch.isspace() or ch == "-")) else " " for ch in lower).split()
    )
    full_phrase = _strip_query_prefixes(ascii_clean).strip()
    pos_phrase = f"{color} {category}".strip()
    pos_prompts: list[str] = []
    if full_phrase and full_phrase != pos_phrase and len(full_phrase.split()) <= 8 and any(
        w in full_phrase for w in category.split()
    ):
        pos_prompts.append(f"{_article(full_phrase)} {full_phrase}")
    base_prompt = f"{_article(pos_phrase)} {pos_phrase}"
    if base_prompt not in pos_prompts:
        pos_prompts.append(base_prompt)
    if "container" in category and color:
        pos_prompts.append(f"a large {color} rectangular box or container")

    negs: list[str] = [
        "an empty wall",
        "wooden or tiled floor",
        "a closed door or doorway",
        "a window",
        "a hallway corner",
        *_DISTRACTOR_NEGATIVES.get(category, ()),
    ]
    if color:
        for alt in [c for c in ("orange", "blue", "yellow", "green", "brown") if c != color][:3]:
            phrase = f"{alt} {category}"
            negs.append(f"{_article(phrase)} {phrase}")
    return pos_prompts, list(dict.fromkeys(negs)), yw_classes


def _box_iou(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> float:
    ix0, iy0 = max(a[0], b[0]), max(a[1], b[1])
    ix1, iy1 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0, ix1 - ix0), max(0, iy1 - iy0)
    inter = float(iw * ih)
    if inter <= 0.0:
        return 0.0
    area_a = float(max(1, (a[2] - a[0]) * (a[3] - a[1])))
    area_b = float(max(1, (b[2] - b[0]) * (b[3] - b[1])))
    return inter / (area_a + area_b - inter)


class FastVisionEngine:
    """Thread-safe GPU YOLO-World + CLIP Semantic Value Map engine."""

    def __init__(
        self,
        *,
        weights_path: Path | None = None,
        device: str = "",
        landmark_classes: Sequence[str] = _LANDMARK_CLASSES,
    ) -> None:
        # OpenAI ViT-B-32 uses SimpleTokenizer; skip unused transformers metadata scan.
        import sys

        sys.modules.setdefault("transformers", None)
        import open_clip
        import torch
        from PIL import Image
        from ultralytics import YOLOWorld

        self._torch = torch
        self._pil_image = Image
        self._device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self._lock = threading.Lock()
        self._text_cache: dict[str, tuple[list[str], list[str], list[str], Any, Any]] = {}
        self._landmark_classes = tuple(landmark_classes)

        t0 = time.monotonic()
        self._clip, _, self._preprocess = open_clip.create_model_and_transforms(
            "ViT-B-32",
            pretrained="openai",
            device=self._device,
        )
        self._tokenizer = open_clip.get_tokenizer("ViT-B-32")
        self._clip.eval()

        if weights_path is None:
            cached = Path.home() / ".cache" / "ultralytics" / "yolov8s-worldv2.pt"
            weights_path = cached if cached.is_file() else Path("yolov8s-worldv2.pt")
        self._yw = YOLOWorld(str(weights_path))
        self._yw.to(self._device)
        self._yw.set_classes(list(self._landmark_classes))
        self._active_classes: tuple[str, ...] = self._landmark_classes
        self.detect(np.zeros((480, 640, 3), dtype=np.uint8), "warmup")
        self._text_cache.clear()
        logger.info(
            "FastVisionEngine ready on %s in %.2fs (weights=%s)",
            self._device,
            time.monotonic() - t0,
            weights_path,
        )

    def _get_prompts_and_features(self, instruction: str) -> tuple[list[str], list[str], list[str], Any, Any]:
        key = str(instruction or "").strip()
        cached = self._text_cache.get(key)
        if cached is not None:
            return cached
        pos_prompts, neg_prompts, yw_classes = _build_clip_prompts(key)
        phrase = pos_prompts[0].removeprefix("a ").removeprefix("an ")
        val_prompts = [f"Seems like there is {_article(phrase)} {phrase} ahead", *_VALUE_NEG_PROMPTS]
        tokens = self._tokenizer([*pos_prompts, *neg_prompts]).to(self._device)
        val_tokens = self._tokenizer(val_prompts).to(self._device)
        with self._torch.no_grad():
            det_feats = self._clip.encode_text(tokens).float()
            det_feats = det_feats / det_feats.norm(dim=-1, keepdim=True)
            val_feats = self._clip.encode_text(val_tokens).float()
            val_feats = val_feats / val_feats.norm(dim=-1, keepdim=True)
        entry = (pos_prompts, neg_prompts, yw_classes, det_feats, val_feats)
        if len(self._text_cache) > 64:
            self._text_cache.clear()
        self._text_cache[key] = entry
        return entry

    def _propose_regions(
        self,
        bgr: np.ndarray,
        yw_classes: list[str],
        *,
        color: str,
    ) -> tuple[list[tuple[int, int, int, int, float]], list[dict[str, Any]]]:
        h, w = bgr.shape[:2]
        frame_area = float(max(1, h * w))
        all_classes = list(dict.fromkeys([*yw_classes, *self._landmark_classes]))
        target_set = {c.lower() for c in yw_classes}
        landmark_set = {c.lower() for c in self._landmark_classes}
        cls_tuple = tuple(all_classes)
        if cls_tuple != self._active_classes:
            self._yw.set_classes(list(cls_tuple))
            self._active_classes = cls_tuple

        conf_thr = 0.05 if color else 0.16
        res = self._yw.predict(bgr, conf=min(conf_thr, 0.16), verbose=False)[0]
        proposals: list[tuple[int, int, int, int, float]] = []
        raw_landmarks: list[dict[str, Any]] = []
        if res.boxes is not None:
            for box in res.boxes:
                x1, y1, x2, y2 = (int(round(v)) for v in box.xyxy[0].tolist())
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(w, x2), min(h, y2)
                bw, bh = x2 - x1, y2 - y1
                area = float(bw * bh)
                yw_conf = float(box.conf[0].item()) if box.conf is not None else 0.0
                cls_idx = int(box.cls[0].item()) if getattr(box, "cls", None) is not None else -1
                cls_name = all_classes[cls_idx] if 0 <= cls_idx < len(all_classes) else ""
                if cls_name.lower() in target_set and yw_conf >= conf_thr and bw >= 24 and bh >= 24 and area <= 0.78 * frame_area:
                    proposals.append((x1, y1, x2, y2, yw_conf))
                if cls_name.lower() in landmark_set and yw_conf >= 0.30 and bw >= 20 and bh >= 20:
                    raw_landmarks.append({
                        "label": cls_name,
                        "conf": round(yw_conf, 3),
                        "bbox": [x1, y1, x2, y2],
                        "point_norm": [
                            round(((x1 + x2) * 0.5 / max(1, w)) * 1000.0, 1),
                            round(((y1 + y2) * 0.5 / max(1, h)) * 1000.0, 1),
                        ],
                    })

        raw_landmarks.sort(key=lambda item: float(item["conf"]), reverse=True)
        landmarks: list[dict[str, Any]] = []
        for lm in raw_landmarks:
            lb = tuple(lm["bbox"])
            if any(ex["label"] == lm["label"] and _box_iou(lb, tuple(ex["bbox"])) > 0.65 for ex in landmarks):
                continue
            landmarks.append(lm)
            if len(landmarks) >= 8:
                break

        hue_bucket = _COLOR_TO_HUE_BUCKET.get(color)
        if not hue_bucket:
            proposals.sort(key=lambda item: item[4], reverse=True)
            return proposals[:12], landmarks

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hue = hsv[:, :, 0]
        sat_val = (hsv[:, :, 1] > 85) & (hsv[:, :, 2] > 40)
        k_open = np.ones((5, 5), np.uint8)
        k_close = np.ones((7, 7), np.uint8)

        hue_candidates: list[tuple[int, tuple[int, int, int, int]]] = []
        for bucket_name, ranges in _HUE_BUCKETS:
            if bucket_name != hue_bucket:
                continue
            hue_mask = np.zeros((h, w), dtype=bool)
            for lo, hi in ranges:
                hue_mask |= (hue >= lo) & (hue <= hi)
            mask = (sat_val & hue_mask).astype(np.uint8) * 255
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
            n_labels, _labels, stats, _ = cv2.connectedComponentsWithStats(mask)
            for idx in range(1, n_labels):
                bx, by, bw, bh, area = (int(v) for v in stats[idx])
                if area < 600 or bw < 24 or bh < 24:
                    continue
                px, py = max(4, int(bw * 0.12)), max(4, int(bh * 0.12))
                cand = (max(0, bx - px), max(0, by - py), min(w, bx + bw + px), min(h, by + bh + py))
                hue_candidates.append((area, cand))

        hue_candidates.sort(key=lambda item: item[0], reverse=True)
        for _area, cand in hue_candidates:
            if not any(_box_iou(cand, existing[:4]) > 0.75 for existing in proposals):
                proposals.append((*cand, 0.0))
            if len(proposals) >= 12:
                break
        return proposals, landmarks

    def _encode_crops(self, crops_rgb: list[np.ndarray]) -> Any:
        batch = self._torch.stack([self._preprocess(self._pil_image.fromarray(c)) for c in crops_rgb]).to(self._device)
        with self._torch.no_grad():
            if self._device.startswith("cuda"):
                with self._torch.amp.autocast("cuda"):
                    img_feats = self._clip.encode_image(batch)
            else:
                img_feats = self._clip.encode_image(batch)
            img_feats = img_feats.float()
            return img_feats / img_feats.norm(dim=-1, keepdim=True)

    def _score_crops(
        self,
        crops_rgb: list[np.ndarray],
        text_feats: Any,
        n_pos: int,
    ) -> list[tuple[float, float, float, int]]:
        img_feats = self._encode_crops(crops_rgb)
        sims = (img_feats @ text_feats.T).float()
        results: list[tuple[float, float, float, int]] = []
        for row in sims.cpu().tolist():
            pos_s = max(row[:n_pos])
            neg_row = row[n_pos:]
            vs = self._torch.tensor([pos_s, *neg_row], dtype=self._torch.float32)
            probs = (100.0 * vs).softmax(dim=0).tolist()
            best_neg_idx = max(range(len(neg_row)), key=lambda i: neg_row[i])
            margin = float(pos_s) - float(neg_row[best_neg_idx])
            results.append((float(pos_s), float(probs[0]), margin, best_neg_idx))
        return results

    def _compute_value_sectors(self, rgb: np.ndarray, val_feats: Any) -> tuple[list[float], float]:
        _h, w = rgb.shape[:2]
        crops = [
            rgb[:, : max(16, int(round(0.45 * w)))],
            rgb[:, max(0, int(round(0.275 * w))) : max(16, int(round(0.725 * w)))],
            rgb[:, min(w - 16, int(round(0.55 * w))) :],
            rgb,
        ]
        img_feats = self._encode_crops(crops)
        sims = (img_feats @ val_feats.T).float().cpu().tolist()
        vals: list[float] = []
        for row in sims:
            pos_s = float(row[0])
            neg_s = float(max(row[1:]))
            probs = (25.0 * self._torch.tensor([pos_s, neg_s], dtype=self._torch.float32)).softmax(dim=0).tolist()
            vals.append(round(float(probs[0]), 4))
        return vals[:3], vals[3]

    def _detect_locked(
        self,
        bgr: np.ndarray,
        instruction: str,
        pos_prompts: list[str],
        neg_prompts: list[str],
        yw_classes: list[str],
        det_feats: Any,
        t0: float,
    ) -> dict[str, Any]:
        h, w = bgr.shape[:2]
        color = _extract_color(instruction)
        boxes, landmarks = self._propose_regions(bgr, yw_classes, color=color)
        if not boxes:
            return {
                "detected": False,
                "point_norm": None,
                "bbox": None,
                "yw_conf": 0.0,
                "score": 0.0,
                "prob": 0.0,
                "margin": 0.0,
                "landmarks": landmarks,
                "reason": "no_proposals",
                "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }
        crops_rgb = [cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2RGB) for (x0, y0, x1, y1, _) in boxes]
        scored = self._score_crops(crops_rgb, det_feats, len(pos_prompts))

        best_idx = max(
            range(len(scored)),
            key=lambda i: scored[i][1] + 4.0 * scored[i][2] + 0.5 * scored[i][0] + 0.5 * boxes[i][4],
        )
        score, prob, margin, best_neg_idx = scored[best_idx]
        x0, y0, x1, y1, yw_conf = boxes[best_idx]
        detected = (
            (score >= 0.252 and prob >= 0.55 and margin >= 0.005)
            or (yw_conf >= 0.25 and prob >= 0.50 and margin >= 0.0)
        )

        cx_norm = round(((x0 + x1) * 0.5 / max(1, w)) * 1000.0, 1)
        cy_norm = round(((y0 + y1) * 0.5 / max(1, h)) * 1000.0, 1)
        return {
            "detected": bool(detected),
            "point_norm": [cx_norm, cy_norm] if detected else None,
            "bbox": [x0, y0, x1, y1],
            "yw_conf": round(yw_conf, 4),
            "score": round(score, 4),
            "prob": round(prob, 4),
            "margin": round(margin, 4),
            "landmarks": landmarks,
            "reason": f"{pos_prompts[0]} s={score:.3f} p={prob:.2f} yw={yw_conf:.2f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}",
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def detect(self, bgr: np.ndarray, instruction: str) -> dict[str, Any]:
        t0 = time.monotonic()
        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, _ = self._get_prompts_and_features(instruction)
            return self._detect_locked(bgr, instruction, pos_prompts, neg_prompts, yw_classes, det_feats, t0)

    def value(self, bgr: np.ndarray, instruction: str) -> dict[str, Any]:
        t0 = time.monotonic()
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        with self._lock:
            _, _, _, _, val_feats = self._get_prompts_and_features(instruction)
            values_lcr, full_value = self._compute_value_sectors(rgb, val_feats)
        return {
            "values_lcr": values_lcr,
            "full_value": full_value,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def detect_and_value(self, bgr: np.ndarray, instruction: str) -> dict[str, Any]:
        t0 = time.monotonic()
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, val_feats = self._get_prompts_and_features(instruction)
            det = self._detect_locked(bgr, instruction, pos_prompts, neg_prompts, yw_classes, det_feats, t0)
            values_lcr, full_value = self._compute_value_sectors(rgb, val_feats)
        det["values_lcr"] = values_lcr
        det["full_value"] = full_value
        det["latency_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        return det

    def verify(self, crop_bgr: np.ndarray, instruction: str) -> dict[str, Any]:
        t0 = time.monotonic()
        with self._lock:
            pos_prompts, neg_prompts, _yw_classes, det_feats, _ = self._get_prompts_and_features(instruction)
            crop_rgb = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB)
            score, prob, margin, best_neg_idx = self._score_crops([crop_rgb], det_feats, len(pos_prompts))[0]

        if score >= 0.252 and prob >= 0.55 and margin >= 0.005:
            verdict = "match"
        elif prob <= 0.25 and margin <= -0.02:
            verdict = "mismatch"
        else:
            verdict = "uncertain"
        return {
            "verdict": verdict,
            "score": round(score, 4),
            "prob": round(prob, 4),
            "margin": round(margin, 4),
            "reason": f"clip {verdict}: {pos_prompts[0]} p={prob:.2f} s={score:.3f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}",
            "model": "fast-vision:clip-vit-b-32",
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }


class _FastVisionServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(engine: FastVisionEngine):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, status: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return

        def do_GET(self) -> None:
            if self.path == "/health":
                self._send_json(200, {"ok": True, "device": engine._device})
                return
            self._send_json(404, {"error": "not_found"})

        def do_POST(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                inst = str(payload.get("instruction") or "")
                if self.path == "/detect":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.detect(bgr, inst))
                    return
                if self.path == "/value":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.value(bgr, inst))
                    return
                if self.path == "/detect_and_value":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.detect_and_value(bgr, inst))
                    return
                if self.path == "/verify":
                    bgr = _decode_image_b64(str(payload["crop_b64"]))
                    self._send_json(200, engine.verify(bgr, inst))
                    return
                self._send_json(404, {"error": "not_found"})
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return
            except Exception as exc:
                self._send_json(400, {"error": f"{type(exc).__name__}: {exc}"})

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--weights", type=Path, default=None)
    parser.add_argument("--landmark-profile", choices=("indoor", "industrial", "campus"), default="indoor")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(name)s: %(message)s")
    profile_map = {
        "indoor": _LANDMARK_CLASSES,
        "industrial": _INDUSTRIAL_LANDMARK_CLASSES,
        "campus": _CAMPUS_LANDMARK_CLASSES,
    }
    landmark_classes = profile_map[args.landmark_profile]
    engine = FastVisionEngine(weights_path=args.weights, landmark_classes=landmark_classes)
    server = _FastVisionServer((args.host, args.port), make_handler(engine))
    logger.info("FastVisionServer listening on http://%s:%d", args.host, args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
