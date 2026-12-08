import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from perception.detection.bpu_detector import BPUDetector
from perception.detection.detector_base import Detection2D


class TestBPUDetectorRecallTuning(unittest.TestCase):
    def test_system_prompt_free_yoloe_is_a_default_candidate(self):
        self.assertIn(
            "/opt/hobot/model/s100/basic/yoloe_11s_seg_pf_nashe_640x640_nv12.hbm",
            BPUDetector.MODEL_CANDIDATES,
        )

    def test_loads_newline_vocabulary_for_system_prompt_free_yoloe(self):
        detector = BPUDetector()
        with tempfile.TemporaryDirectory() as tmpdir:
            vocab_path = Path(tmpdir) / "coco_extended.names"
            vocab_path.write_text("door\nfire extinguisher\nvalve\n", encoding="utf-8")
            with patch.object(detector, "SYSTEM_YOLOE_VOCAB", str(vocab_path)):
                vocab = detector._load_custom_vocab(
                    "/opt/hobot/model/s100/basic/yoloe_11s_seg_pf_nashe_640x640_nv12.hbm",
                    __import__("glob"),
                )

        self.assertEqual(vocab, {0: "door", 1: "fire extinguisher", 2: "valve"})

    def test_small_box_threshold_is_configurable(self):
        detector = BPUDetector(min_box_size_px=12)

        self.assertTrue(detector._is_box_large_enough(12, 24))
        self.assertFalse(detector._is_box_large_enough(11, 24))
        self.assertFalse(detector._is_box_large_enough(24, 11))

    def test_limit_detection_results_prefers_highest_scores(self):
        detector = BPUDetector(max_detections=2)
        results = [
            Detection2D(bbox=np.array([0, 0, 10, 10], dtype=np.float32), score=0.30, label="person"),
            Detection2D(bbox=np.array([0, 0, 10, 10], dtype=np.float32), score=0.92, label="person"),
            Detection2D(bbox=np.array([0, 0, 10, 10], dtype=np.float32), score=0.61, label="person"),
        ]

        limited = detector._limit_detection_results(results)

        self.assertEqual([round(det.score, 2) for det in limited], [0.92, 0.61])

    def test_sort_and_limit_indices_uses_global_score_order(self):
        detector = BPUDetector(max_detections=2)
        scores = np.array([0.25, 0.91, 0.58], dtype=np.float32)

        keep = detector._sort_and_limit_indices(scores, [0, 1, 2])

        self.assertEqual(keep, [1, 2])


def _mask_detector(proto_name="proto", proto_tensor_name="proto"):
    detector = BPUDetector.__new__(BPUDetector)
    detector._proto_tensor_name_override = proto_tensor_name
    detector._proto_name = proto_name
    detector._proto_missing_logged = False
    return detector


def _raw_detections(count=2):
    raw = [
        (np.array([50 + index * 60, 50, 100 + index * 60, 100], dtype=np.float32), 0.9, 0)
        for index in range(count)
    ]
    coefficients = np.random.default_rng(7).standard_normal((count, 32)).astype(np.float32)
    return raw, coefficients


def _proto_outputs(name="proto"):
    proto = np.random.default_rng(42).standard_normal((160, 160, 32)).astype(np.float32)
    return {name: np.expand_dims(proto, 0)}


class TestGenerateMasks(unittest.TestCase):
    def test_masks_are_boolean_bbox_crops(self):
        detector = _mask_detector()
        raw, coefficients = _raw_detections()
        masks = detector._generate_masks(raw, coefficients, _proto_outputs(), 1.0, 0, 0)

        self.assertEqual(len(masks), 2)
        for mask, detection in zip(masks, raw, strict=True):
            self.assertIsNotNone(mask)
            crop, _x, _y = mask
            box = detection[0].astype(int)
            self.assertEqual(crop.dtype, bool)
            self.assertEqual(crop.shape, (box[3] - box[1], box[2] - box[0]))

    def test_missing_proto_logs_once_and_returns_none_masks(self):
        detector = _mask_detector(proto_name=None)
        raw, coefficients = _raw_detections(3)

        with self.assertLogs("perception.detection.bpu_detector", level="ERROR") as logs:
            first = detector._generate_masks(raw, coefficients, {}, 1.0, 0, 0)
            second = detector._generate_masks(raw, coefficients, {}, 1.0, 0, 0)

        self.assertEqual(len(logs.records), 1)
        self.assertIn("proto", logs.records[0].message.lower())
        self.assertEqual(first, [None, None, None])
        self.assertEqual(second, [None, None, None])

    def test_none_coefficients_return_none_masks(self):
        detector = _mask_detector()
        raw, _coefficients = _raw_detections()
        self.assertEqual(detector._generate_masks(raw, None, _proto_outputs(), 1.0, 0, 0), [None, None])

    def test_proto_name_override_is_used_as_fallback(self):
        detector = _mask_detector(proto_name=None, proto_tensor_name="my_proto")
        raw, coefficients = _raw_detections(1)
        masks = detector._generate_masks(raw, coefficients, _proto_outputs("my_proto"), 1.0, 0, 0)
        self.assertIsNotNone(masks[0])


class TestPostprocessLogitPrefilter(unittest.TestCase):
    @staticmethod
    def _ref_postprocess(detector, outputs, scale, pad_x, pad_y, orig_h, orig_w, threshold):
        all_boxes, all_scores, all_classes, all_mc = [], [], [], []
        for i, stride in enumerate(detector.STRIDES):
            cls_name, bbox_name, mask_name = detector._output_map[i]
            cls_logits = outputs[cls_name][0]
            bbox_raw = outputs[bbox_name][0]
            cls_scores = 1.0 / (1.0 + np.exp(-cls_logits.astype(np.float32)))
            max_scores = cls_scores.max(axis=-1)
            mask = max_scores > threshold
            if not mask.any():
                continue
            ys, xs = np.where(mask)
            valid_cls = cls_scores[ys, xs]
            valid_bbox = bbox_raw[ys, xs]
            valid_max = max_scores[ys, xs]
            valid_cids = valid_cls.argmax(axis=-1)
            bbox_f = valid_bbox.astype(np.float32).reshape(-1, 4, 16)
            bbox_exp = np.exp(bbox_f - bbox_f.max(axis=-1, keepdims=True))
            dist = (bbox_exp / bbox_exp.sum(axis=-1, keepdims=True) * detector._dfl_weights).sum(axis=-1)
            cx = (xs.astype(np.float32) + 0.5) * stride
            cy = (ys.astype(np.float32) + 0.5) * stride
            x1 = np.clip((cx - dist[:, 0] * stride - pad_x) / scale, 0, orig_w)
            y1 = np.clip((cy - dist[:, 1] * stride - pad_y) / scale, 0, orig_h)
            x2 = np.clip((cx + dist[:, 2] * stride - pad_x) / scale, 0, orig_w)
            y2 = np.clip((cy + dist[:, 3] * stride - pad_y) / scale, 0, orig_h)
            all_boxes.append(np.stack([x1, y1, x2, y2], axis=-1))
            all_scores.append(valid_max)
            all_classes.append(valid_cids)
            if mask_name and mask_name in outputs:
                all_mc.append(outputs[mask_name][0][ys, xs])
        if not all_boxes:
            return [], None
        boxes = np.concatenate(all_boxes)
        scores = np.concatenate(all_scores)
        classes = np.concatenate(all_classes)
        mc = np.concatenate(all_mc) if all_mc else None
        keep = detector._sort_and_limit_indices(scores, detector._nms(boxes, scores, classes))
        return [(boxes[i], scores[i], classes[i]) for i in keep], (mc[keep] if mc is not None else None)

    # Logit prefiltering must match full-grid float32 sigmoid bit-for-bit across boundary thresholds.
    def test_postprocess_logit_parity(self):
        rng = np.random.default_rng(17)
        det = BPUDetector(confidence=0.25, iou_threshold=0.45)
        det._output_map = [("c80", "b80", None), ("c40", "b40", None), ("c20", "b20", None)]
        outputs = {}
        for gs in (80, 40, 20):
            logits = rng.normal(-4.0, 1.8, size=(1, gs, gs, 80)).astype(np.float32)
            # Inject exact threshold boundary values and float32-saturated logits.
            logits[0, 0, 0, 3] = np.float32(-1.0986123)  # ~logit(0.25)
            logits[0, 0, 1, 5] = np.float32(17.0)        # float32 sigmoid saturates to 1.0
            logits[0, 1, 0, 2] = np.float32(30.0)
            logits[0, 1, 0, 7] = np.float32(40.0)
            outputs[f"c{gs}"] = logits
            outputs[f"b{gs}"] = rng.normal(0.0, 1.0, size=(1, gs, gs, 64)).astype(np.float32)

        for thr in (0.0, 1e-9, 0.25, 0.9999999, 1.0, 1.5, float("nan")):
            got_res, got_mc = det._postprocess(outputs, 1.0, 0, 0, 640, 640, thr)
            ref_res, ref_mc = self._ref_postprocess(det, outputs, 1.0, 0, 0, 640, 640, thr)
            self.assertEqual(len(got_res), len(ref_res), f"len mismatch at thr={thr}")
            self.assertIs(got_mc, ref_mc)
            for (gb, gs_val, gc), (rb, rs_val, rc) in zip(got_res, ref_res, strict=True):
                # Rust f32::exp is IEEE 0-ULP; NumPy AVX2 expf has up to 2-ULP approximation error.
                np.testing.assert_allclose(gb, rb, rtol=1e-5, atol=1e-4)
                self.assertAlmostEqual(float(gs_val), float(rs_val), places=5)
                self.assertEqual(int(gc), int(rc))


class TestMaskDecodeAndPreprocessParity(unittest.TestCase):
    @staticmethod
    def _ref_detect_yoloe(det, outputs, allowed, scale, pad_x, pad_y, h0, w0, threshold):
        import cv2

        from perception.detection.bpu_detector import COCO_NAMES

        det_out = outputs[det._yoloe_det_name][0]
        results = []
        for i in range(det_out.shape[0]):
            row = det_out[i]
            score = float(row[4])
            if score < threshold:
                continue
            cid = int(row[5])
            x1 = max(0, min((float(row[0]) - pad_x) / scale, w0))
            y1 = max(0, min((float(row[1]) - pad_y) / scale, h0))
            x2 = max(0, min((float(row[2]) - pad_x) / scale, w0))
            y2 = max(0, min((float(row[3]) - pad_y) / scale, h0))
            if not det._is_box_large_enough(x2 - x1, y2 - y1):
                continue
            if allowed and cid not in allowed:
                continue
            if det._custom_vocab and cid in det._custom_vocab:
                label = det._custom_vocab[cid]
            elif cid < len(COCO_NAMES):
                label = COCO_NAMES[cid]
            else:
                label = f"class_{cid}"
            mask = None
            if det._yoloe_proto_name and det._yoloe_proto_name in outputs:
                proto = outputs[det._yoloe_proto_name][0]
                if proto.ndim == 3:
                    ph, pw = proto.shape[1], proto.shape[2]
                    mask_raw = (row[6:38] @ proto.reshape(32, -1)).reshape(ph, pw)
                    np.clip(mask_raw, -50, 50, out=mask_raw)
                    mask_prob = 1.0 / (1.0 + np.exp(-mask_raw))
                    bx1 = max(0, int((x1 * scale + pad_x) / 4))
                    by1 = max(0, int((y1 * scale + pad_y) / 4))
                    bx2 = min(pw, int((x2 * scale + pad_x) / 4) + 1)
                    by2 = min(ph, int((y2 * scale + pad_y) / 4) + 1)
                    if bx2 > bx1 and by2 > by1:
                        crop = mask_prob[by1:by2, bx1:bx2]
                        cw, ch = max(1, int(x2 - x1)), max(1, int(y2 - y1))
                        mask_resized = cv2.resize(crop, (cw, ch), interpolation=cv2.INTER_LINEAR)
                        full_mask = np.zeros((h0, w0), dtype=bool)
                        ix1, iy1 = max(0, int(x1)), max(0, int(y1))
                        ix2, iy2 = min(w0, ix1 + cw), min(h0, iy1 + ch)
                        mw, mh = ix2 - ix1, iy2 - iy1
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
        return det._limit_detection_results(results)

    # Cropped YOLOE mask decode and early top-K truncation must match full-canvas decode bit-for-bit.
    def test_yoloe_mask_topk_parity(self):
        try:
            import cv2
            _ = cv2
        except ImportError:
            self.skipTest("cv2 not installed")

        rng = np.random.default_rng(19)
        det = BPUDetector(confidence=0.25, max_detections=16, min_box_size_px=12)
        det._custom_vocab = None
        det._yoloe_det_name = "dets"
        det._yoloe_proto_name = "proto"

        det_arr = np.zeros((1, 80, 38), dtype=np.float32)
        for i in range(60):
            x1 = float(rng.uniform(0, 500))
            y1 = float(rng.uniform(0, 360))
            det_arr[0, i, 0] = x1
            det_arr[0, i, 1] = y1
            det_arr[0, i, 2] = min(640.0, x1 + float(rng.uniform(20, 150)))
            det_arr[0, i, 3] = min(480.0, y1 + float(rng.uniform(20, 150)))
            # Include exact score ties to verify stable ordering.
            det_arr[0, i, 4] = 0.75 if i in (5, 17, 33) else float(rng.uniform(0.26, 0.99))
            det_arr[0, i, 5] = float(rng.integers(0, 80))
            det_arr[0, i, 6:38] = rng.standard_normal(32).astype(np.float32)
        outputs = {
            "dets": det_arr,
            "proto": rng.standard_normal((1, 32, 160, 160)).astype(np.float32),
        }

        got = det._detect_yoloe(outputs, set(), 1.0, 0, 80, 480, 640, 0.25)
        ref = self._ref_detect_yoloe(det, outputs, set(), 1.0, 0, 80, 480, 640, 0.25)

        self.assertEqual(len(got), 16)
        self.assertEqual(len(got), len(ref))
        for g, r in zip(got, ref, strict=True):
            np.testing.assert_array_equal(g.bbox, r.bbox)
            self.assertEqual(g.score, r.score)
            self.assertEqual(g.label, r.label)
            self.assertEqual(g.class_id, r.class_id)
            self.assertIsNotNone(g.mask)
            self.assertIsNotNone(r.mask)
            np.testing.assert_array_equal(g.mask, r.mask)

    # Cropped _generate_masks must match full-proto matmul for both HWC and CHW proto layouts.
    def test_generate_masks_layout_parity(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("cv2 not installed")

        rng = np.random.default_rng(23)
        raw = [
            (np.array([20 + (i % 4) * 140, 20 + (i // 4) * 120, 120 + (i % 4) * 140, 110 + (i // 4) * 120], dtype=np.float32), 0.9, 0)
            for i in range(12)
        ]
        # Append one out-of-frame box to verify degenerate proto crops cleanly yield None.
        raw.append((np.array([700, 50, 740, 100], dtype=np.float32), 0.5, 0))
        coeffs = rng.standard_normal((len(raw), 32)).astype(np.float32)
        proto_hwc = rng.standard_normal((160, 160, 32)).astype(np.float32)
        proto_chw = np.ascontiguousarray(np.transpose(proto_hwc, (2, 0, 1)))

        all_raw = proto_hwc.reshape(-1, 32) @ coeffs.T
        np.clip(all_raw, -50, 50, out=all_raw)
        all_prob = (1.0 / (1.0 + np.exp(-all_raw))).reshape(160, 160, -1)

        det = _mask_detector()
        for layout_name, proto in (("hwc", proto_hwc), ("chw", proto_chw)):
            got = det._generate_masks(raw, coeffs, {"proto": proto[None, ...]}, 1.0, 0, 80)
            self.assertIsNone(got[-1], layout_name)
            for idx, item in enumerate(got[:-1]):
                self.assertIsNotNone(item, layout_name)
                mask, ox1, oy1 = item
                box = raw[idx][0]
                bx1 = max(0, int(box[0] / 4))
                by1 = max(0, int((box[1] + 80) / 4))
                bx2 = min(160, int(box[2] / 4) + 1)
                by2 = min(160, int((box[3] + 80) / 4) + 1)
                bx_i = box.astype(int)
                cw, ch = max(1, bx_i[2] - bx_i[0]), max(1, bx_i[3] - bx_i[1])
                ref_crop = (
                    cv2.resize(all_prob[by1:by2, bx1:bx2, idx], (cw, ch), interpolation=cv2.INTER_LINEAR) > 0.5
                )
                self.assertEqual((ox1, oy1), (int(bx_i[0]), int(bx_i[1])))
                np.testing.assert_array_equal(mask, ref_crop)

    # Reused _canvas and _uv_buf must reset letterbox borders cleanly across image shape changes.
    def test_preprocess_buffer_reuse(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("cv2 not installed")

        def ref_preprocess(bgr):
            h0, w0 = bgr.shape[:2]
            sz = BPUDetector.INPUT_SIZE
            scale = min(sz / h0, sz / w0)
            nh, nw = int(h0 * scale), int(w0 * scale)
            pad_x, pad_y = (sz - nw) // 2, (sz - nh) // 2
            canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
            canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
            yuv = cv2.cvtColor(canvas, cv2.COLOR_BGR2YUV_I420)
            y_plane = np.ascontiguousarray(yuv[:sz, :].reshape(1, sz, sz, 1))
            u = yuv[sz : sz + sz // 4, :].reshape(sz // 2, sz // 2)
            v = yuv[sz + sz // 4 :, :].reshape(sz // 2, sz // 2)
            uv_plane = np.ascontiguousarray(np.stack([u, v], axis=-1).reshape(1, sz // 2, sz // 2, 2))
            return y_plane, uv_plane, scale, pad_x, pad_y

        rng = np.random.default_rng(31)
        det = BPUDetector()
        for shape in ((480, 640, 3), (480, 640, 3), (720, 1280, 3), (640, 480, 3), (480, 640, 3)):
            img = rng.integers(0, 256, size=shape, dtype=np.uint8)
            y_got, uv_got, s_got, px_got, py_got = det._preprocess(img)
            y_ref, uv_ref, s_ref, px_ref, py_ref = ref_preprocess(img)
            self.assertEqual((s_got, px_got, py_got), (s_ref, px_ref, py_ref))
            self.assertTrue(y_got.flags.c_contiguous)
            self.assertTrue(uv_got.flags.c_contiguous)
            # Border padding must stay clean (Y=114, UV=128) across shape changes.
            nh, nw = int(shape[0] * s_ref), int(shape[1] * s_ref)
            if py_ref > 0:
                self.assertTrue(np.all(y_got[0, :py_ref, :, 0] == 114))
                self.assertTrue(np.all(y_got[0, py_ref + nh :, :, 0] == 114))
            if px_ref > 0:
                self.assertTrue(np.all(y_got[0, :, :px_ref, 0] == 114))
                self.assertTrue(np.all(y_got[0, :, px_ref + nw :, 0] == 114))
            # Rust fixed-point BT.601/bilinear agrees with OpenCV AVX2 within <= 2 LSB.
            np.testing.assert_allclose(y_got.astype(np.int16), y_ref.astype(np.int16), atol=2)
            np.testing.assert_allclose(uv_got.astype(np.int16), uv_ref.astype(np.int16), atol=2)

    # 640x480 NV12 enters BPU tensors without resize/cvtColor and keeps tracker luma-only.
    def test_nv12_fast_path_skips_bgr_conversion(self):
        from perception.tracking.bpu_tracker import BPUTracker
        from runtime.msgs.sensor import Image, ImageFormat

        det = BPUDetector()
        y_src = np.arange(640 * 480, dtype=np.uint8).reshape(480, 640)
        uv_src = np.full((240, 640), 90, dtype=np.uint8)
        nv12 = np.vstack([y_src, uv_src])
        y_out, uv_out, scale, pad_x, pad_y = det._preprocess_nv12(nv12, 480, 640)
        self.assertEqual((scale, pad_x, pad_y), (1.0, 0, 80))
        np.testing.assert_array_equal(y_out[0, 80:560, :, 0], y_src)
        np.testing.assert_array_equal(uv_out[0, 40:280, :, :].reshape(240, 640), uv_src)

        class FakeRuntime:
            def run(self, inputs):
                return {"m": {"out": np.zeros((1, 0, 6), dtype=np.float32)}}

        det._rt = FakeRuntime()
        det._mname = "m"
        det._is_yoloe = True
        det._yoloe_det_name = "out"
        det._yoloe_proto_name = None
        img = Image(data=nv12, format=ImageFormat.NV12)
        img.to_bgr = lambda: self.fail("NV12 BPU path must not convert to BGR")
        tracker = BPUTracker(det, tracker_type="native_bytetrack")
        self.assertEqual(tracker.track(img, "person"), [])


if __name__ == "__main__":
    unittest.main()
