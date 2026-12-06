"""End-to-end Python binding tests for TriLock (`OcSortByteTracker`, `TriLockFollowEngine`, YOLOv8 ONNX)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_core

pytestmark = pytest.mark.skipif(
    is_vision_core_disabled() or load_vision_core() is None,
    reason="requires compiled lingtu_vision_core extension",
)


def _norm_dino(vec: np.ndarray) -> list[float]:
    v = vec.astype(np.float32)
    return (v / np.linalg.norm(v)).tolist()


def test_ocsort_byte_tracker_recovery_and_yaw_cmc():
    mod = load_vision_core()
    tracker = mod.OcSortByteTracker(15, 0.45, 0.10, 0.50, 30, 0.80, 0.50)

    # Warm track across 3 frames, drop for 2 frames, then recover near last observation via OCR.
    tid0 = None
    for step, x1 in enumerate((120.0, 132.0, 144.0)):
        dets = json.dumps([{"bbox": [x1, 100.0, x1 + 60.0, 300.0], "score": 0.90, "label": "person"}])
        out = json.loads(tracker.update(dets, None, 1.0 + step * 0.066, None))
        assert len(out) == 1
        tid0 = out[0]["track_id"]
    assert tid0 is not None

    for step in (3, 4):
        assert json.loads(tracker.update("[]", None, 1.0 + step * 0.066, None)) == []

    recovered = json.loads(
        tracker.update(
            json.dumps([{"bbox": [146.0, 100.0, 206.0, 300.0], "score": 0.90, "label": "person"}]),
            None,
            1.0 + 5 * 0.066,
            None,
        )
    )
    assert len(recovered) == 1
    assert recovered[0]["track_id"] == tid0

    # Verify yaw-delta + textured BGR CMC keeps identity under rapid horizontal pan.
    tracker.reset()
    rng = np.random.default_rng(7)
    base = rng.integers(0, 255, size=(240, 320, 3), dtype=np.uint8)
    shifted = np.roll(base, shift=-18, axis=1)
    r0 = json.loads(
        tracker.update(
            json.dumps([{"bbox": [140.0, 40.0, 190.0, 200.0], "score": 0.92}]),
            base,
            10.0,
            0.0,
        )
    )
    r1 = json.loads(
        tracker.update(
            json.dumps([{"bbox": [122.0, 40.0, 172.0, 200.0], "score": 0.92}]),
            shifted,
            10.066,
            -18.0 / 600.0,
        )
    )
    assert r0[0]["track_id"] == r1[0]["track_id"]


def test_trilock_py_engine_red_standoff_and_lost_search():
    mod = load_vision_core()
    eng = mod.TriLockFollowEngine(
        "sess-py",
        follow_distance=1.5,
        goal_deadband_m=0.25,
        lost_timeout_s=5.0,
        lost_search_enabled=True,
    )
    eng.set_capabilities(True, False, True, True)

    f_anchor = np.zeros(384, dtype=np.float32)
    f_anchor[3] = 1.0
    f_stranger = np.zeros(384, dtype=np.float32)
    f_stranger[3] = 0.20
    f_stranger[17] = math.sqrt(1.0 - 0.04)

    bgr = np.full((240, 320, 3), 110, dtype=np.uint8)
    eng.on_observation(
        1,
        1.0,
        "positive",
        "",
        0,
        (0.0, 0.0, 0.0, 0.0),
        json.dumps([
            {
                "id": "p1",
                "label": "person",
                "confidence": 0.92,
                "bbox_2d": [100.0, 40.0, 180.0, 210.0],
                "position": [2.8, 0.0, 0.9],
                "dino_feature": _norm_dino(f_anchor),
                "ts": 1.0,
            }
        ]),
        bgr,
        1.0,
        1.0,
    )
    rcpt_s, start_acts_s = eng.start_follow("person", "p1", "req-py-1", "pytest", False, 1.0, 1.0)
    assert json.loads(rcpt_s)["accepted"] is True
    for act in json.loads(start_acts_s):
        if act["type"] == "publish_goal":
            eng.on_goal_admission("visual_servo", act["task_id"], act["request_id"], True, "accepted", "", 1.0, 1.0)

    # Red-zone stranger (sim=0.20) emits zero VLM verify and zero publish_goal within missing_grace_s.
    for k in range(1, 4):
        ts = 1.0 + k * 0.1
        acts = json.loads(
            eng.on_observation(
                1 + k,
                ts,
                "positive",
                "",
                0,
                (0.0, 0.0, 0.0, 0.0),
                json.dumps([
                    {
                        "id": "p2",
                        "label": "person",
                        "confidence": 0.92,
                        "bbox_2d": [100.0, 40.0, 180.0, 210.0],
                        "position": [2.8, 0.0, 0.9],
                        "dino_feature": _norm_dino(f_stranger),
                        "ts": ts,
                    }
                ]),
                bgr,
                ts,
                ts,
            )
        )
        assert not any(a["type"] in {"run_vlm_verify", "publish_goal"} for a in acts)
    st_red = json.loads(eng.get_servo_status(1.35, 1.35))
    assert st_red["person"]["identity_zone"] == "red"
    assert st_red["verify_in_flight"] is False

    # Target walks inside <= 1.5 m standoff within goal rate-limit -> enters Hold and cancels distant goal.
    saw_hold_cancel = False
    for idx, (ts, px) in enumerate(((1.45, 2.8), (1.60, 2.4), (1.72, 1.9), (1.84, 1.4), (1.96, 0.9), (1.99, 0.80))):
        acts = json.loads(
            eng.on_observation(
                10 + idx,
                ts,
                "positive",
                "",
                0,
                (0.0, 0.0, 0.0, 0.0),
                json.dumps([
                    {
                        "id": "p1",
                        "label": "person",
                        "confidence": 0.92,
                        "bbox_2d": [100.0, 40.0, 180.0, 210.0],
                        "position": [px, 0.0, 0.9],
                        "dino_feature": _norm_dino(f_anchor),
                        "ts": ts,
                    }
                ]),
                bgr,
                ts,
                ts,
            )
        )
        for act in acts:
            if act["type"] == "cancel_goals" and act["reason"] == "visual_servo_standoff_hold":
                saw_hold_cancel = True
                for tid in act["task_ids"]:
                    eng.on_navigation_goal_status(tid, "", "CANCELLED", act["reason"], True, ts, ts, ts)
            elif act["type"] == "publish_goal":
                eng.on_goal_admission("visual_servo", act["task_id"], act["request_id"], True, "accepted", "", ts, ts)
    assert saw_hold_cancel
    assert json.loads(eng.get_servo_status(2.05, 2.05))["standoff_state"] == "hold"

    # Missing target past missing_grace_s (0.5 s) activates bounded yaw search.
    saw_search_goal = False
    for k, ts in enumerate((2.6, 2.8)):
        acts = json.loads(
            eng.on_observation(
                20 + k,
                ts,
                "negative",
                "",
                0,
                (0.0, 0.0, 0.0, 0.0),
                "[]",
                bgr,
                ts,
                ts,
            )
        )
        if any(a["type"] == "publish_goal" for a in acts):
            saw_search_goal = True
    assert saw_search_goal
    assert json.loads(eng.get_servo_status(2.9, 2.9))["search_active"] is True


def test_decode_yolo_person_rust_binding():
    mod = load_vision_core()
    # [1, 84, 8400] COCO tensor where channel 0..3 is cx,cy,w,h and channel 4 is class-0 person score.
    raw_84 = np.zeros((1, 84, 8400), dtype=np.float32)
    raw_84[0, :, 10] = 0.0
    raw_84[0, 0, 10] = 320.0
    raw_84[0, 1, 10] = 320.0
    raw_84[0, 2, 10] = 100.0
    raw_84[0, 3, 10] = 240.0
    raw_84[0, 4, 10] = 0.88
    # Overlapping lower-score box suppressed by NMS.
    raw_84[0, 0, 11] = 322.0
    raw_84[0, 1, 11] = 318.0
    raw_84[0, 2, 11] = 98.0
    raw_84[0, 3, 11] = 236.0
    raw_84[0, 4, 11] = 0.61
    # Distinct second person.
    raw_84[0, 0, 50] = 120.0
    raw_84[0, 1, 50] = 340.0
    raw_84[0, 2, 50] = 60.0
    raw_84[0, 3, 50] = 180.0
    raw_84[0, 4, 50] = 0.72
    # Other COCO class score (channel 5) must NOT trigger class-0 person decode.
    raw_84[0, 0, 80] = 500.0
    raw_84[0, 1, 80] = 300.0
    raw_84[0, 2, 80] = 100.0
    raw_84[0, 3, 80] = 200.0
    raw_84[0, 5, 80] = 0.99

    dets = json.loads(mod.decode_yolo_person(raw_84, 640, 480, 1.0, 0, 80, 0.25, 0.45, 12, 32))
    assert len(dets) == 2
    assert dets[0]["label"] == "person"
    assert dets[0]["score"] == pytest.approx(0.88, abs=1e-5)
    assert dets[0]["bbox"] == pytest.approx([270.0, 120.0, 370.0, 360.0], abs=1e-3)
    assert dets[1]["score"] == pytest.approx(0.72, abs=1e-5)

    # Also verify exact [5, 8400] slice compatibility.
    raw_5 = raw_84[0, :5, :].copy()
    dets_5 = json.loads(mod.decode_yolo_person(raw_5, 640, 480, 1.0, 0, 80, 0.25, 0.45, 12, 32))
    assert len(dets_5) == len(dets)


def test_trilock_yolov8_onnx_pipeline():
    ort = pytest.importorskip("onnxruntime")
    onnx_path = Path("build/yolov8n.onnx")
    if not onnx_path.is_file():
        pytest.skip("build/yolov8n.onnx not present")

    mod = load_vision_core()
    bgr = np.full((480, 640, 3), 120, dtype=np.uint8)
    cv2.rectangle(bgr, (260, 120), (360, 420), (40, 80, 200), -1)
    cv2.circle(bgr, (310, 95), 25, (60, 120, 210), -1)

    nchw, scale, left, top = mod.letterbox_bgr_to_nchw_f32(bgr, 640, 114)
    assert nchw.shape == (1, 3, 640, 640)

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    raw = sess.run(["output0"], {"images": nchw})[0]
    assert raw.shape == (1, 84, 8400)

    decoded = json.loads(mod.decode_yolo_person(raw, 640, 480, scale, left, top, 0.25, 0.45, 12, 16))
    dets_2d = [{"bbox": d["bbox"], "score": d["score"], "label": "person"} for d in decoded]

    # Deterministic end-to-end check (cannot silently pass with 0 ONNX detections):
    # swapped detection order & untracked low-score det preserve det_idx -> TriLock emits publish_goal.
    tracker = mod.OcSortByteTracker(15, 0.45, 0.10, 0.30, 30, 0.80, 0.50)
    dets_frame1 = [
        {"bbox": [400.0, 100.0, 480.0, 320.0], "score": 0.90, "label": "person"},
        {"bbox": [100.0, 110.0, 180.0, 330.0], "score": 0.85, "label": "person"},
    ]
    tracked1 = json.loads(tracker.update(json.dumps(dets_frame1), bgr, 1.0, 0.0))
    assert len(tracked1) == 2
    by_idx1 = {t["det_idx"]: t["track_id"] for t in tracked1}
    assert set(by_idx1) == {0, 1}

    # Frame 2: low-score false positive first + swapped order for existing tracks.
    dets_frame2 = [
        {"bbox": [10.0, 10.0, 30.0, 50.0], "score": 0.20, "label": "person"},
        {"bbox": [102.0, 110.0, 182.0, 330.0], "score": 0.86, "label": "person"},
        {"bbox": [399.0, 100.0, 479.0, 320.0], "score": 0.91, "label": "person"},
    ]
    tracked2 = json.loads(tracker.update(json.dumps(dets_frame2), bgr, 1.1, 0.0))
    by_idx2 = {t["det_idx"]: t["track_id"] for t in tracked2}
    assert by_idx2[1] == by_idx1[1]
    assert by_idx2[2] == by_idx1[0]

    eng = mod.TriLockFollowEngine("sess-onnx")
    eng.set_capabilities(True, False, False, False)
    eng.start_follow("person", f"track_{by_idx1[0]}", "", "pytest", False, 1.0, 1.0)
    pos_map = {1: [2.2, 0.8, 0.9], 2: [3.2, 0.0, 0.9]}
    dets_3d = [
        {
            "id": f"track_{tid}",
            "label": "person",
            "confidence": 0.9,
            "bbox_2d": dets_frame2[d_idx]["bbox"],
            "position": pos_map[d_idx],
            "ts": 1.1,
        }
        for d_idx, tid in by_idx2.items()
        if d_idx in pos_map
    ]
    acts = json.loads(
        eng.on_observation(
            1,
            1.1,
            "positive",
            "",
            0,
            (0.0, 0.0, 0.0, 0.0),
            json.dumps(dets_3d),
            bgr,
            1.1,
            1.1,
        )
    )
    assert any(a["type"] == "publish_goal" for a in acts)
    assert isinstance(dets_2d, list)
