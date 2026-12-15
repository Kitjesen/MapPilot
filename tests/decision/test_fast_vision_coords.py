from __future__ import annotations

import base64
import json

import cv2
import numpy as np
import pytest

from decision.semantic_navigation.visual_grounding import project_bbox_to_target
from decision.semantic_navigation.visual_policy import FastVisionClient
from runtime.msgs.sensor import CameraIntrinsics


def test_source_depth_projection(monkeypatch):
    client = FastVisionClient("http://127.0.0.1:18765", local_lan=True)
    monkeypatch.setattr(client, "_post_image_auto", lambda *a, **kw: {
        "detected": True, "point_norm": [781.25, 694.4], "bbox": [450, 200, 550, 300],
    })
    out = client.detect(np.zeros((720, 1280, 3), np.uint8), "find the chair")
    depth = np.full((720, 1280), 8.0, np.float32)
    depth[400:600, 900:1100] = 2.0
    intrinsics = CameraIntrinsics(fx=640, fy=640, cx=640, cy=360, width=1280, height=720)
    target, _ = project_bbox_to_target(
        out.bbox, depth, intrinsics, np.eye(4), object_id="chair-1", label="chair",
    )
    assert target.position == pytest.approx((1.1234375, 0.4359375, 2.0))


@pytest.mark.parametrize("endpoint", ["detect", "detect_and_value"])
@pytest.mark.parametrize("transport", ["raw", "jpeg", "legacy"])
@pytest.mark.parametrize("wide", [False, True], ids=["original", "resized"])
def test_detection_frame_coordinates(monkeypatch, endpoint, transport, wide):
    # An odd original height makes the applied x and y resize ratios different.
    height, width = (721, 1280) if wide else (360, 640)
    image = np.zeros((height, width, 3), dtype=np.uint8)
    client = FastVisionClient("http://127.0.0.1:18765", local_lan=transport != "jpeg")
    paths = []

    def post(path, body, headers, **kwargs):
        paths.append(path)
        if transport == "legacy" and path.endswith(("_raw", "_bin")):
            return 404, None
        if path.endswith("_raw"):
            assert headers["X-Shape"] == "360,640,3"
            assert len(body) == 360 * 640 * 3
        else:
            if transport == "legacy":
                body = base64.b64decode(json.loads(body)["image_b64"])
            decoded = cv2.imdecode(np.frombuffer(body, dtype=np.uint8), cv2.IMREAD_COLOR)
            assert decoded.shape == (360, 640, 3)
        return 200, {
            "detected": True,
            "point_norm": [781.25, 694.4],
            "bbox": [450, 200, 550, 300],
            "landmarks": [{"label": "doorway", "bbox": [106, 40, 210, 320]}],
            "values_lcr": [0.2, 0.8, 0.3],
        }

    monkeypatch.setattr(client, "_post_bytes_raw", post)
    if endpoint == "detect":
        detection = client.detect(image, "find chair")
    else:
        detection, values = client.detect_and_value(image, "find chair")
        assert values == (0.2, 0.8, 0.3)

    expected_paths = {
        "raw": [f"/{endpoint}_raw"],
        "jpeg": [f"/{endpoint}_bin"],
        "legacy": [f"/{endpoint}_raw", f"/{endpoint}_bin", f"/{endpoint}"],
    }
    assert paths == expected_paths[transport]
    assert detection is not None
    assert detection.object_point == (781.25, 694.4)
    assert detection.bbox == ((900, 401, 1100, 601) if wide else (450, 200, 550, 300))
    assert detection.landmarks[0]["bbox"] == ((212, 80, 420, 641) if wide else (106, 40, 210, 320))
