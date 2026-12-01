"""Unit tests for ROAM VLM + SAN terrain adapter."""

from __future__ import annotations

import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import threading

import numpy as np
from PIL import Image
import pytest

from perception.roam_terrain import (
    RoamSanClient,
    RoamTerrainPipeline,
    RoamVlmConfig,
    RoamVlmLabeler,
    parse_vlm_labels_json,
)


def test_parse_vlm_labels_json_handles_fences_and_clamps() -> None:
    raw = """Here is the terrain analysis:
```json
{
  "description": "Paved road with a puddle",
  "labels": {
    "Paved Road": {"risk": -0.1, "steppable": 1.2, "preferred_area": 1.0},
    "water puddle!": {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0},
    "other": {"risk": 0.5, "steppable": 0.5, "preferred_area": 0.0}
  }
}
```
"""
    desc, labels = parse_vlm_labels_json(raw)
    assert desc == "Paved road with a puddle"
    assert set(labels.keys()) == {"paved_road", "water_puddle"}
    assert labels["paved_road"] == {"risk": 0.0, "steppable": 1.0, "preferred_area": 1.0}
    assert labels["water_puddle"] == {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0}


def test_parse_vlm_labels_json_rejects_empty() -> None:
    with pytest.raises(ValueError):
        parse_vlm_labels_json('{"description": "nothing", "labels": {}}')


def test_roam_pipeline_vlm_san_rgbd_roundtrip() -> None:
    seen: dict[str, object] = {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self) -> None:
            raw = json.dumps({"ok": True, "model": "mock-san"}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_POST(self) -> None:
            n = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(n).decode("utf-8"))
            if self.path.endswith("/chat/completions"):
                calls = int(seen.get("vlm_attempts", 0)) + 1
                seen["vlm_attempts"] = calls
                if calls == 1:
                    err_raw = json.dumps({"error": {"message": "overloaded"}}).encode("utf-8")
                    self.send_response(429)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(err_raw)))
                    self.end_headers()
                    self.wfile.write(err_raw)
                    return
                seen["vlm_model"] = body["model"]
                assert "thinking" not in body
                assert "temperature" not in body
                assert body.get("reasoning_effort") == "low"
                resp_obj = {
                    "choices": [
                        {
                            "message": {
                                "content": json.dumps(
                                    {
                                        "description": "road with puddle",
                                        "labels": {
                                            "dirt_trail": {"risk": 0.05, "steppable": 1.0, "preferred_area": 1.0},
                                            "water_puddle": {"risk": 0.95, "steppable": 0.0, "preferred_area": 0.0},
                                        },
                                    }
                                )
                            }
                        }
                    ]
                }
            else:
                seen["san_labels"] = sorted(body["labels"].keys())
                ch = np.zeros((8, 8, 3), dtype=np.uint8)
                ch[:, :, 0] = 240  # risk
                ch[:, :, 1] = 10   # steppable
                ch[:, :, 2] = 5    # preferred
                ch_buf = io.BytesIO()
                Image.fromarray(ch, mode="RGB").save(ch_buf, format="PNG")

                arg = np.ones((8, 8), dtype=np.uint8)
                arg_buf = io.BytesIO()
                Image.fromarray(arg, mode="L").save(arg_buf, format="PNG")
                resp_obj = {
                    "ok": True,
                    "vocab": ["dirt trail", "water puddle", "other"],
                    "argmax_pct": {"dirt trail": 0.0, "water puddle": 100.0, "other": 0.0},
                    "max_probs": {"dirt trail": 0.05, "water puddle": 0.95, "other": 0.0},
                    "infer_ms": 12.5,
                    "channels_png_b64": base64.b64encode(ch_buf.getvalue()).decode("ascii"),
                    "argmax_png_b64": base64.b64encode(arg_buf.getvalue()).decode("ascii"),
                }
            raw = json.dumps(resp_obj).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        base = f"http://127.0.0.1:{port}"
        cfg = RoamVlmConfig(base_url=base, api_key="test-key", retry_backoff_s=0.01)
        assert cfg.model == "kimi-k3.1-pro"
        vlm = RoamVlmLabeler(cfg)
        san = RoamSanClient(base_url=base, softmax_temperature=0.15)
        assert san.health()["ok"] is True

        pipe = RoamTerrainPipeline(vlm=vlm, san=san)
        rgb = np.full((8, 8, 3), 120, dtype=np.uint8)
        depth = np.full((8, 8), 3.0, dtype=np.float64)
        K = np.array([[100.0, 0.0, 4.0], [0.0, 100.0, 4.0], [0.0, 0.0, 1.0]])
        cam_to_world = np.array(
            [
                [0.0, 0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, -1.0, 0.0, 0.2],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        res, samples = pipe.process_rgbd_frame(rgb, depth, K, cam_to_world, stride=2, publish=False)
        assert seen["vlm_attempts"] == 2
        assert seen["vlm_model"] == "kimi-k3.1-pro"
        assert seen["san_labels"] == ["dirt trail", "water puddle"]
        assert res.vocab == ["dirt trail", "water puddle", "other"]
        assert len(samples) == 16
        assert all(s.risk == 240 and s.steppable == 10 for s in samples)
        assert pipe.vlm_calls == 1

        # Second frame reuses cached VLM labels without extra VLM call.
        _, samples2 = pipe.process_rgbd_frame(rgb, depth, K, cam_to_world, stride=4, publish=False)
        assert pipe.vlm_calls == 1
        assert len(samples2) == 4
    finally:
        srv.shutdown()
        srv.server_close()
