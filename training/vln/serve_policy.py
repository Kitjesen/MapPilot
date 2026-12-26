"""Lightweight stdlib HTTP policy server matching LingTu's ``HTTPVLAPolicyClient`` contract.

Exposes ``POST /predict`` and ``GET /health`` over ``ThreadingHTTPServer`` (HTTP/1.1
keep-alive compatible) with zero ``torch`` dependency for ``--backend mock``, and
lazy GPU imports for ``--backend hf`` and ``--backend vllm_lightnav``.
"""

from __future__ import annotations

import argparse
import base64
import binascii
import io
import json
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Protocol

# Support direct invocation: `python training/vln/serve_policy.py ...`
_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

import numpy as np
from sim.tools.vln_sim.contracts import (
    DEFAULT_HORIZON,
    DEFAULT_VIDEO_FPS,
    EmbodimentSpec,
    PointingLabel,
    read_json,
    resolve_thunder_embodiment,
)
from training.vln.rvq import RVQTokenizer
from training.vln.slowfast import (
    DEFAULT_POSXY_AXIS_BINS,
    ParsedActionOutput,
    build_prompt,
    format_target_tokens,
    parse_model_output,
    sample_slowfast_history,
)


class PolicyBackend(Protocol):
    name: str

    def reset(self) -> None: ...

    def history_length(self) -> int: ...

    def predict(
        self,
        image_bytes: bytes,
        instruction: str,
        pose: list[float] | None,
        *,
        embodiment: EmbodimentSpec,
    ) -> dict[str, Any]: ...


def _norm_point_01(pt_1000: tuple[int, int] | None) -> list[float] | None:
    if pt_1000 is None:
        return None
    return [round(float(pt_1000[0]) / 1000.0, 4), round(float(pt_1000[1]) / 1000.0, 4)]


def _decoded_to_response(
    parsed: ParsedActionOutput,
    waypoints: np.ndarray,
    is_stop: bool,
    *,
    latency_ms: float,
    reason: str,
    confidence: float,
) -> dict[str, Any]:
    apos_state = parsed.pointing.apos_state
    is_wait = apos_state == "pwait"
    stop_flag = bool(is_stop or apos_state == "pstop")
    obj_pt = _norm_point_01(parsed.pointing.opos_xy) if parsed.pointing.opos_visible else None
    aff_pt = _norm_point_01(parsed.pointing.apos_xy)
    target_visible = bool(parsed.pointing.opos_visible and obj_pt is not None)
    return {
        "target_visible": target_visible,
        "object_point": obj_pt,
        "affordance_point": aff_pt,
        "waypoints": [[round(float(x), 5), round(float(y), 5), round(float(th), 5)] for x, y, th in waypoints],
        "is_stop": stop_flag,
        "is_wait": is_wait,
        "apos_state": apos_state,
        "rvq_codes": parsed.rvq_codes,
        "confidence": round(float(confidence), 4),
        "latency_ms": round(float(latency_ms), 3),
        "reason": str(reason)[:120],
    }


class _FrameHistoryBuffer:
    """Thread-safe rolling episode frame buffer for SlowFast sampling."""

    def __init__(self, max_frames: int = 1200, dt_s: float = 1.0 / DEFAULT_VIDEO_FPS) -> None:
        self._max_frames = max(2, int(max_frames))
        self._dt_s = float(dt_s)
        self._lock = threading.Lock()
        self._frames: list[bytes] = []
        self._timestamps: list[float] = []

    def reset(self) -> None:
        with self._lock:
            self._frames.clear()
            self._timestamps.clear()

    def length(self) -> int:
        with self._lock:
            return len(self._frames)

    def append_and_sample(self, image_bytes: bytes) -> tuple[list[bytes], list[Any]]:
        with self._lock:
            now = time.monotonic()
            if not self._timestamps:
                ts = 0.0
            else:
                ts = self._timestamps[-1] + max(1e-3, min(1.0, now - self._timestamps[-1]))
            self._frames.append(image_bytes)
            self._timestamps.append(ts)
            if len(self._frames) > self._max_frames:
                self._frames.pop(0)
                self._timestamps.pop(0)
            frames_copy = list(self._frames)
            ts_copy = list(self._timestamps)

        segments = sample_slowfast_history(
            len(frames_copy) - 1,
            dt_s=self._dt_s,
            timestamps_s=ts_copy,
        )
        return frames_copy, segments


class MockPolicyBackend:
    """Deterministic pure-NumPy backend for local smoke tests and closed-loop CI."""

    name = "mock"

    def __init__(
        self,
        *,
        rvq: RVQTokenizer | None = None,
        posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
        horizon: int = DEFAULT_HORIZON,
        dt_s: float = 1.0 / DEFAULT_VIDEO_FPS,
    ) -> None:
        self.rvq = rvq
        self.posxy_axis_bins = int(posxy_axis_bins)
        self.horizon = int(rvq.manifest.horizon if rvq is not None else horizon)
        self.dt_s = float(rvq.manifest.dt_s if rvq is not None else dt_s)
        self._history = _FrameHistoryBuffer(dt_s=self.dt_s)

    def reset(self) -> None:
        self._history.reset()

    def history_length(self) -> int:
        return self._history.length()

    def predict(
        self,
        image_bytes: bytes,
        instruction: str,
        pose: list[float] | None,
        *,
        embodiment: EmbodimentSpec,
    ) -> dict[str, Any]:
        t0 = time.monotonic()
        _, segments = self._history.append_and_sample(image_bytes)
        text_l = instruction.lower()

        if "wait" in text_l:
            pointing = PointingLabel(apos_state="pwait", opos_visible=False)
            waypoints = np.zeros((self.horizon, 3), dtype=np.float64)
            is_stop = True
            reason = "mock_wait"
        elif "stop" in text_l and "don't stop" not in text_l and "do not stop" not in text_l:
            pointing = PointingLabel(apos_state="pstop", opos_xy=(505, 485), opos_visible=True)
            waypoints = np.zeros((self.horizon, 3), dtype=np.float64)
            is_stop = True
            reason = "mock_stop"
        else:
            step_x = min(0.08, embodiment.max_lin_vel_mps * self.dt_s * 0.5)
            yaw_bias = 0.015 if "left" in text_l else (-0.015 if "right" in text_l else 0.0)
            steps = np.arange(1, self.horizon + 1, dtype=np.float64)
            waypoints = np.stack(
                [step_x * steps, 0.5 * yaw_bias * step_x * steps * steps, yaw_bias * steps],
                axis=-1,
            )
            pointing = PointingLabel(
                apos_xy=(505, 625),
                opos_xy=(515, 425),
                opos_visible=True,
            )
            is_stop = False
            reason = f"mock_lightnav(segs={len(segments)})"

        if self.rvq is not None:
            codes = self.rvq.encode(waypoints, is_stop=is_stop, prior=embodiment)
            token_text = format_target_tokens(
                pointing, codes, posxy_axis_bins=self.posxy_axis_bins
            )
            parsed = parse_model_output(
                token_text,
                posxy_axis_bins=self.posxy_axis_bins,
                levels=self.rvq.manifest.levels,
            )
            waypoints, is_stop = self.rvq.decode(
                parsed.rvq_codes or codes,
                prior=embodiment,
            )
        else:
            parsed = ParsedActionOutput(pointing=pointing, rvq_codes=[0, 0, 0] if is_stop else [1, 0, 0])

        lat_ms = (time.monotonic() - t0) * 1000.0
        return _decoded_to_response(
            parsed,
            waypoints,
            is_stop,
            latency_ms=lat_ms,
            reason=reason,
            confidence=0.92 if parsed.pointing.opos_visible else 0.75,
        )


def _load_checkpoint_meta(checkpoint_dir: Path) -> tuple[RVQTokenizer, int]:
    eval_cfg_path = checkpoint_dir / "eval_config.json"
    pos_bins = DEFAULT_POSXY_AXIS_BINS
    tok_dir = checkpoint_dir / "action_tokenizer"
    if eval_cfg_path.is_file():
        cfg = read_json(eval_cfg_path)
        pos_bins = int(cfg.get("posxy_axis_bins", DEFAULT_POSXY_AXIS_BINS))
        tok_dir = checkpoint_dir / str(cfg.get("action_tokenizer_dir", "action_tokenizer"))
    return RVQTokenizer.load(tok_dir), pos_bins


class HFPolicyBackend:
    """HuggingFace Transformers GPU backend (lazy ``torch`` / ``transformers`` import)."""

    name = "hf"

    def __init__(self, checkpoint_dir: Path, *, max_new_tokens: int = 16) -> None:
        import torch
        from transformers import AutoModelForImageTextToText, AutoProcessor

        self.rvq, self.posxy_axis_bins = _load_checkpoint_meta(Path(checkpoint_dir))
        self._max_new_tokens = int(max_new_tokens)
        self._history = _FrameHistoryBuffer(dt_s=self.rvq.manifest.dt_s)
        self._processor = AutoProcessor.from_pretrained(str(checkpoint_dir), trust_remote_code=True)
        self._model = AutoModelForImageTextToText.from_pretrained(
            str(checkpoint_dir),
            torch_dtype=torch.bfloat16 if torch.cuda.is_available() else torch.float32,
            device_map="auto" if torch.cuda.is_available() else None,
            trust_remote_code=True,
        )
        self._model.eval()
        self._torch = torch
        self._infer_lock = threading.Lock()

    def reset(self) -> None:
        self._history.reset()

    def history_length(self) -> int:
        return self._history.length()

    def predict(
        self,
        image_bytes: bytes,
        instruction: str,
        pose: list[float] | None,
        *,
        embodiment: EmbodimentSpec,
    ) -> dict[str, Any]:
        from PIL import Image

        t0 = time.monotonic()
        frames_raw, segments = self._history.append_and_sample(image_bytes)
        prompt = build_prompt(instruction, embodiment, segments)
        pil_frames = [
            Image.open(io.BytesIO(frames_raw[idx])).convert("RGB")
            for seg in segments
            for idx in seg.frame_indices
        ]

        with self._infer_lock, self._torch.inference_mode():
            inputs = self._processor(text=[prompt], videos=[pil_frames], return_tensors="pt")
            inputs = {k: v.to(self._model.device) for k, v in inputs.items()}
            gen_ids = self._model.generate(
                **inputs,
                max_new_tokens=self._max_new_tokens,
                do_sample=False,
            )
            prompt_len = int(inputs["input_ids"].shape[1])
            gen_text = self._processor.tokenizer.decode(
                gen_ids[0, prompt_len:],
                skip_special_tokens=False,
            )

        parsed = parse_model_output(
            gen_text,
            posxy_axis_bins=self.posxy_axis_bins,
            levels=self.rvq.manifest.levels,
        )
        codes = parsed.rvq_codes or list(self.rvq.manifest.stop_codes)
        waypoints, is_stop = self.rvq.decode(codes, prior=embodiment)
        lat_ms = (time.monotonic() - t0) * 1000.0
        return _decoded_to_response(
            parsed,
            waypoints,
            is_stop,
            latency_ms=lat_ms,
            reason="hf_lightnav",
            confidence=0.90 if parsed.rvq_codes is not None else 0.25,
        )


class VLLMLightNavBackend:
    """vLLM serving backend supporting remote OpenAI-compatible URL or in-process ``vllm.LLM``."""

    name = "vllm_lightnav"

    def __init__(
        self,
        checkpoint_dir: Path,
        *,
        vllm_url: str | None = None,
        max_new_tokens: int = 16,
    ) -> None:
        self.rvq, self.posxy_axis_bins = _load_checkpoint_meta(Path(checkpoint_dir))
        self._max_new_tokens = int(max_new_tokens)
        self._history = _FrameHistoryBuffer(dt_s=self.rvq.manifest.dt_s)
        self._vllm_url = vllm_url.rstrip("/") if vllm_url else None
        self._model_name = Path(checkpoint_dir).as_posix()
        self._llm: Any = None
        self._sampling: Any = None

        if self._vllm_url is None:
            from vllm import LLM, SamplingParams

            self._llm = LLM(model=str(checkpoint_dir), trust_remote_code=True)
            self._sampling = SamplingParams(temperature=0.0, max_tokens=self._max_new_tokens)

    def reset(self) -> None:
        self._history.reset()

    def history_length(self) -> int:
        return self._history.length()

    def predict(
        self,
        image_bytes: bytes,
        instruction: str,
        pose: list[float] | None,
        *,
        embodiment: EmbodimentSpec,
    ) -> dict[str, Any]:
        t0 = time.monotonic()
        frames_raw, segments = self._history.append_and_sample(image_bytes)
        prompt = build_prompt(instruction, embodiment, segments)

        if self._vllm_url is not None:
            payload = json.dumps(
                {
                    "model": self._model_name,
                    "prompt": prompt,
                    "max_tokens": self._max_new_tokens,
                    "temperature": 0.0,
                }
            ).encode("utf-8")
            req = urllib.request.Request(
                f"{self._vllm_url}/v1/completions",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=15.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            gen_text = str(data["choices"][0]["text"])
        else:
            from PIL import Image

            pil_frames = [
                Image.open(io.BytesIO(frames_raw[idx])).convert("RGB")
                for seg in segments
                for idx in seg.frame_indices
            ]
            outputs = self._llm.generate(
                {"prompt": prompt, "multi_modal_data": {"video": pil_frames}},
                sampling_params=self._sampling,
            )
            gen_text = str(outputs[0].outputs[0].text)

        parsed = parse_model_output(
            gen_text,
            posxy_axis_bins=self.posxy_axis_bins,
            levels=self.rvq.manifest.levels,
        )
        codes = parsed.rvq_codes or list(self.rvq.manifest.stop_codes)
        waypoints, is_stop = self.rvq.decode(codes, prior=embodiment)
        lat_ms = (time.monotonic() - t0) * 1000.0
        return _decoded_to_response(
            parsed,
            waypoints,
            is_stop,
            latency_ms=lat_ms,
            reason="vllm_lightnav",
            confidence=0.90 if parsed.rvq_codes is not None else 0.25,
        )


def _decode_image_b64(raw_b64: str) -> bytes:
    if not isinstance(raw_b64, str) or not raw_b64.strip():
        raise ValueError("image_b64 must be a non-empty base64 string")
    payload = raw_b64.split(",", 1)[-1] if raw_b64.startswith("data:") else raw_b64
    try:
        decoded = base64.b64decode(payload, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise ValueError("invalid base64 image_b64") from exc
    if not decoded:
        raise ValueError("decoded image_b64 is empty")
    return decoded


def create_policy_server(
    host: str,
    port: int,
    backend: PolicyBackend,
    *,
    default_embodiment: EmbodimentSpec | None = None,
) -> ThreadingHTTPServer:
    """Create a keep-alive HTTP/1.1 ``ThreadingHTTPServer`` serving ``POST /predict``."""
    embod_default = default_embodiment or resolve_thunder_embodiment()

    class _PolicyHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, status: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path.rstrip("/") == "/health":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "backend": backend.name,
                        "history_len": backend.history_length(),
                    },
                )
                return
            self._send_json(404, {"error": f"unknown route: {self.path}"})

        def do_POST(self) -> None:
            route = self.path.rstrip("/")
            if route == "/reset":
                backend.reset()
                self._send_json(200, {"ok": True, "history_len": 0})
                return
            if route != "/predict":
                self._send_json(404, {"error": f"unknown route: {self.path}"})
                return

            try:
                content_len = int(self.headers.get("Content-Length", "0"))
                if content_len <= 0 or content_len > 32 * 1024 * 1024:
                    raise ValueError(f"invalid Content-Length: {content_len}")
                raw_body = self.rfile.read(content_len)
                req = json.loads(raw_body.decode("utf-8"))
                if not isinstance(req, dict):
                    raise ValueError("JSON body must be an object")

                if bool(req.get("reset", False)):
                    backend.reset()

                image_bytes = _decode_image_b64(str(req.get("image_b64", "")))
                instruction = str(req.get("instruction", "")).strip()
                if not instruction:
                    raise ValueError("instruction must be non-empty")

                pose_raw = req.get("pose")
                pose: list[float] | None = None
                if isinstance(pose_raw, (list, tuple)) and len(pose_raw) >= 3:
                    pose = [float(v) for v in pose_raw[:4]]

                embod_raw = req.get("embodiment")
                embod = (
                    EmbodimentSpec.from_dict(embod_raw)
                    if isinstance(embod_raw, dict)
                    else embod_default
                )
            except (ValueError, json.JSONDecodeError, KeyError, TypeError) as exc:
                self._send_json(400, {"error": str(exc)})
                return

            result = backend.predict(image_bytes, instruction, pose, embodiment=embod)
            self._send_json(200, result)

    return ThreadingHTTPServer((host, int(port)), _PolicyHandler)


def build_backend(
    backend_name: str,
    *,
    checkpoint_dir: Path | None = None,
    rvq_bundle: Path | None = None,
    vllm_url: str | None = None,
) -> PolicyBackend:
    if backend_name == "mock":
        rvq = RVQTokenizer.load(rvq_bundle) if rvq_bundle is not None else None
        return MockPolicyBackend(rvq=rvq)
    if checkpoint_dir is None:
        raise ValueError(f"--checkpoint-dir is required for backend {backend_name!r}")
    if backend_name == "hf":
        return HFPolicyBackend(checkpoint_dir)
    if backend_name == "vllm_lightnav":
        return VLLMLightNavBackend(checkpoint_dir, vllm_url=vllm_url)
    raise ValueError(f"unsupported backend: {backend_name!r}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="LingTu LightNav-0.5 VLN HTTP policy server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--backend", choices=("mock", "hf", "vllm_lightnav"), default="mock")
    parser.add_argument("--checkpoint-dir", default=None, help="SFT/GRPO checkpoint dir (hf/vllm)")
    parser.add_argument("--rvq-bundle", default=None, help="Optional RVQ bundle for mock backend")
    parser.add_argument("--vllm-url", default=None, help="Optional external vLLM OpenAI server URL")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    ns = parse_args(argv)
    backend = build_backend(
        ns.backend,
        checkpoint_dir=Path(ns.checkpoint_dir) if ns.checkpoint_dir else None,
        rvq_bundle=Path(ns.rvq_bundle) if ns.rvq_bundle else None,
        vllm_url=ns.vllm_url,
    )
    server = create_policy_server(ns.host, ns.port, backend)
    actual_host, actual_port = server.server_address[:2]
    print(f"Serving VLN policy backend={backend.name} on http://{actual_host}:{actual_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
