#!/usr/bin/env python3
"""Check and benchmark optional Depth Anything V2 ONNX model for GlassRecon on Orin NX."""

from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

DEFAULT_MODEL = "/var/lib/lingtu/models/depth_anything_v2_vits.onnx"
PREFERRED_PROVIDERS = (
    "TensorrtExecutionProvider",
    "CUDAExecutionProvider",
    "CPUExecutionProvider",
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify GlassRecon ONNX depth prior setup.")
    parser.add_argument(
        "--model",
        default=os.getenv("LINGTU_GLASS_DEPTH_MODEL", "").strip() or DEFAULT_MODEL,
        help=f"Path to ONNX model (default: {DEFAULT_MODEL})",
    )
    parser.add_argument("--runs", type=int, default=5, help="Timed inference iterations.")
    args = parser.parse_args()

    model_path = Path(args.model)
    mask_model_raw = os.getenv("LINGTU_GLASS_MASK_MODEL", "").strip()
    trt_cache = Path(os.getenv("LINGTU_TRT_CACHE_DIR", "").strip() or "/var/lib/lingtu/trt_cache")
    print(f"model_path: {model_path}")
    print(f"model_exists: {model_path.is_file()}")
    print(f"mask_model_path: {mask_model_raw or '<unset>'}")
    print(f"mask_model_exists: {bool(mask_model_raw and Path(mask_model_raw).is_file())}")
    print(f"trt_cache_dir: {trt_cache} (exists={trt_cache.is_dir()})")

    try:
        import onnxruntime as ort  # type: ignore[import-not-found]
    except Exception as exc:
        print(f"onnxruntime: unavailable ({exc})")
        print("Fallback: LingTu runs zero-model RGB-D depth-hole + LiDAR penetration automatically.")
        return 0 if not model_path.is_file() else 1

    avail = ort.get_available_providers()
    active = [p for p in PREFERRED_PROVIDERS if p in avail]
    print(f"available_providers: {avail}")
    print(f"selected_providers: {active or avail}")

    if not model_path.is_file():
        print(
            "\nModel file missing. Copy/export Depth Anything V2 Small (ONNX, e.g. 518x518 fp16/fp32) to:\n"
            f"  {model_path}\n"
            "or point LINGTU_GLASS_DEPTH_MODEL=/path/to/model.onnx in the Host service environment.\n"
            "Without this model, LingTu still runs zero-model RGB-D depth-hole + LiDAR validation."
        )
        return 0

    import numpy as np

    sess = ort.InferenceSession(str(model_path), providers=active or None)
    inp = sess.get_inputs()[0]
    shape = inp.shape
    h = int(shape[2]) if len(shape) == 4 and isinstance(shape[2], int) else 518
    w = int(shape[3]) if len(shape) == 4 and isinstance(shape[3], int) else 518
    print(f"session_providers: {sess.get_providers()}")
    print(f"input: {inp.name} shape={shape} (bench {w}x{h})")

    blob = np.random.default_rng(0).random((1, 3, h, w), dtype=np.float32)
    sess.run(None, {inp.name: blob})  # warmup
    t_ms = []
    for _ in range(max(1, args.runs)):
        t0 = time.perf_counter()
        sess.run(None, {inp.name: blob})
        t_ms.append((time.perf_counter() - t0) * 1e3)
    t_ms.sort()
    p50 = t_ms[len(t_ms) // 2]
    print(f"latency_ms: min={t_ms[0]:.1f} p50={p50:.1f} max={t_ms[-1]:.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
