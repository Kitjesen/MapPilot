#!/usr/bin/env python3
"""Export DINOv2 ViT-S/14 backbone to a self-contained ONNX descriptor model."""

from __future__ import annotations

import argparse
import inspect
import json
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import timm
import torch


class DinoDescriptorWrapper(torch.nn.Module):
    """Wrap timm ViT backbone to output L2-normalized descriptors."""

    def __init__(self, backbone: torch.nn.Module) -> None:
        super().__init__()
        self.backbone = backbone

    def forward(self, image: torch.Tensor) -> torch.Tensor:
        features = self.backbone(image)
        return torch.nn.functional.normalize(features, p=2, dim=-1, eps=1e-12)


def _export_single_file_onnx(
    wrapper: torch.nn.Module,
    dummy: torch.Tensor,
    output_path: Path,
    opset: int,
) -> None:
    export_kwargs: dict[str, object] = {
        "opset_version": opset,
        "input_names": ["image"],
        "output_names": ["descriptor"],
        "do_constant_folding": True,
    }
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        export_kwargs["dynamo"] = False

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_onnx = Path(tmpdir) / output_path.name
        with torch.no_grad():
            torch.onnx.export(wrapper, dummy, str(tmp_onnx), **export_kwargs)
        model = onnx.load(str(tmp_onnx), load_external_data=True)
        onnx.checker.check_model(model)
        onnx.save_model(model, str(output_path), save_as_external_data=False)

    # Ensure no leftover sidecar files remain next to output_path.
    sidecar = Path(f"{output_path}.data")
    if sidecar.exists():
        sidecar.unlink()


def _verify_and_benchmark(
    wrapper: torch.nn.Module,
    output_path: Path,
    input_size: int,
    benchmark_iters: int,
) -> dict[str, float]:
    rng = np.random.default_rng(2026)
    test_np = rng.standard_normal((1, 3, input_size, input_size), dtype=np.float32)
    with torch.no_grad():
        ref_out = wrapper(torch.from_numpy(test_np)).cpu().numpy()[0]

    session = ort.InferenceSession(
        str(output_path), providers=["CPUExecutionProvider"]
    )
    in_meta = session.get_inputs()[0]
    out_meta = session.get_outputs()[0]
    if in_meta.name != "image" or list(in_meta.shape) != [1, 3, input_size, input_size]:
        raise RuntimeError(f"Unexpected ONNX input signature: {in_meta.name} {in_meta.shape}")
    if out_meta.name != "descriptor" or len(out_meta.shape) != 2 or out_meta.shape[0] != 1:
        raise RuntimeError(f"Unexpected ONNX output signature: {out_meta.name} {out_meta.shape}")

    ort_out = session.run(["descriptor"], {"image": test_np})[0][0]
    ref_norm = float(np.linalg.norm(ref_out))
    ort_norm = float(np.linalg.norm(ort_out))
    cosine = float(np.dot(ref_out, ort_out) / max(ref_norm * ort_norm, 1e-12))
    max_abs_diff = float(np.max(np.abs(ref_out - ort_out)))
    if cosine < 0.9999:
        raise RuntimeError(f"ONNX parity check failed: cosine={cosine:.6f} < 0.9999")
    if abs(ort_norm - 1.0) > 1e-4:
        raise RuntimeError(f"Descriptor is not unit-normalized: norm={ort_norm:.6f}")

    # Warmup + timed CPU inference.
    _ = session.run(["descriptor"], {"image": test_np})
    latencies_ms: list[float] = []
    for _ in range(max(1, benchmark_iters)):
        t0 = time.perf_counter()
        _ = session.run(["descriptor"], {"image": test_np})
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

    return {
        "dim": int(ort_out.shape[0]),
        "cosine_parity": cosine,
        "max_abs_diff": max_abs_diff,
        "ort_norm": ort_norm,
        "ort_cpu_mean_ms": float(np.mean(latencies_ms)),
        "ort_cpu_median_ms": float(np.median(latencies_ms)),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export DINOv2 ViT-S/14 to single-file ONNX")
    parser.add_argument(
        "--model-name",
        default="vit_small_patch14_dinov2.lvd142m",
        help="timm model name to export",
    )
    parser.add_argument(
        "--output",
        default="build/dino_vits14.onnx",
        help="Destination ONNX file path",
    )
    parser.add_argument("--input-size", type=int, default=336)
    parser.add_argument("--opset", type=int, default=17)
    parser.add_argument("--benchmark-iters", type=int, default=5)
    parser.add_argument("--skip-verify", action="store_true")
    args = parser.parse_args(argv)

    output_path = Path(args.output)
    backbone = timm.create_model(
        args.model_name,
        pretrained=True,
        num_classes=0,
        img_size=args.input_size,
    )
    backbone.eval()
    wrapper = DinoDescriptorWrapper(backbone).eval()

    dummy = torch.zeros((1, 3, args.input_size, args.input_size), dtype=torch.float32)
    _export_single_file_onnx(wrapper, dummy, output_path, args.opset)

    stats: dict[str, float | int] = {"dim": 384}
    if not args.skip_verify:
        stats = _verify_and_benchmark(wrapper, output_path, args.input_size, args.benchmark_iters)

    contract = {
        "schema": "lingtu.dino.onnx.v1",
        "model_name": args.model_name,
        "input_name": "image",
        "input_shape": [1, 3, args.input_size, args.input_size],
        "input_dtype": "float32",
        "normalization": {
            "color_space": "RGB",
            "scale": "1/255",
            "mean": [0.485, 0.456, 0.406],
            "std": [0.229, 0.224, 0.225],
        },
        "output_name": "descriptor",
        "output_shape": [1, int(stats["dim"])],
        "l2_normalized": True,
        "file_size_bytes": output_path.stat().st_size,
        **stats,
    }
    contract_path = Path(f"{output_path}.contract.json")
    contract_path.write_text(json.dumps(contract, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"onnx": str(output_path), "contract": str(contract_path), **contract}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
