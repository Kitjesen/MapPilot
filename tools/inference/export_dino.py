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


def decompose_layer_norm(model, target_opset: int = 14) -> int:
    """Replace opset-17 LayerNormalization nodes with TRT 8.5 compatible primitive ops."""
    import onnx
    from onnx import helper, numpy_helper

    new_nodes = []
    decomposed = 0
    for node in model.graph.node:
        if node.op_type != "LayerNormalization":
            new_nodes.append(node)
            continue
        decomposed += 1
        pfx = f"ln_decomp_{decomposed}"
        x = node.input[0]
        scale = node.input[1]
        bias = node.input[2] if len(node.input) > 2 and node.input[2] else None
        y = node.output[0]
        axis = -1
        eps = 1e-5
        for attr in node.attribute:
            if attr.name == "axis":
                axis = int(attr.i)
            elif attr.name == "epsilon":
                eps = float(attr.f)

        eps_name = f"{pfx}_eps"
        model.graph.initializer.append(
            numpy_helper.from_array(np.array(eps, dtype=np.float32), name=eps_name)
        )
        mean_out = f"{pfx}_mean"
        diff_out = f"{pfx}_diff"
        sq_out = f"{pfx}_sq"
        var_out = f"{pfx}_var"
        var_eps = f"{pfx}_var_eps"
        std_out = f"{pfx}_std"
        norm_out = f"{pfx}_norm"
        scaled_out = f"{pfx}_scaled" if bias else y

        new_nodes.extend(
            [
                helper.make_node("ReduceMean", [x], [mean_out], axes=[axis], keepdims=1, name=f"{pfx}_rm1"),
                helper.make_node("Sub", [x, mean_out], [diff_out], name=f"{pfx}_sub"),
                helper.make_node("Mul", [diff_out, diff_out], [sq_out], name=f"{pfx}_sq"),
                helper.make_node("ReduceMean", [sq_out], [var_out], axes=[axis], keepdims=1, name=f"{pfx}_rm2"),
                helper.make_node("Add", [var_out, eps_name], [var_eps], name=f"{pfx}_add_eps"),
                helper.make_node("Sqrt", [var_eps], [std_out], name=f"{pfx}_sqrt"),
                helper.make_node("Div", [diff_out, std_out], [norm_out], name=f"{pfx}_div"),
                helper.make_node("Mul", [norm_out, scale], [scaled_out], name=f"{pfx}_mul"),
            ]
        )
        if bias:
            new_nodes.append(helper.make_node("Add", [scaled_out, bias], [y], name=f"{pfx}_add_bias"))

    del model.graph.node[:]
    model.graph.node.extend(new_nodes)
    for imp in model.opset_import:
        if imp.domain in ("", "ai.onnx") and imp.version > target_opset:
            imp.version = target_opset
    onnx.checker.check_model(model)
    return decomposed


def _make_wrapper(backbone):
    import torch

    class DinoDescriptorWrapper(torch.nn.Module):
        """Wrap timm ViT backbone to output L2-normalized descriptors."""

        def __init__(self, net: torch.nn.Module) -> None:
            super().__init__()
            self.backbone = net

        def forward(self, image: torch.Tensor) -> torch.Tensor:
            features = self.backbone(image)
            return torch.nn.functional.normalize(features, p=2, dim=-1, eps=1e-12)

    return DinoDescriptorWrapper(backbone).eval()


def _export_single_file_onnx(
    wrapper,
    dummy,
    output_path: Path,
    opset: int,
    *,
    decompose_ln: bool = True,
    dynamic_batch: bool = False,
) -> int:
    import onnx
    import torch

    # Export with opset >= 17 when decomposing LayerNorm so PyTorch produces clean LN nodes first,
    # then rewrite them into opset-14 primitives compatible with TensorRT 8.5.x (JetPack 5).
    export_opset = max(opset, 17) if decompose_ln else opset
    export_kwargs: dict[str, object] = {
        "opset_version": export_opset,
        "input_names": ["image"],
        "output_names": ["descriptor"],
        "do_constant_folding": True,
    }
    if dynamic_batch:
        export_kwargs["dynamic_axes"] = {
            "image": {0: "batch"},
            "descriptor": {0: "batch"},
        }
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        export_kwargs["dynamo"] = False

    output_path.parent.mkdir(parents=True, exist_ok=True)
    decomposed = 0
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_onnx = Path(tmpdir) / output_path.name
        with torch.no_grad():
            torch.onnx.export(wrapper, dummy, str(tmp_onnx), **export_kwargs)
        model = onnx.load(str(tmp_onnx), load_external_data=True)
        if decompose_ln:
            decomposed = decompose_layer_norm(model, target_opset=min(opset, 14))
        else:
            onnx.checker.check_model(model)
        onnx.save_model(model, str(output_path), save_as_external_data=False)

    # Ensure no leftover sidecar files remain next to output_path.
    sidecar = Path(f"{output_path}.data")
    if sidecar.exists():
        sidecar.unlink()
    return decomposed


def _verify_and_benchmark(
    wrapper,
    output_path: Path,
    input_size: int,
    benchmark_iters: int,
    *,
    max_batch: int = 1,
) -> dict[str, float]:
    import onnxruntime as ort
    import torch

    dynamic_batch = max_batch > 1
    rng = np.random.default_rng(2026)
    session = ort.InferenceSession(
        str(output_path), providers=["CPUExecutionProvider"]
    )
    in_meta = session.get_inputs()[0]
    out_meta = session.get_outputs()[0]
    in_shape = list(in_meta.shape)
    out_shape = list(out_meta.shape)
    expected_tail = [3, input_size, input_size]
    if in_meta.name != "image" or len(in_shape) != 4 or in_shape[1:] != expected_tail:
        raise RuntimeError(f"Unexpected ONNX input signature: {in_meta.name} {in_meta.shape}")
    if not dynamic_batch and in_shape[0] != 1:
        raise RuntimeError(f"Unexpected static ONNX batch dim: {in_meta.shape}")
    if out_meta.name != "descriptor" or len(out_shape) != 2:
        raise RuntimeError(f"Unexpected ONNX output signature: {out_meta.name} {out_meta.shape}")
    if not dynamic_batch and out_shape[0] != 1:
        raise RuntimeError(f"Unexpected static ONNX output batch dim: {out_meta.shape}")

    check_batches = [1, min(4, max_batch)] if dynamic_batch else [1]
    min_cosine = 1.0
    max_abs_diff = 0.0
    ort_norm = 1.0
    dim = 384
    test_b1 = None
    for b in check_batches:
        test_np = rng.standard_normal((b, 3, input_size, input_size), dtype=np.float32)
        if b == 1:
            test_b1 = test_np
        with torch.no_grad():
            ref_out = wrapper(torch.from_numpy(test_np)).cpu().numpy()
        ort_out = session.run(["descriptor"], {"image": test_np})[0]
        if ort_out.shape != ref_out.shape:
            raise RuntimeError(f"ONNX batch={b} shape mismatch: {ort_out.shape} != {ref_out.shape}")
        dim = int(ort_out.shape[1])
        for row in range(b):
            r_norm = float(np.linalg.norm(ref_out[row]))
            o_norm = float(np.linalg.norm(ort_out[row]))
            cos = float(np.dot(ref_out[row], ort_out[row]) / max(r_norm * o_norm, 1e-12))
            diff = float(np.max(np.abs(ref_out[row] - ort_out[row])))
            min_cosine = min(min_cosine, cos)
            max_abs_diff = max(max_abs_diff, diff)
            ort_norm = o_norm
            if cos < 0.9999:
                raise RuntimeError(f"ONNX parity check failed (batch={b}, row={row}): cosine={cos:.6f} < 0.9999")
            if abs(o_norm - 1.0) > 1e-4:
                raise RuntimeError(f"Descriptor is not unit-normalized: norm={o_norm:.6f}")

    # Warmup + timed CPU inference (batch=1).
    assert test_b1 is not None
    _ = session.run(["descriptor"], {"image": test_b1})
    latencies_ms: list[float] = []
    for _ in range(max(1, benchmark_iters)):
        t0 = time.perf_counter()
        _ = session.run(["descriptor"], {"image": test_b1})
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

    return {
        "dim": dim,
        "cosine_parity": min_cosine,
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
    parser.add_argument("--input-size", type=int, default=224)
    parser.add_argument(
        "--max-batch",
        type=int,
        default=8,
        help="Export dynamic batch axis up to max-batch (set 1 for legacy static batch=1)",
    )
    parser.add_argument("--opset", type=int, default=14)
    parser.add_argument(
        "--no-decompose-layernorm",
        action="store_true",
        help="Keep opset-17 LayerNormalization nodes (unsupported by TensorRT 8.5)",
    )
    parser.add_argument(
        "--from-onnx",
        default="",
        help="Decompose LayerNormalization in an existing ONNX file without PyTorch/timm",
    )
    parser.add_argument("--benchmark-iters", type=int, default=5)
    parser.add_argument("--skip-verify", action="store_true")
    args = parser.parse_args(argv)

    output_path = Path(args.output)
    decompose_ln = not args.no_decompose_layernorm
    max_batch = max(1, int(args.max_batch))
    dynamic_batch = max_batch > 1

    if args.from_onnx:
        import onnx

        src_path = Path(args.from_onnx)
        model = onnx.load(str(src_path), load_external_data=True)
        decomposed = decompose_layer_norm(model, target_opset=min(args.opset, 14))
        output_path.parent.mkdir(parents=True, exist_ok=True)
        onnx.save_model(model, str(output_path), save_as_external_data=False)
        print(
            json.dumps(
                {
                    "source": str(src_path),
                    "onnx": str(output_path),
                    "opset": min(args.opset, 14),
                    "decomposed_layernorm": decomposed,
                    "file_size_bytes": output_path.stat().st_size,
                },
                indent=2,
            )
        )
        return 0

    import timm
    import torch

    backbone = timm.create_model(
        args.model_name,
        pretrained=True,
        num_classes=0,
        img_size=args.input_size,
    )
    backbone.eval()
    wrapper = _make_wrapper(backbone)

    dummy = torch.zeros((1, 3, args.input_size, args.input_size), dtype=torch.float32)
    decomposed = _export_single_file_onnx(
        wrapper,
        dummy,
        output_path,
        args.opset,
        decompose_ln=decompose_ln,
        dynamic_batch=dynamic_batch,
    )

    stats: dict[str, float | int] = {"dim": 384}
    if not args.skip_verify:
        stats = _verify_and_benchmark(
            wrapper,
            output_path,
            args.input_size,
            args.benchmark_iters,
            max_batch=max_batch,
        )

    batch_dim: int | str = "batch" if dynamic_batch else 1
    contract = {
        "schema": "lingtu.dino.onnx.v2" if dynamic_batch else "lingtu.dino.onnx.v1",
        "model_name": args.model_name,
        "opset": min(args.opset, 14) if decompose_ln else args.opset,
        "decomposed_layernorm": decomposed,
        "input_name": "image",
        "input_shape": [batch_dim, 3, args.input_size, args.input_size],
        "max_batch": max_batch,
        "input_dtype": "float32",
        "normalization": {
            "color_space": "RGB",
            "scale": "1/255",
            "mean": [0.485, 0.456, 0.406],
            "std": [0.229, 0.224, 0.225],
        },
        "output_name": "descriptor",
        "output_shape": [batch_dim, int(stats["dim"])],
        "l2_normalized": True,
        "trtexec_shapes": (
            f"--minShapes=image:1x3x{args.input_size}x{args.input_size} "
            f"--optShapes=image:4x3x{args.input_size}x{args.input_size} "
            f"--maxShapes=image:{max_batch}x3x{args.input_size}x{args.input_size}"
            if dynamic_batch
            else ""
        ),
        "file_size_bytes": output_path.stat().st_size,
        **stats,
    }
    contract_path = Path(f"{output_path}.contract.json")
    contract_path.write_text(json.dumps(contract, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"onnx": str(output_path), "contract": str(contract_path), **contract}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
