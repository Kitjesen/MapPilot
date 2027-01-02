"""Verify LayerNormalization decomposition for TensorRT 8.5 ONNX export."""

from __future__ import annotations

import numpy as np
import pytest

from tools.inference.export_dino import decompose_layer_norm, main as export_dino_main


# Verify opset-17 LayerNormalization is replaced with opset-14 primitives cleanly.
def test_decompose_layer_norm_opset14(tmp_path):
    onnx = pytest.importorskip("onnx")
    from onnx import TensorProto, helper, numpy_helper

    x_vi = helper.make_tensor_value_info("x", TensorProto.FLOAT, [1, 4, 8])
    y_vi = helper.make_tensor_value_info("y", TensorProto.FLOAT, [1, 4, 8])
    scale = numpy_helper.from_array(np.ones(8, dtype=np.float32), name="ln_w")
    bias = numpy_helper.from_array(np.zeros(8, dtype=np.float32), name="ln_b")
    ln = helper.make_node(
        "LayerNormalization", ["x", "ln_w", "ln_b"], ["y"], axis=-1, epsilon=1e-6
    )
    graph = helper.make_graph([ln], "ln_test", [x_vi], [y_vi], [scale, bias])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])

    count = decompose_layer_norm(model, target_opset=14)
    assert count == 1
    assert all(n.op_type != "LayerNormalization" for n in model.graph.node)
    assert model.opset_import[0].version == 14

    src = tmp_path / "src.onnx"
    dst = tmp_path / "dst.onnx"
    model2 = helper.make_model(
        helper.make_graph([ln], "ln_test2", [x_vi], [y_vi], [scale, bias]),
        opset_imports=[helper.make_opsetid("", 17)],
    )
    onnx.save(model2, str(src))
    assert export_dino_main(["--from-onnx", str(src), "--output", str(dst)]) == 0
    loaded = onnx.load(str(dst))
    assert all(n.op_type != "LayerNormalization" for n in loaded.graph.node)
    assert loaded.opset_import[0].version == 14


# Verify dynamic-batch LayerNorm decomposition keeps symbolic batch dim and matches multi-batch inference.
def test_decompose_layer_norm_dynamic_batch(tmp_path):
    onnx = pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    from onnx import TensorProto, helper, numpy_helper

    x_vi = helper.make_tensor_value_info("image", TensorProto.FLOAT, ["batch", 4, 8])
    y_vi = helper.make_tensor_value_info("descriptor", TensorProto.FLOAT, ["batch", 4, 8])
    scale = numpy_helper.from_array(np.ones(8, dtype=np.float32), name="ln_w")
    bias = numpy_helper.from_array(np.zeros(8, dtype=np.float32), name="ln_b")
    ln = helper.make_node(
        "LayerNormalization", ["image", "ln_w", "ln_b"], ["descriptor"], axis=-1, epsilon=1e-5
    )
    model = helper.make_model(
        helper.make_graph([ln], "ln_dyn", [x_vi], [y_vi], [scale, bias]),
        opset_imports=[helper.make_opsetid("", 17)],
    )
    assert decompose_layer_norm(model, target_opset=14) == 1
    out_path = tmp_path / "dyn.onnx"
    onnx.save(model, str(out_path))
    sess = ort.InferenceSession(str(out_path), providers=["CPUExecutionProvider"])
    for batch in (1, 4):
        arr = np.arange(batch * 4 * 8, dtype=np.float32).reshape(batch, 4, 8)
        res = sess.run(["descriptor"], {"image": arr})[0]
        assert res.shape == (batch, 4, 8)
        assert np.all(np.isfinite(res))
