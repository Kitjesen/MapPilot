# Vision inference tools (`tools/inference/`)

Optional development inference service, VLM helper, and ONNX model exporters for
person-following development. Camera acquisition, depth projection, Host
modules, and motion decisions belong to their runtime owners under `src/`.

| Tool | Purpose |
| --- | --- |
| [`follow_service.py`](follow_service.py) | FastAPI service with `/health`, `/observe`, `/embed`, and `/chat` endpoints (`uvicorn tools.inference.follow_service:app`). |
| [`qwen_chat.py`](qwen_chat.py) | Local Qwen-VL image-chat helper consumed by `follow_service.py`. |
| [`export_follow.py`](export_follow.py) | Export a fixed-person YOLO detector to ONNX and write its sibling `.contract.json`. |
| [`export_dino.py`](export_dino.py) | Export DINOv2 appearance encoder to ONNX for TensorRT / ONNX Runtime inference. |

> **Compatibility note:** [`scripts/fast_vision_server.py`](../../scripts/fast_vision_server.py)
> remains under `scripts/` because CI workflows and `vision_core` launchers
> invoke that path directly.

## Environment variables (`follow_service.py`)

| Variable | Model |
| --- | --- |
| `LINGTU_FOLLOW_YOLO_MODEL` | Detector |
| `LINGTU_FOLLOW_CLIP_MODEL` | CLIP encoder |
| `LINGTU_FOLLOW_DINO_MODEL` | DINO encoder |
| `LINGTU_FOLLOW_QWEN_MODEL` | Vision-language model |
| `LINGTU_FOLLOW_DEVICE` | Inference device (default: `cuda`) |

Run `tools.inference.follow_service:app` from the repository root with `src/` on
`PYTHONPATH` and a single Uvicorn worker (models and tracker state are
process-local).

```bash
python -m tools.inference.export_follow --model PATH_TO_MODEL --output build/follow-model/person.onnx
```

Model deployment and hardware evidence live in [`docs/testing.md`](../../docs/testing.md).
Local HTTP contract tests do not prove model accuracy or field following.
