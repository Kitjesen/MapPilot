"""Qwen3.5 / Qwen3-VL supervised fine-tuning (SFT) entrypoint for LightNav-0.5 VLN policies.

Supports local CPU ``--dry-run`` validation with zero ``torch`` dependency, and
Linux GPU cluster training with LoRA or full fine-tuning, DeepSpeed / FSDP,
vocabulary expansion, assistant-only loss masking, and ``eval_config.json`` +
``action_tokenizer/`` checkpoint export.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# Support direct invocation: `python training/vln/train_sft.py ...`
_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from sim.tools.vln_sim.contracts import write_json
from training.vln.dataset import VLNShardDataset, VLNTorchDataset, read_frame_bytes
from training.vln.rvq import RVQTokenizer
from training.vln.slowfast import (
    DEFAULT_POSXY_AXIS_BINS,
    QWEN35_ASSISTANT_PREFIX,
    build_special_tokens,
    parse_model_output,
)


@dataclass(frozen=True)
class SFTConfig:
    shards_dir: str
    rvq_bundle: str
    output_dir: str = "artifacts/vln_sft_ckpt"
    base_model: str = "Qwen/Qwen3.5-4B"
    posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS
    frame_stride: int = 1
    epochs: int = 3
    batch_size: int = 2
    grad_accum: int = 8
    lr: float = 2e-5
    warmup_ratio: float = 0.03
    bf16: bool = True
    finetune_mode: str = "lora"
    lora_r: int = 32
    lora_alpha: int = 64
    lora_dropout: float = 0.05
    distributed_backend: str = "none"
    deepspeed_config: str | None = None
    seed: int = 42
    dry_run: bool = False
    dry_run_limit: int = 32


def build_eval_config(cfg: SFTConfig, rvq: RVQTokenizer) -> dict[str, Any]:
    """Build portable ``eval_config.json`` metadata saved alongside checkpoints."""
    special_tokens = build_special_tokens(
        posxy_axis_bins=cfg.posxy_axis_bins,
        levels=rvq.manifest.levels,
    )
    return {
        "schema": "lingtu.vln_policy.eval_v1",
        "base_model": cfg.base_model,
        "finetune_mode": cfg.finetune_mode,
        "action_tokenizer_dir": "action_tokenizer",
        "posxy_axis_bins": int(cfg.posxy_axis_bins),
        "assistant_prefix": QWEN35_ASSISTANT_PREFIX,
        "special_token_count": len(special_tokens),
        "rvq_levels": list(rvq.manifest.levels),
        "representation": rvq.manifest.representation,
        "horizon": int(rvq.manifest.horizon),
        "dt_s": float(rvq.manifest.dt_s),
        "stop_codes": list(rvq.manifest.stop_codes),
    }


def export_eval_bundle(output_dir: Path, cfg: SFTConfig, rvq: RVQTokenizer) -> Path:
    """Export ``eval_config.json`` and ``action_tokenizer/`` into checkpoint directory."""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    rvq.save(out / "action_tokenizer")
    write_json(out / "eval_config.json", build_eval_config(cfg, rvq))
    return out


def run_dry_run(cfg: SFTConfig) -> dict[str, Any]:
    """Validate shard loading, SlowFast segments, target tokens, and vocab size on CPU."""
    rvq = RVQTokenizer.load(Path(cfg.rvq_bundle))
    dataset = VLNShardDataset(
        Path(cfg.shards_dir),
        rvq,
        posxy_axis_bins=cfg.posxy_axis_bins,
        frame_stride=cfg.frame_stride,
    )
    if len(dataset) == 0:
        raise ValueError(f"dataset at {cfg.shards_dir!r} contains 0 samples")

    special_tokens = build_special_tokens(
        posxy_axis_bins=cfg.posxy_axis_bins,
        levels=rvq.manifest.levels,
    )
    limit = min(len(dataset), max(1, int(cfg.dry_run_limit)))
    stop_count = 0
    visible_opos_count = 0
    verified_tar_frame = False

    for idx in range(limit):
        prompt, target, seg_paths, seg_pools, meta = dataset[idx]
        if not prompt.endswith(QWEN35_ASSISTANT_PREFIX):
            raise ValueError(f"sample {idx} prompt missing Qwen3.5 skip-CoT assistant prefix")
        if len(seg_paths) != len(seg_pools) or not seg_paths:
            raise ValueError(f"sample {idx} segment paths/pools mismatch")
        for seg in seg_paths:
            if len(seg) < 2 or len(seg) % 2 != 0:
                raise ValueError(f"sample {idx} segment length {len(seg)} is not even >= 2")

        parsed = parse_model_output(
            target,
            posxy_axis_bins=cfg.posxy_axis_bins,
            levels=rvq.manifest.levels,
        )
        if parsed.rvq_codes != meta["rvq_codes"]:
            raise ValueError(
                f"sample {idx} parsed RVQ codes {parsed.rvq_codes} != encoded {meta['rvq_codes']}"
            )
        _, is_stop = rvq.decode(parsed.rvq_codes)
        stop_count += int(is_stop)
        visible_opos_count += int(parsed.pointing.opos_visible)

        if not verified_tar_frame:
            raw_bytes = read_frame_bytes(dataset.dataset_dir, seg_paths[-1][-1])
            if not raw_bytes:
                raise ValueError(f"empty frame payload for {seg_paths[-1][-1]!r}")
            verified_tar_frame = True

    if cfg.output_dir:
        export_eval_bundle(Path(cfg.output_dir), cfg, rvq)

    return {
        "ok": True,
        "mode": "dry_run",
        "dataset": dataset.summary(),
        "checked_samples": limit,
        "vocab_tokens_added": len(special_tokens),
        "vocab_breakdown": {
            "structural": 7,
            "pos_axis": int(cfg.posxy_axis_bins),
            "rvq_action": sum(int(k) for k in rvq.manifest.levels),
        },
        "stop_samples_checked": stop_count,
        "visible_opos_samples_checked": visible_opos_count,
        "verified_tar_frame": verified_tar_frame,
        "output_dir": Path(cfg.output_dir).as_posix() if cfg.output_dir else None,
    }


def _make_assistant_masked_collator(processor: Any) -> Any:
    """Build multimodal collator that masks non-assistant tokens with ``-100``."""
    import torch

    eos_token = getattr(processor.tokenizer, "eos_token", None) or "<|im_end|>"

    def collate(batch: list[dict[str, Any]]) -> dict[str, Any]:
        full_texts = [f"{item['prompt_text']}{item['target_text']}{eos_token}" for item in batch]
        prompt_texts = [item["prompt_text"] for item in batch]
        # Flatten chronological SlowFast video frames per example for Qwen3-VL video processor.
        videos = [[img for seg in item["segment_images"] for img in seg] for item in batch]

        model_inputs = processor(
            text=full_texts,
            videos=videos,
            padding=True,
            return_tensors="pt",
        )
        prompt_inputs = processor(
            text=prompt_texts,
            videos=videos,
            padding=True,
            return_tensors="pt",
        )

        labels = model_inputs["input_ids"].clone()
        pad_id = processor.tokenizer.pad_token_id
        if pad_id is not None:
            labels[labels == pad_id] = -100

        prompt_lens = prompt_inputs["attention_mask"].sum(dim=1).tolist()
        for row_idx, p_len in enumerate(prompt_lens):
            labels[row_idx, : int(p_len)] = -100

        model_inputs["labels"] = labels
        return dict(model_inputs)

    return collate


def run_sft_training(cfg: SFTConfig) -> dict[str, Any]:
    """Launch Linux GPU SFT using lazy imports of ``torch``, ``transformers``, and ``peft``."""
    import torch
    from transformers import AutoModelForImageTextToText, AutoProcessor, Trainer, TrainingArguments

    rvq = RVQTokenizer.load(Path(cfg.rvq_bundle))
    special_tokens = build_special_tokens(
        posxy_axis_bins=cfg.posxy_axis_bins,
        levels=rvq.manifest.levels,
    )

    processor = AutoProcessor.from_pretrained(cfg.base_model, trust_remote_code=True)
    added_count = processor.tokenizer.add_special_tokens(
        {"additional_special_tokens": special_tokens}
    )

    dtype = torch.bfloat16 if cfg.bf16 else torch.float16
    model = AutoModelForImageTextToText.from_pretrained(
        cfg.base_model,
        torch_dtype=dtype,
        trust_remote_code=True,
    )
    if added_count > 0:
        model.resize_token_embeddings(len(processor.tokenizer))

    if cfg.finetune_mode == "lora":
        from peft import LoraConfig, get_peft_model

        lora_cfg = LoraConfig(
            r=int(cfg.lora_r),
            lora_alpha=int(cfg.lora_alpha),
            lora_dropout=float(cfg.lora_dropout),
            target_modules=["q_proj", "k_proj", "v_proj", "o_proj", "gate_proj", "up_proj", "down_proj"],
            modules_to_save=["embed_tokens", "lm_head"],
            task_type="CAUSAL_LM",
        )
        model = get_peft_model(model, lora_cfg)
    elif cfg.finetune_mode != "full":
        raise ValueError(f"unsupported finetune_mode: {cfg.finetune_mode!r}")

    train_dataset = VLNTorchDataset(
        Path(cfg.shards_dir),
        rvq,
        posxy_axis_bins=cfg.posxy_axis_bins,
        frame_stride=cfg.frame_stride,
        load_images=True,
    )

    extra_args: dict[str, Any] = {}
    if cfg.distributed_backend == "deepspeed" and cfg.deepspeed_config:
        extra_args["deepspeed"] = cfg.deepspeed_config
    elif cfg.distributed_backend == "fsdp":
        extra_args["fsdp"] = "full_shard auto_wrap"

    out_dir = Path(cfg.output_dir)
    train_args = TrainingArguments(
        output_dir=out_dir.as_posix(),
        num_train_epochs=float(cfg.epochs),
        per_device_train_batch_size=int(cfg.batch_size),
        gradient_accumulation_steps=int(cfg.grad_accum),
        learning_rate=float(cfg.lr),
        warmup_ratio=float(cfg.warmup_ratio),
        lr_scheduler_type="cosine",
        bf16=bool(cfg.bf16),
        gradient_checkpointing=True,
        remove_unused_columns=False,
        logging_steps=10,
        save_strategy="epoch",
        seed=int(cfg.seed),
        report_to="none",
        **extra_args,
    )

    trainer = Trainer(
        model=model,
        args=train_args,
        train_dataset=train_dataset,
        data_collator=_make_assistant_masked_collator(processor),
    )
    try:
        train_result = trainer.train()
        trainer.save_model(out_dir.as_posix())
        processor.save_pretrained(out_dir.as_posix())
        export_eval_bundle(out_dir, cfg, rvq)
        return {
            "ok": True,
            "mode": cfg.finetune_mode,
            "metrics": dict(train_result.metrics),
            "vocab_tokens_added": len(special_tokens),
            "output_dir": out_dir.as_posix(),
        }
    finally:
        train_dataset.close()


def parse_args(argv: list[str] | None = None) -> SFTConfig:
    parser = argparse.ArgumentParser(description="LingTu VLN LightNav-0.5 SFT trainer")
    parser.add_argument("--shards-dir", required=True, help="Dataset dir with index.jsonl and shards/*.tar")
    parser.add_argument("--rvq-bundle", required=True, help="Path to fitted RVQ bundle dir")
    parser.add_argument("--output-dir", default="artifacts/vln_sft_ckpt", help="Checkpoint output dir")
    parser.add_argument("--base-model", default="Qwen/Qwen3.5-4B", help="Base VLM HF model id or local path")
    parser.add_argument("--posxy-axis-bins", type=int, default=DEFAULT_POSXY_AXIS_BINS)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument("--epochs", type=int, default=3)
    parser.add_argument("--batch-size", type=int, default=2)
    parser.add_argument("--grad-accum", type=int, default=8)
    parser.add_argument("--lr", type=float, default=2e-5)
    parser.add_argument("--warmup-ratio", type=float, default=0.03)
    parser.add_argument("--no-bf16", action="store_true")
    parser.add_argument("--finetune-mode", choices=("lora", "full"), default="lora")
    parser.add_argument("--lora-r", type=int, default=32)
    parser.add_argument("--lora-alpha", type=int, default=64)
    parser.add_argument("--lora-dropout", type=float, default=0.05)
    parser.add_argument("--distributed-backend", choices=("none", "deepspeed", "fsdp"), default="none")
    parser.add_argument("--deepspeed-config", default=None)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--dry-run", action="store_true", help="Validate shards/vocab/tokens on CPU without torch")
    parser.add_argument("--dry-run-limit", type=int, default=32)
    ns = parser.parse_args(argv)
    return SFTConfig(
        shards_dir=ns.shards_dir,
        rvq_bundle=ns.rvq_bundle,
        output_dir=ns.output_dir,
        base_model=ns.base_model,
        posxy_axis_bins=ns.posxy_axis_bins,
        frame_stride=ns.frame_stride,
        epochs=ns.epochs,
        batch_size=ns.batch_size,
        grad_accum=ns.grad_accum,
        lr=ns.lr,
        warmup_ratio=ns.warmup_ratio,
        bf16=not ns.no_bf16,
        finetune_mode=ns.finetune_mode,
        lora_r=ns.lora_r,
        lora_alpha=ns.lora_alpha,
        lora_dropout=ns.lora_dropout,
        distributed_backend=ns.distributed_backend,
        deepspeed_config=ns.deepspeed_config,
        seed=ns.seed,
        dry_run=ns.dry_run,
        dry_run_limit=ns.dry_run_limit,
    )


def main(argv: list[str] | None = None) -> int:
    cfg = parse_args(argv)
    result = run_dry_run(cfg) if cfg.dry_run else run_sft_training(cfg)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
