# LingTu VLN Action Tokenizer, Trainer & Policy Server (`training/vln`)

LightNav-0.5-compatible offline training and serving stack for LingTu's pure-simulation
VLN data engine (`sim/tools/vln_sim`).

## Modules

| File | Purpose |
| --- | --- |
| `rvq.py` | SE(2) `prior_se2_diff` differentials, Jacobian endpoint weights, pure-NumPy residual K-Means++, `<act_l0_*><act_l1_*><act_l2_*>` codec, portable bundle save/load. |
| `slowfast.py` | 5-tier chronological SlowFast history sampler (`anchor`, `long`, `mid`, `fast`, `current`), Qwen3.5 skip-CoT prompt builder, dual-channel `<apos>`/`<opos>` + RVQ parser. |
| `dataset.py` | Zero-torch `shards/*.tar` + `index.jsonl` reader, tar-backed frame loader, shard merger, and lazy `VLNTorchDataset`. |
| `train_sft.py` | CPU `--dry-run` validator and Linux GPU SFT trainer (LoRA/full, DeepSpeed/FSDP, assistant-only loss masking, `eval_config.json` + `action_tokenizer/` export). |
| `dagger_loop.py` | Failure-driven DAgger planner/orchestrator mining hard eval seeds/corridors into targeted `generate_dataset` rollouts and merged shards. |
| `grpo_config.yaml` | Online GRPO post-training hyperparameters, reward weights, and isolated MuJoCo rollout settings for Qwen3.5-4B. |
| `serve_policy.py` | HTTP/1.1 keep-alive `POST /predict` server matching `HTTPVLAPolicyClient` (`mock`, `hf`, `vllm_lightnav` backends). |

## RVQ Bundle Layout

```text
action_tokenizer/
├── manifest.json          # RVQManifest (format_version=2, prior_se2_diff, stop_codes)
├── codebook_l0.npy        # float32 (K0, 3*H), row 0 reserved as exact zero
├── codebook_l1.npy        # float32 (K1, 3*H)
├── codebook_l2.npy        # float32 (K2, 3*H)
└── jacobian_weights.npy   # float32 (3*H,)
```

## Quick Commands

```bash
# Local CPU dry-run (no torch required)
python -m training.vln.train_sft --dry-run --shards-dir data/vln --rvq-bundle data/rvq --output-dir artifacts/dry_ckpt

# Local mock policy server (matches HTTPVLAPolicyClient on POST /predict)
python -m training.vln.serve_policy --host 127.0.0.1 --port 8091 --backend mock --rvq-bundle data/rvq

# Linux GPU SFT (LoRA + DeepSpeed)
python -m training.vln.train_sft --shards-dir data/vln --rvq-bundle data/rvq --base-model Qwen/Qwen3.5-4B --finetune-mode lora --distributed-backend deepspeed --deepspeed-config ds_zero2.json --output-dir artifacts/vln_sft_ckpt

# Plan failure-driven DAgger round
python -m training.vln.dagger_loop --eval-traces eval/traces.jsonl --base-shards data/vln --work-dir artifacts/dagger --round 1
```
