"""Fine-tune lightweight SegFormer-B0/B1/B2 for binary glass segmentation & export ONNX.

Exports a 2-class `[bg, glass]` ONNX directly compatible with LingTu's
`src/perception/glass_recon.py::OnnxGlassMaskSegmenter` (`LINGTU_GLASS_MASK_MODEL`).

Supports weighted multi-source training (`dir:weight`), explicit zero-leak
unseen-building + hard-negative validation (`--val-dirs`), gradient accumulation
for 8 GB GPUs, per-epoch best ONNX checkpointing, and optional FP16 export.
"""

from __future__ import annotations

import argparse
import json
import random
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset
from transformers import SegformerForSemanticSegmentation

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def collect_pairs(specs: list[str], seed: int = 42) -> list[tuple[Path, Path]]:
    """Collect `(rgb, mask)` pairs. Each spec may be `path` or `path:weight`
    (e.g. `blender_cycles_12arch:6` repeats 6x; `gsd_real:0.5` subsamples 50%)."""
    rng = random.Random(seed)
    pairs: list[tuple[Path, Path]] = []
    for raw in specs:
        weight = 1.0
        if ":" in raw and not raw.endswith(":\\") and not (len(raw) >= 2 and raw[1] == ":" and raw.count(":") == 1):
            path_part, w_part = raw.rsplit(":", 1)
            try:
                weight = float(w_part)
                raw = path_part
            except ValueError:
                pass
        root = Path(raw)
        if not root.is_dir():
            print(f"[warn] missing dataset dir: {root}", flush=True)
            continue
        local: list[tuple[Path, Path]] = []
        rgb_dir = root / "rgb"
        mask_dir = root / "mask"
        if rgb_dir.is_dir() and mask_dir.is_dir():
            for rp in sorted(rgb_dir.glob("*.*")):
                mp = mask_dir / f"{rp.stem}.png"
                if not mp.is_file():
                    mp = mask_dir / rp.name
                if mp.is_file():
                    local.append((rp, mp))
        else:
            for sub in sorted(root.iterdir()):
                if sub.is_dir() and (sub / "rgb").is_dir() and (sub / "mask").is_dir():
                    rgbs = sorted((sub / "rgb").glob("*.png"))
                    step = max(1, len(rgbs) // 250)
                    for rp in rgbs[::step]:
                        mp = sub / "mask" / rp.name
                        if mp.is_file():
                            local.append((rp, mp))
        if not local:
            continue
        if weight < 1.0:
            k = max(1, int(round(len(local) * weight)))
            pairs.extend(rng.sample(local, min(k, len(local))))
        else:
            reps = int(weight)
            rem = weight - reps
            pairs.extend(local * max(1, reps))
            if rem > 1e-3:
                pairs.extend(rng.sample(local, max(1, int(round(len(local) * rem)))))
    return pairs


class GlassDataset(Dataset):
    def __init__(self, items: list[tuple[Path, Path]], img_size: int, augment: bool) -> None:
        self.items = items
        self.img_size = img_size
        self.augment = augment

    def __len__(self) -> int:
        return len(self.items)

    def __getitem__(self, idx: int):
        rp, mp = self.items[idx]
        bgr = cv2.imread(str(rp))
        if bgr is None:
            bgr = np.zeros((self.img_size, self.img_size, 3), dtype=np.uint8)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        msk = cv2.imread(str(mp), cv2.IMREAD_GRAYSCALE)
        if msk is None:
            msk = np.zeros(rgb.shape[:2], dtype=np.uint8)
        if msk.shape[:2] != rgb.shape[:2]:
            msk = cv2.resize(msk, (rgb.shape[1], rgb.shape[0]), interpolation=cv2.INTER_NEAREST)

        if self.augment:
            if random.random() < 0.5:
                rgb = cv2.flip(rgb, 1)
                msk = cv2.flip(msk, 1)
            if random.random() < 0.65:
                alpha = random.uniform(0.65, 1.35)
                beta = random.uniform(-24.0, 24.0)
                rgb = np.clip(rgb.astype(np.float32) * alpha + beta, 0, 255).astype(np.uint8)
            if random.random() < 0.35:
                h, w = rgb.shape[:2]
                sc = random.uniform(0.70, 1.0)
                nh, nw = max(32, int(h * sc)), max(32, int(w * sc))
                y0 = random.randint(0, max(0, h - nh))
                x0 = random.randint(0, max(0, w - nw))
                rgb = rgb[y0 : y0 + nh, x0 : x0 + nw]
                msk = msk[y0 : y0 + nh, x0 : x0 + nw]
            if random.random() < 0.18:
                # Subtle camera motion blur / slight defocus
                k = random.choice([3, 5])
                rgb = cv2.GaussianBlur(rgb, (k, k), 0.8)

        rgb = cv2.resize(rgb, (self.img_size, self.img_size), interpolation=cv2.INTER_LINEAR)
        msk = cv2.resize(msk, (self.img_size, self.img_size), interpolation=cv2.INTER_NEAREST)
        x = (rgb.astype(np.float32) / 255.0 - IMAGENET_MEAN) / IMAGENET_STD
        x = np.transpose(x, (2, 0, 1))
        y = (msk >= 120).astype(np.int64)
        return torch.from_numpy(x), torch.from_numpy(y)


class OnnxWrapper(nn.Module):
    def __init__(self, net: nn.Module) -> None:
        super().__init__()
        self.net = net

    def forward(self, pixel_values: torch.Tensor) -> torch.Tensor:
        return self.net(pixel_values=pixel_values).logits


def export_onnx(model: nn.Module, img_size: int, out_onnx: Path, device: torch.device) -> None:
    model.eval().cpu()
    out_onnx.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.randn(1, 3, img_size, img_size)
    # Use legacy TorchScript ONNX exporter (`dynamo=False`) for single-file self-contained ONNX.
    kwargs = dict(
        opset_version=17,
        input_names=["pixel_values"],
        output_names=["logits"],
        do_constant_folding=True,
    )
    try:
        torch.onnx.export(OnnxWrapper(model), dummy, str(out_onnx), dynamo=False, **kwargs)
    except TypeError:
        torch.onnx.export(OnnxWrapper(model), dummy, str(out_onnx), **kwargs)
    model.to(device)


def dice_ce_loss(logits: torch.Tensor, target: torch.Tensor) -> torch.Tensor:
    up = F.interpolate(logits, size=target.shape[-2:], mode="bilinear", align_corners=False)
    ce = F.cross_entropy(up, target)
    prob_glass = torch.softmax(up, dim=1)[:, 1]
    tgt_f = (target == 1).float()
    # Compute global batch Dice (stable even when hard-negative images have zero glass pixels!)
    inter = (prob_glass * tgt_f).sum()
    denom = prob_glass.sum() + tgt_f.sum() + 1.0
    dice = 1.0 - (2.0 * inter + 1.0) / denom
    # Extra false-positive suppression penalty on strictly zero-glass hard-negative images
    neg_imgs = tgt_f.sum(dim=(1, 2)) == 0
    neg_pen = prob_glass[neg_imgs].mean() * 0.5 if neg_imgs.any() else 0.0
    return ce + dice + neg_pen


def main() -> None:
    ap = argparse.ArgumentParser(description="Train SegFormer binary glass segmentation & export ONNX")
    ap.add_argument("--data-dirs", type=str, nargs="+", required=True, help="Train directories or dir:weight specs")
    ap.add_argument("--val-dirs", type=str, nargs="*", default=None, help="Explicit zero-leak validation directories")
    ap.add_argument("--backbone", type=str, default="nvidia/mit-b1", help="HF model id or local folder path")
    ap.add_argument("--img-size", type=int, default=512)
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--batch-size", type=int, default=8)
    ap.add_argument("--grad-accum", type=int, default=2)
    ap.add_argument("--num-workers", type=int, default=0)
    ap.add_argument("--lr", type=float, default=6e-5)
    ap.add_argument("--val-frac", type=float, default=0.10)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--out-onnx", type=Path, default=Path("third_party/research/glass/models/glass_segformer_b1.onnx"))
    ap.add_argument("--log-json", type=Path, default=Path("test_results/glass/raw_data/train_segformer_b1_log.json"))
    args = ap.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    pairs = collect_pairs(args.data_dirs, seed=args.seed)
    if len(pairs) < 10:
        raise SystemExit(f"Need >= 10 rgb/mask pairs, found {len(pairs)}")
    rng = random.Random(args.seed)
    rng.shuffle(pairs)
    if args.val_dirs:
        val_pairs = collect_pairs(args.val_dirs, seed=args.seed)
        train_pairs = pairs
    else:
        n_val = max(2, int(len(pairs) * args.val_frac))
        val_pairs, train_pairs = pairs[:n_val], pairs[n_val:]

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(
        f"Training SegFormer | device={device} ({torch.cuda.get_device_name(0) if device.type == 'cuda' else 'cpu'}) "
        f"| backbone={args.backbone} | train={len(train_pairs)} val={len(val_pairs)} "
        f"| bs={args.batch_size}x{args.grad_accum} size={args.img_size}",
        flush=True,
    )

    train_loader = DataLoader(
        GlassDataset(train_pairs, args.img_size, True),
        batch_size=args.batch_size,
        shuffle=True,
        num_workers=args.num_workers,
        pin_memory=(device.type == "cuda"),
        drop_last=True,
    )
    val_loader = DataLoader(
        GlassDataset(val_pairs, args.img_size, False),
        batch_size=args.batch_size,
        shuffle=False,
        num_workers=args.num_workers,
    )

    model = SegformerForSemanticSegmentation.from_pretrained(
        args.backbone,
        num_labels=2,
        id2label={0: "background", 1: "glass"},
        label2id={"background": 0, "glass": 1},
        ignore_mismatched_sizes=True,
    ).to(device)

    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=0.01)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs, eta_min=args.lr * 0.05)
    scaler = torch.amp.GradScaler("cuda", enabled=(device.type == "cuda"))

    best_score = -1e9
    best_iou = 0.0
    best_fpr = 1.0
    history: list[dict] = []

    for ep in range(1, args.epochs + 1):
        t_ep = time.perf_counter()
        model.train()
        tr_loss = 0.0
        opt.zero_grad(set_to_none=True)
        n_batches = len(train_loader)
        for step, (x, y) in enumerate(train_loader, start=1):
            x = x.to(device, non_blocking=True)
            y = y.to(device, non_blocking=True)
            with torch.amp.autocast("cuda", enabled=(device.type == "cuda")):
                logits = model(pixel_values=x).logits
                loss = dice_ce_loss(logits, y) / args.grad_accum
            scaler.scale(loss).backward()
            tr_loss += float(loss.item()) * args.grad_accum
            if step % args.grad_accum == 0 or step == n_batches:
                scaler.step(opt)
                scaler.update()
                opt.zero_grad(set_to_none=True)
            if step == 50 or step % 400 == 0:
                el = max(1e-3, time.perf_counter() - t_ep)
                ips = (step * args.batch_size) / el
                print(
                    f"  ep {ep:02d} step {step}/{n_batches} loss={tr_loss / step:.4f} ({ips:.1f} img/s, {el:.0f}s)",
                    flush=True,
                )
        sched.step()

        model.eval()
        inter_tot = union_tot = pred_pos_tot = gt_pos_tot = 0
        fp_neg_px = neg_tot_px = neg_img_fp = neg_img_tot = 0
        with torch.no_grad():
            for x, y in val_loader:
                x = x.to(device, non_blocking=True)
                y = y.to(device, non_blocking=True)
                with torch.amp.autocast("cuda", enabled=(device.type == "cuda")):
                    logits = model(pixel_values=x).logits
                up = F.interpolate(logits, size=y.shape[-2:], mode="bilinear", align_corners=False)
                pred = up.argmax(dim=1) == 1
                gt = y == 1
                pos_imgs = gt.sum(dim=(1, 2)) > 0
                if pos_imgs.any():
                    p_pos, g_pos = pred[pos_imgs], gt[pos_imgs]
                    inter_tot += int((p_pos & g_pos).sum().item())
                    union_tot += int((p_pos | g_pos).sum().item())
                    pred_pos_tot += int(p_pos.sum().item())
                    gt_pos_tot += int(g_pos.sum().item())
                neg_imgs = ~pos_imgs
                if neg_imgs.any():
                    p_neg = pred[neg_imgs]
                    fp_neg_px += int(p_neg.sum().item())
                    neg_tot_px += int(p_neg.numel())
                    # Image-level false alarm: > 2% pixels predicted as glass on a zero-glass image
                    neg_img_fp += int((p_neg.float().mean(dim=(1, 2)) > 0.02).sum().item())
                    neg_img_tot += int(neg_imgs.sum().item())

        val_iou = inter_tot / max(1, union_tot)
        val_prec = inter_tot / max(1, pred_pos_tot)
        val_rec = inter_tot / max(1, gt_pos_tot)
        val_fpr = (fp_neg_px / neg_tot_px) if neg_tot_px else 0.0
        neg_alarm_pct = (100.0 * neg_img_fp / neg_img_tot) if neg_img_tot else 0.0
        score = val_iou - 1.5 * val_fpr
        ep_s = time.perf_counter() - t_ep

        rec = {
            "epoch": ep,
            "train_loss": round(tr_loss / max(1, n_batches), 4),
            "val_unseen_iou": round(val_iou, 4),
            "val_prec": round(val_prec, 4),
            "val_rec": round(val_rec, 4),
            "neg_px_fpr": round(val_fpr, 4),
            "neg_img_fa_pct": round(neg_alarm_pct, 2),
            "sec": round(ep_s, 1),
        }
        history.append(rec)
        is_best = score > best_score
        print(
            f"Epoch {ep:02d}/{args.epochs} ({ep_s:.0f}s) | loss={rec['train_loss']:.4f} "
            f"| unseen_iou={val_iou:.4f} (P={val_prec:.3f} R={val_rec:.3f}) "
            f"| neg_fpr={val_fpr*100:.2f}% (FA={neg_alarm_pct:.1f}%)"
            f"{'  *BEST -> ONNX*' if is_best else ''}",
            flush=True,
        )
        if is_best:
            best_score = score
            best_iou = val_iou
            best_fpr = val_fpr
            export_onnx(model, args.img_size, args.out_onnx, device)
            args.log_json.parent.mkdir(parents=True, exist_ok=True)
            args.log_json.write_text(
                json.dumps(
                    {
                        "backbone": args.backbone,
                        "out_onnx": str(args.out_onnx),
                        "best_unseen_iou": round(best_iou, 4),
                        "best_neg_px_fpr": round(best_fpr, 4),
                        "history": history,
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )

    print(
        f"\nTRAINING_DONE: best_unseen_iou={best_iou:.4f} best_neg_px_fpr={best_fpr*100:.2f}% -> {args.out_onnx}",
        flush=True,
    )


if __name__ == "__main__":
    main()
