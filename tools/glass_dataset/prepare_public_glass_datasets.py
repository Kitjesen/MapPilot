"""Download and unpack public real glass segmentation datasets + deduplicated UT-SRL frames
into unified `rgb/*.jpg` + `mask/*.png` (0=bg, 255=glass) directories for SegFormer training.

Sources unpacked into `third_party/research/glass/datasets/lingtu_glass_train_v1/`:
  1. gsd_real/        <- HuggingFace `garrying/GSD` (CVPR 2021 Glass Surface Detection)
  2. gsd_s_real/      <- HuggingFace `garrying/GSD-S` (NeurIPS 2022 Glass Surface + Semantics)
  3. trans10k_real/   <- HuggingFace `rdyzakya/Trans10K-v2` (architectural glass doors/walls/windows)
  4. ut_srl_robot/    <- Local 10-scene real low-viewpoint robot UT-SRL-Glass-RGBD (deduplicated)

Run with miniconda3 Python (has pyarrow + PIL + cv2):
  C:\\Users\\99563\\miniconda3\\python.EXE tools\\glass_dataset\\prepare_public_glass_datasets.py
"""

from __future__ import annotations

import io
import json
import subprocess
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pyarrow.parquet as pq
from PIL import Image

REPO_ROOT = Path(r"d:\inovxio\brain\lingtu")
DATA_BASE = REPO_ROOT / "third_party" / "research" / "glass" / "datasets"
OUT_ROOT = DATA_BASE / "lingtu_glass_train_v1"
CACHE_PQ = OUT_ROOT / "_parquet_cache"
UT_SRL_ROOT = DATA_BASE / "ut-srl"

HF_SHARDS: dict[str, list[tuple[str, str]]] = {
    "gsd_real": [
        ("garrying/GSD", "data/train-00000-of-00001.parquet"),
        ("garrying/GSD", "data/test-00000-of-00001.parquet"),
        ("garrying/GSD", "data/extra-00000-of-00001.parquet"),
    ],
    "gsd_s_real": [
        ("garrying/GSD-S", "data/train-00000-of-00002.parquet"),
        ("garrying/GSD-S", "data/train-00001-of-00002.parquet"),
        ("garrying/GSD-S", "data/test-00000-of-00001.parquet"),
    ],
    "trans10k_real": [
        ("rdyzakya/Trans10K-v2", "data/train-00000-of-00002.parquet"),
        ("rdyzakya/Trans10K-v2", "data/train-00001-of-00002.parquet"),
        ("rdyzakya/Trans10K-v2", "data/validation-00000-of-00001.parquet"),
        ("rdyzakya/Trans10K-v2", "data/test-00000-of-00001.parquet"),
    ],
}

# Trans10K-v2 pixel class IDs (0=bg, 1=shelf, 2=jar/kettle, 3=freezer, 4=window,
# 5=glass door, 6=eyeglass, 7=cup, 8=wall, 9=glass bow, 10=water bottle, 11=storage box).
# Keep architectural navigation-relevant glass surfaces: shelf(1), freezer(3), window(4),
# glass door(5), glass wall(8). If mask is already binary (max > 20), threshold >= 120.
TRANS10K_ARCH_IDS = {1, 3, 4, 5, 8}


def _download_file(repo: str, rpath: str, dst: Path) -> Path:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.is_file() and dst.stat().st_size > 1024:
        return dst
    url = f"https://huggingface.co/datasets/{repo}/resolve/main/{rpath}"
    print(f"Downloading {repo}/{rpath} ...", flush=True)
    subprocess.run(["curl.exe", "-fSL", "--retry", "2", "-o", str(dst), url], check=True)
    return dst


def _decode_img_cell(cell: Any) -> Image.Image | None:
    if cell is None:
        return None
    if isinstance(cell, dict):
        raw = cell.get("bytes")
        if raw:
            return Image.open(io.BytesIO(raw))
    elif isinstance(cell, (bytes, bytearray)):
        return Image.open(io.BytesIO(cell))
    return None


def _pick_columns(cols: list[str]) -> tuple[str | None, str | None]:
    low = {c.lower(): c for c in cols}
    img_col = next((low[k] for k in ("image", "rgb", "img") if k in low), None)
    msk_col = next((low[k] for k in ("mask", "glass_mask", "label", "annotation", "seg", "segmentation") if k in low), None)
    return img_col, msk_col


def _unpack_hf_dataset(name: str, shards: list[tuple[str, str]], arch_only_trans10k: bool = False) -> dict[str, int]:
    out_dir = OUT_ROOT / name
    rgb_dir = out_dir / "rgb"
    mask_dir = out_dir / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    saved = 0
    skipped = 0
    pos = 0
    neg = 0

    for repo, rpath in shards:
        local_pq = CACHE_PQ / name / Path(rpath).name
        _download_file(repo, rpath, local_pq)
        pf = pq.ParquetFile(local_pq)
        cols = pf.schema_arrow.names
        img_col, msk_col = _pick_columns(cols)
        print(f"  {name} {local_pq.name}: rows={pf.metadata.num_rows} cols={cols} -> img={img_col}, mask={msk_col}", flush=True)
        if not img_col or not msk_col:
            continue

        split_tag = Path(rpath).stem.split("-")[0]
        row_idx = 0
        for batch in pf.iter_batches(batch_size=64, columns=[img_col, msk_col]):
            img_vals = batch.column(0).to_pylist()
            msk_vals = batch.column(1).to_pylist()
            for iv, mv in zip(img_vals, msk_vals):
                row_idx += 1
                stem = f"{name}_{split_tag}_{saved:05d}"
                rp = rgb_dir / f"{stem}.jpg"
                mp = mask_dir / f"{stem}.png"
                im = _decode_img_cell(iv)
                mk = _decode_img_cell(mv)
                if im is None or mk is None:
                    skipped += 1
                    continue
                im_rgb = im.convert("RGB")
                # Resize oversized web images cleanly to max side 960 px to save disk & speed dataloading
                mw, mh = im_rgb.size
                if max(mw, mh) > 960:
                    sc = 960.0 / max(mw, mh)
                    nw, nh = max(64, int(round(mw * sc))), max(64, int(round(mh * sc)))
                    im_rgb = im_rgb.resize((nw, nh), Image.BILINEAR)
                    mk = mk.resize((nw, nh), Image.NEAREST)
                elif mk.size != im_rgb.size:
                    mk = mk.resize(im_rgb.size, Image.NEAREST)

                m_arr = np.asarray(mk)
                if m_arr.ndim == 3:
                    m_arr = m_arr[:, :, 0]
                if arch_only_trans10k and int(m_arr.max()) <= 20:
                    # Keep only architectural glass surfaces (door/wall/window/freezer/shelf),
                    # skip tabletop-only cup/eyeglass/bottle frames so robot model stays sharp.
                    arch_bin = np.isin(m_arr, list(TRANS10K_ARCH_IDS))
                    if float(np.mean(arch_bin)) < 0.015:
                        skipped += 1
                        continue
                    bin_u8 = (arch_bin.astype(np.uint8)) * 255
                else:
                    thr = 120 if int(m_arr.max()) > 20 else 1
                    bin_u8 = ((m_arr >= thr).astype(np.uint8)) * 255

                im_rgb.save(rp, quality=92)
                cv2.imwrite(str(mp), bin_u8)
                if np.any(bin_u8 > 0):
                    pos += 1
                else:
                    neg += 1
                saved += 1

    stats = {"saved": saved, "skipped": skipped, "glass_pos": pos, "hard_neg": neg}
    (out_dir / "stats.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(f"DONE {name}: {stats}", flush=True)
    return stats


def _extract_ut_srl_robot(per_seq_cap: int = 260) -> dict[str, int]:
    """Extract deduplicated, evenly spaced real robot frames across all downloaded UT-SRL sequences."""
    out_dir = OUT_ROOT / "ut_srl_robot"
    rgb_dir = out_dir / "rgb"
    mask_dir = out_dir / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    saved = pos = neg = 0
    for seq_dir in sorted(UT_SRL_ROOT.glob("day*")):
        s_rgb = seq_dir / "rgb"
        s_msk = seq_dir / "mask"
        if not (s_rgb.is_dir() and s_msk.is_dir()):
            continue
        rgbs = sorted(s_rgb.glob("*.png"))
        if not rgbs:
            continue
        idxs = np.linspace(0, len(rgbs) - 1, min(per_seq_cap, len(rgbs)), dtype=int)
        for j, idx in enumerate(idxs):
            rp = rgbs[int(idx)]
            mp = s_msk / rp.name
            if not mp.is_file():
                continue
            bgr = cv2.imread(str(rp))
            msk = cv2.imread(str(mp), cv2.IMREAD_UNCHANGED)
            if bgr is None or msk is None:
                continue
            if msk.ndim == 3:
                msk = msk[:, :, 0]
            bin_u8 = ((msk >= 120).astype(np.uint8)) * 255
            stem = f"{seq_dir.name}_{j:04d}"
            cv2.imwrite(str(rgb_dir / f"{stem}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 93])
            cv2.imwrite(str(mask_dir / f"{stem}.png"), bin_u8)
            if np.any(bin_u8 > 0):
                pos += 1
            else:
                neg += 1
            saved += 1
        print(f"  ut_srl_robot {seq_dir.name}: extracted {len(idxs)} frames", flush=True)

    stats = {"saved": saved, "glass_pos": pos, "hard_neg": neg}
    (out_dir / "stats.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(f"DONE ut_srl_robot: {stats}", flush=True)
    return stats


def main() -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {}
    summary["gsd_real"] = _unpack_hf_dataset("gsd_real", HF_SHARDS["gsd_real"], arch_only_trans10k=False)
    summary["gsd_s_real"] = _unpack_hf_dataset("gsd_s_real", HF_SHARDS["gsd_s_real"], arch_only_trans10k=False)
    summary["trans10k_real"] = _unpack_hf_dataset("trans10k_real", HF_SHARDS["trans10k_real"], arch_only_trans10k=True)
    summary["ut_srl_robot"] = _extract_ut_srl_robot(per_seq_cap=260)
    total = sum(v["saved"] for v in summary.values())
    summary["total_real_pairs"] = total
    (OUT_ROOT / "real_datasets_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nALL_PUBLIC_REAL_DATASETS_READY: {total} labeled pairs in {OUT_ROOT}", flush=True)


if __name__ == "__main__":
    main()
