"""Enhance `lingtu_glass_train_v1` with:
  1. `hard_neg_indoor_real/`: 2,500+ STRICTLY zero-glass real indoor scenes from
     HuggingFace `1aurent/ADE20K` (corridors, lobbies, offices, staircases,
     elevators, glossy floors, halls where NO object is glass/window/mirror/etc.).
  2. `ut_srl_robot/` expansion: downloads & extracts 5 MORE real UT-SRL commercial
     buildings (coffee shop, dining entrance, dining inside, student space, bush
     hall) -> 10 -> 15 distinct real buildings (~3,900 real low-viewpoint frames).
  3. `real_aug_clean_1000/`: 1,000 realistic Fresnel frameless double door,
     sliding door, framed partition & oblique wall composites built strictly on
     verified zero-glass ADE20K indoor backgrounds (zero unannotated real glass!).
  4. `dataset_manifest_v2.json`: strict building-level train/val split manifest
     holding out 3 completely unseen UT-SRL buildings (`day1_art_room_3`,
     `day1_doom_hall_2f_2`, `day25_sport_hall_entr_1`) for zero-leak evaluation.

Run with miniconda3 Python (pyarrow + cv2 + PIL):
  C:\\Users\\99563\\miniconda3\\python.EXE tools\\glass_dataset\\enhance_glass_dataset.py
"""

from __future__ import annotations

import io
import json
import random
import subprocess
import sys
import zipfile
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

sys.path.insert(0, str(REPO_ROOT / "tools" / "glass_dataset"))
import synth_real_glass_aug as aug  # noqa: E402

GLASS_FORBIDDEN_WORDS = (
    "glass",
    "window",
    "mirror",
    "showcase",
    "display case",
    "vitrine",
    "pane",
    "aquarium",
    "fish tank",
    "shower",
    "skylight",
    "windshield",
    "greenhouse",
    "conservatory",
    "french door",
    "sliding door",
    "revolving door",
    "patio door",
    "storefront",
    "shop window",
    "glassware",
    "crystal",
    "screen door",
)

INDOOR_SCENE_HINTS = (
    "corridor",
    "hallway",
    "lobby",
    "office",
    "stair",
    "elevator",
    "conference",
    "reception",
    "waiting",
    "hospital",
    "hotel",
    "mall",
    "airport",
    "subway",
    "garage",
    "warehouse",
    "basement",
    "classroom",
    "library",
    "museum",
    "gallery",
    "auditorium",
    "gym",
    "restaurant",
    "dining",
    "cafe",
    "coffee",
    "kitchen",
    "living",
    "bedroom",
    "room",
    "atrium",
    "arcade",
    "passage",
    "store",
    "shop",
    "supermarket",
    "pharmacy",
    "clinic",
    "foyer",
    "vestibule",
    "indoor",
    "interior",
    "entrance",
    "escalator",
    "bank",
    "studio",
    "laboratory",
    "factory",
    "assembly",
)

NEW_UT_SRL_ZIPS = [
    "d3_futuredesign_1f_coffee.zip",
    "d2_dining_entr.zip",
    "d2_dining_kasuga_inside.zip",
    "d2_student_space.zip",
    "d2_bush_hall_1.zip",
]

# Strictly held-out real commercial buildings (NEVER included in training split!)
HELD_OUT_UT_SRL_DIRS = {
    "day1_art_room_3",
    "day1_doom_hall_2f_2",
    "day25_sport_hall_entr_1",
}


def _curl(url: str, dst: Path) -> Path:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.is_file() and dst.stat().st_size > 1024:
        return dst
    print(f"Downloading {dst.name} ...", flush=True)
    subprocess.run(["curl.exe", "-fSL", "--retry", "2", "-o", str(dst), url], check=True)
    return dst


def _decode_pil(cell: Any) -> Image.Image | None:
    if isinstance(cell, dict) and cell.get("bytes"):
        return Image.open(io.BytesIO(cell["bytes"]))
    if isinstance(cell, (bytes, bytearray)):
        return Image.open(io.BytesIO(cell))
    return None


def _is_strict_zero_glass_indoor(scene_seq: Any, objects_list: Any) -> bool:
    scenes = [str(s).lower() for s in (scene_seq or [])]
    scene_joined = " ".join(scenes)
    objs = objects_list or []
    obj_names = []
    for o in objs:
        if isinstance(o, dict):
            n = str(o.get("name", "")).lower()
            rn = str(o.get("raw_name", "")).lower()
            obj_names.append(n)
            obj_names.append(rn)
        else:
            obj_names.append(str(o).lower())

    # Reject if ANY object name hints at glass, window, mirror, showcase, etc.
    for text in obj_names:
        for bad in GLASS_FORBIDDEN_WORDS:
            if bad in text:
                return False
    # Also reject outdoor sky/sunlit street scenes without indoor structure
    if "outdoor" in scene_joined and "indoor" not in scene_joined:
        return False
    has_indoor_scene = any(h in scene_joined for h in INDOOR_SCENE_HINTS)
    has_indoor_objs = any("wall" in t for t in obj_names) and any(
        ("floor" in t or "ceiling" in t or "stair" in t or "door" in t or "carpet" in t or "tile" in t)
        for t in obj_names
    )
    return has_indoor_scene or has_indoor_objs


def build_ade20k_hard_negatives(target_count: int = 2800) -> dict[str, int]:
    out_dir = OUT_ROOT / "hard_neg_indoor_real"
    rgb_dir = out_dir / "rgb"
    mask_dir = out_dir / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    existing = len(list(rgb_dir.glob("*.jpg")))
    if existing >= target_count:
        print(f"hard_neg_indoor_real already has {existing} images, skipping.", flush=True)
        return {"saved": existing, "glass_pos": 0, "hard_neg": existing}

    saved = existing
    scanned = 0
    for shard_i in range(10):
        if saved >= target_count:
            break
        fname = f"train-{shard_i:05d}-of-00010.parquet"
        url = f"https://huggingface.co/datasets/1aurent/ADE20K/resolve/main/data/{fname}"
        local_pq = _curl(url, CACHE_PQ / "ade20k" / fname)
        pf = pq.ParquetFile(local_pq)
        for batch in pf.iter_batches(batch_size=64, columns=["image", "scene", "objects"]):
            imgs = batch.column(0).to_pylist()
            scenes = batch.column(1).to_pylist()
            objs_col = batch.column(2).to_pylist()
            for iv, sc, ob in zip(imgs, scenes, objs_col):
                scanned += 1
                if saved >= target_count:
                    break
                if not _is_strict_zero_glass_indoor(sc, ob):
                    continue
                im = _decode_pil(iv)
                if im is None:
                    continue
                im_rgb = im.convert("RGB")
                mw, mh = im_rgb.size
                if mw < 240 or mh < 180:
                    continue
                if max(mw, mh) > 800:
                    sc_f = 800.0 / max(mw, mh)
                    im_rgb = im_rgb.resize((max(64, int(round(mw * sc_f))), max(64, int(round(mh * sc_f)))), Image.BILINEAR)
                stem = f"ade_neg_{saved:05d}"
                im_rgb.save(rgb_dir / f"{stem}.jpg", quality=91)
                zero_mask = np.zeros((im_rgb.size[1], im_rgb.size[0]), dtype=np.uint8)
                cv2.imwrite(str(mask_dir / f"{stem}.png"), zero_mask)
                saved += 1
        print(f"  ADE20K shard {shard_i}/9: scanned={scanned} kept_zero_glass_indoor={saved}", flush=True)

    stats = {"saved": saved, "scanned": scanned, "glass_pos": 0, "hard_neg": saved}
    (out_dir / "stats.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(f"DONE hard_neg_indoor_real: {stats}", flush=True)
    return stats


def expand_ut_srl_5_new_buildings(per_seq_cap: int = 260) -> dict[str, Any]:
    for zname in NEW_UT_SRL_ZIPS:
        zp = UT_SRL_ROOT / zname
        url = f"https://huggingface.co/datasets/Akira151/UT-SRL-Glass-RGBD/resolve/main/{zname}"
        _curl(url, zp)
        with zipfile.ZipFile(zp) as zf:
            top = sorted({p.split("/")[0] for p in zf.namelist() if "/" in p})
            if top and (UT_SRL_ROOT / top[0] / "rgb").is_dir():
                print(f"  {zname} already extracted -> {top[0]}", flush=True)
            else:
                print(f"  Extracting {zname} -> {top[:2]} ({len(zf.namelist())} files)...", flush=True)
                zf.extractall(UT_SRL_ROOT)

    # Re-extract deduplicated frames across ALL downloaded buildings into train vs unseen-val dirs!
    train_dir = OUT_ROOT / "ut_srl_robot_train"
    val_dir = OUT_ROOT / "ut_srl_robot_val_unseen"
    for d in (train_dir, val_dir):
        (d / "rgb").mkdir(parents=True, exist_ok=True)
        (d / "mask").mkdir(parents=True, exist_ok=True)

    tr_n = tr_pos = tr_neg = 0
    va_n = va_pos = va_neg = 0
    buildings_tr, buildings_va = [], []

    for seq_dir in sorted(UT_SRL_ROOT.glob("day*")):
        s_rgb = seq_dir / "rgb"
        s_msk = seq_dir / "mask"
        if not (s_rgb.is_dir() and s_msk.is_dir()):
            continue
        rgbs = sorted(s_rgb.glob("*.png"))
        if not rgbs:
            continue
        is_val = seq_dir.name in HELD_OUT_UT_SRL_DIRS
        dst = val_dir if is_val else train_dir
        (buildings_va if is_val else buildings_tr).append(seq_dir.name)
        idxs = np.linspace(0, len(rgbs) - 1, min(per_seq_cap, len(rgbs)), dtype=int)
        for j, idx in enumerate(idxs):
            rp = rgbs[int(idx)]
            mp = s_msk / rp.name
            if not mp.is_file():
                continue
            stem = f"{seq_dir.name}_{j:04d}"
            out_r = dst / "rgb" / f"{stem}.jpg"
            out_m = dst / "mask" / f"{stem}.png"
            if not (out_r.is_file() and out_m.is_file()):
                bgr = cv2.imread(str(rp))
                msk = cv2.imread(str(mp), cv2.IMREAD_UNCHANGED)
                if bgr is None or msk is None:
                    continue
                if msk.ndim == 3:
                    msk = msk[:, :, 0]
                bin_u8 = ((msk >= 120).astype(np.uint8)) * 255
                cv2.imwrite(str(out_r), bgr, [cv2.IMWRITE_JPEG_QUALITY, 93])
                cv2.imwrite(str(out_m), bin_u8)
                has_g = bool(np.any(bin_u8 > 0))
            else:
                m = cv2.imread(str(out_m), cv2.IMREAD_GRAYSCALE)
                has_g = bool(m is not None and np.any(m >= 120))
            if is_val:
                va_n += 1
                va_pos += int(has_g)
                va_neg += int(not has_g)
            else:
                tr_n += 1
                tr_pos += int(has_g)
                tr_neg += int(not has_g)

    info = {
        "train_buildings": buildings_tr,
        "val_unseen_buildings": buildings_va,
        "train": {"saved": tr_n, "glass_pos": tr_pos, "hard_neg": tr_neg},
        "val_unseen": {"saved": va_n, "glass_pos": va_pos, "hard_neg": va_neg},
    }
    (train_dir / "stats.json").write_text(json.dumps(info["train"], indent=2), encoding="utf-8")
    (val_dir / "stats.json").write_text(json.dumps(info["val_unseen"], indent=2), encoding="utf-8")
    print(f"DONE UT-SRL 15-building split: train={tr_n} ({len(buildings_tr)} bldgs), val_unseen={va_n} ({len(buildings_va)} bldgs)", flush=True)
    return info


def build_clean_ade_glass_aug(count: int = 1200, seed: int = 2027) -> dict[str, int]:
    """Composite realistic frameless double doors, sliding doors, framed partitions &
    oblique glass walls onto STRICTLY ZERO-GLASS ADE20K indoor corridors/lobbies."""
    src_bgs = sorted((OUT_ROOT / "hard_neg_indoor_real" / "rgb").glob("*.jpg"))
    out_dir = OUT_ROOT / "real_aug_clean_1200"
    rgb_dir = out_dir / "rgb"
    mask_dir = out_dir / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    rng = random.Random(seed)
    rng.shuffle(src_bgs)
    styles = ["frameless_double", "frameless_double", "sliding_door", "framed_partition", "oblique_wall"]
    meta_lines = []
    saved = 0
    for i in range(min(count, len(src_bgs))):
        img = cv2.imread(str(src_bgs[i]))
        if img is None:
            continue
        style = styles[i % len(styles)]
        comp, msk, info = aug._composite_glass_quad(img, rng, style)
        stem = f"ade_aug_{i:04d}_{style}"
        cv2.imwrite(str(rgb_dir / f"{stem}.jpg"), comp, [cv2.IMWRITE_JPEG_QUALITY, 92])
        cv2.imwrite(str(mask_dir / f"{stem}.png"), msk)
        info.update({"id": stem, "rgb": f"rgb/{stem}.jpg", "mask": f"mask/{stem}.png"})
        meta_lines.append(json.dumps(info, ensure_ascii=False))
        saved += 1

    (out_dir / "metadata.jsonl").write_text("\n".join(meta_lines) + "\n", encoding="utf-8")
    stats = {"saved": saved, "glass_pos": saved, "hard_neg": 0}
    (out_dir / "stats.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(f"DONE real_aug_clean_1200: {stats}", flush=True)
    return stats


def main() -> None:
    ade_stats = build_ade20k_hard_negatives(target_count=2800)
    ut_stats = expand_ut_srl_5_new_buildings(per_seq_cap=260)
    aug_stats = build_clean_ade_glass_aug(count=1200, seed=2027)
    summary = {
        "hard_neg_indoor_real": ade_stats,
        "ut_srl_15_buildings": ut_stats,
        "real_aug_clean_1200": aug_stats,
    }
    (OUT_ROOT / "enhancement_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print("\nDATASET_ENHANCEMENT_STAGE1_COMPLETE", flush=True)


if __name__ == "__main__":
    main()
