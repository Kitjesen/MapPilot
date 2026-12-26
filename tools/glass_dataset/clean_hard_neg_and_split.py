"""Re-filter ADE20K hard negatives strictly excluding curtain/blind/shutter rooms,
and split 250 unseen zero-glass indoor images into `val_hard_neg_250/` so the
training loop tracks BOTH unseen-building IoU AND real zero-glass FPR."""

from __future__ import annotations

import io
import json
import random
import shutil
from pathlib import Path

import cv2
import numpy as np
import pyarrow.parquet as pq
from PIL import Image

OUT_ROOT = Path(r"d:\inovxio\brain\lingtu\third_party\research\glass\datasets\lingtu_glass_train_v1")
CACHE_ADE = OUT_ROOT / "_parquet_cache" / "ade20k"

FORBIDDEN = (
    "glass", "window", "mirror", "showcase", "display case", "vitrine", "pane",
    "aquarium", "fish tank", "shower", "skylight", "windshield", "greenhouse",
    "conservatory", "french door", "sliding door", "revolving door", "patio door",
    "storefront", "shop window", "glassware", "crystal", "screen door",
    "curtain", "blind", "shutter", "drape", "balcony", "awning", "sunroom",
)

INDOOR_HINTS = (
    "corridor", "hallway", "lobby", "office", "stair", "elevator", "conference",
    "reception", "waiting", "hospital", "hotel", "mall", "airport", "subway",
    "garage", "warehouse", "basement", "classroom", "library", "museum", "gallery",
    "auditorium", "gym", "restaurant", "dining", "cafe", "coffee", "kitchen",
    "living", "room", "atrium", "arcade", "passage", "store", "shop", "supermarket",
    "clinic", "foyer", "vestibule", "indoor", "interior", "entrance", "escalator",
    "bank", "studio", "laboratory", "factory",
)


def main() -> None:
    tr_dir = OUT_ROOT / "hard_neg_indoor_clean"
    va_dir = OUT_ROOT / "val_hard_neg_250"
    for d in (tr_dir, va_dir):
        if d.exists():
            shutil.rmtree(d)
        (d / "rgb").mkdir(parents=True, exist_ok=True)
        (d / "mask").mkdir(parents=True, exist_ok=True)

    kept: list[tuple[bytes, tuple[int, int]]] = []
    target = 2450  # 2,200 train + 250 held-out val
    for pq_p in sorted(CACHE_ADE.glob("*.parquet")):
        if len(kept) >= target:
            break
        pf = pq.ParquetFile(pq_p)
        for batch in pf.iter_batches(batch_size=64, columns=["image", "scene", "objects"]):
            for iv, sc, ob in zip(batch.column(0).to_pylist(), batch.column(1).to_pylist(), batch.column(2).to_pylist()):
                if len(kept) >= target:
                    break
                scenes = " ".join(str(s).lower() for s in (sc or []))
                if "outdoor" in scenes and "indoor" not in scenes:
                    continue
                objs = ob or []
                names = []
                for o in objs:
                    if isinstance(o, dict):
                        names.append(str(o.get("name", "")).lower())
                        names.append(str(o.get("raw_name", "")).lower())
                    else:
                        names.append(str(o).lower())
                if any(b in t for t in names for b in FORBIDDEN):
                    continue
                ok_scene = any(h in scenes for h in INDOOR_HINTS)
                ok_obj = any("wall" in t for t in names) and any(
                    ("floor" in t or "ceiling" in t or "stair" in t or "carpet" in t or "tile" in t) for t in names
                )
                if not (ok_scene or ok_obj):
                    continue
                raw = iv.get("bytes") if isinstance(iv, dict) else iv
                if not raw:
                    continue
                im = Image.open(io.BytesIO(raw)).convert("RGB")
                mw, mh = im.size
                if mw < 240 or mh < 180:
                    continue
                if max(mw, mh) > 800:
                    sf = 800.0 / max(mw, mh)
                    im = im.resize((max(64, int(round(mw * sf))), max(64, int(round(mh * sf)))), Image.BILINEAR)
                buf = io.BytesIO()
                im.save(buf, format="JPEG", quality=91)
                kept.append((buf.getvalue(), im.size))

    rng = random.Random(42)
    rng.shuffle(kept)
    val_items = kept[:250]
    tr_items = kept[250:]

    for dst, items, pref in ((tr_dir, tr_items, "neg_tr"), (va_dir, val_items, "neg_va")):
        for i, (jbytes, (w, h)) in enumerate(items):
            stem = f"{pref}_{i:05d}"
            (dst / "rgb" / f"{stem}.jpg").write_bytes(jbytes)
            cv2.imwrite(str(dst / "mask" / f"{stem}.png"), np.zeros((h, w), dtype=np.uint8))
        (dst / "stats.json").write_text(json.dumps({"saved": len(items), "glass_pos": 0, "hard_neg": len(items)}, indent=2))
    print(f"CLEAN_HARD_NEG_DONE: train={len(tr_items)} val={len(val_items)}", flush=True)


if __name__ == "__main__":
    main()
