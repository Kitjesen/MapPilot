"""Track 2: Real-camera physics glass compositor & visual QC contact-sheet builder.

Composites physically plausible frameless double glass doors and aluminum-framed
glass partitions directly onto real indoor camera frames (e.g. UT-SRL low-glass
corridor frames or site photos), applying:
  - Fresnel angle-dependent reflection (blending horizontally flipped interior
    scene + soft ceiling light glare)
  - Subtle architectural tempered-glass green tint + thin bright bevel edge
  - Matte-black tubular H-handles & stainless floor-hinge patch fittings
    (strictly EXCLUDED from the binary glass mask!)
  - Real-camera hard-negative frames (no added glass, mask = all zero)

Also builds side-by-side QC contact sheets for both Track 1 (Blender Cycles 3D)
and Track 2 (Real-Camera Fresnel Augmentation).
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

import cv2
import numpy as np


def _collect_real_backgrounds(data_root: Path, max_glass_ratio: float = 0.005) -> list[tuple[Path, Path | None]]:
    """Collect real indoor frames with little or no pre-existing glass."""
    bg_list: list[tuple[Path, Path | None]] = []
    for seq_dir in sorted(data_root.glob("day*")):
        rgb_dir = seq_dir / "rgb"
        msk_dir = seq_dir / "mask"
        if not rgb_dir.is_dir():
            continue
        rgbs = sorted(rgb_dir.glob("*.png"))
        step = max(1, len(rgbs) // 60)
        for p in rgbs[::step]:
            mp = msk_dir / p.name
            if mp.is_file():
                m = cv2.imread(str(mp), cv2.IMREAD_UNCHANGED)
                if m is None:
                    continue
                if m.ndim == 3:
                    m = m[:, :, 0]
                if float(np.mean(m >= 120)) <= max_glass_ratio:
                    bg_list.append((p, mp))
            else:
                bg_list.append((p, None))
    return bg_list


def _composite_glass_quad(
    img_bgr: np.ndarray,
    rng: random.Random,
    style: str,
) -> tuple[np.ndarray, np.ndarray, dict]:
    h, w = img_bgr.shape[:2]
    out = img_bgr.astype(np.float32)
    mask = np.zeros((h, w), dtype=np.uint8)

    if style == "hard_negative":
        # Mild brightness/contrast jitter on a genuine zero-glass indoor frame.
        alpha = rng.uniform(0.85, 1.15)
        beta = rng.uniform(-12.0, 12.0)
        out = np.clip(out * alpha + beta, 0, 255).astype(np.uint8)
        return out, mask, {"style": style, "glass_pct": 0.0}

    # Ground the glass door/partition from ceiling band down to the floor band
    # so it sits flush with real architecture rather than floating in mid-air.
    if style in ("frameless_double", "sliding_door"):
        x0 = int(w * rng.uniform(0.10, 0.24))
        x1 = int(w * rng.uniform(0.76, 0.90))
        y_top_l = int(h * rng.uniform(0.0, 0.05))
        y_top_r = int(h * rng.uniform(0.0, 0.05))
        y_bot_l = int(h * rng.uniform(0.84, 0.97))
        y_bot_r = int(h * rng.uniform(0.84, 0.97))
    elif style == "oblique_wall":
        # Perspective-angled corridor glass wall receding into depth
        side = rng.choice([-1, 1])
        if side < 0:
            x0, x1 = 0, int(w * rng.uniform(0.55, 0.80))
            y_top_l, y_top_r = 0, int(h * rng.uniform(0.10, 0.22))
            y_bot_l, y_bot_r = h - 1, int(h * rng.uniform(0.72, 0.86))
        else:
            x0, x1 = int(w * rng.uniform(0.20, 0.45)), w - 1
            y_top_l, y_top_r = int(h * rng.uniform(0.10, 0.22)), 0
            y_bot_l, y_bot_r = int(h * rng.uniform(0.72, 0.86)), h - 1
    else:
        # Full-width office glass curtain wall spanning left-to-right
        x0 = 0
        x1 = w - 1
        y_top_l = int(h * rng.uniform(0.0, 0.06))
        y_top_r = int(h * rng.uniform(0.0, 0.06))
        y_bot_l = int(h * rng.uniform(0.82, 0.98))
        y_bot_r = int(h * rng.uniform(0.82, 0.98))
    quad = np.array([[x0, y_top_l], [x1, y_top_r], [x1, y_bot_r], [x0, y_bot_l]], dtype=np.int32)

    poly_mask = np.zeros((h, w), dtype=np.uint8)
    cv2.fillPoly(poly_mask, [quad], 255)

    # Physical Fresnel reflection layer: flipped & slightly blurred interior + diagonal sheen.
    refl = cv2.GaussianBlur(cv2.flip(img_bgr, 1), (9, 9), 2.2).astype(np.float32)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    grad = np.clip(((xx - x0) / max(1.0, x1 - x0)) * 0.7 + ((yy - y_top_l) / max(1.0, y_bot_l - y_top_l)) * 0.3, 0.0, 1.0)
    # Soft diagonal specular ceiling highlight band on the glass pane.
    band_c = rng.uniform(0.25, 0.75)
    sheen = np.exp(-((grad - band_c) ** 2) / (2.0 * rng.uniform(0.08, 0.18) ** 2)) * rng.uniform(18.0, 48.0)

    refl_alpha = rng.uniform(0.14, 0.30)
    tint = np.array([rng.uniform(0.95, 1.01), rng.uniform(0.99, 1.04), rng.uniform(0.92, 0.98)], dtype=np.float32)
    glass_px = poly_mask > 0
    blended = out * (1.0 - refl_alpha) * tint + refl * refl_alpha + sheen[:, :, None]
    out[glass_px] = np.clip(blended[glass_px], 0, 255)
    mask[glass_px] = 255

    # Vertical seam gap + matte-black tubular H-handles (frameless double door)
    # or dark aluminum mullions (framed office partition). Opaque hardware is
    # carved OUT of the glass mask so boundaries stay sharp and physically true.
    xm = (x0 + x1) // 2
    yt_m = (y_top_l + y_top_r) // 2
    yb_m = (y_bot_l + y_bot_r) // 2

    if style == "frameless_double":
        # 3 px vertical center seam + bright tempered green edge highlight
        cv2.line(out, (xm, yt_m), (xm, yb_m), (50, 75, 55), 2, cv2.LINE_AA)
        cv2.line(out, (xm + 2, yt_m), (xm + 2, yb_m), (185, 220, 200), 1, cv2.LINE_AA)
        cv2.line(mask, (xm, yt_m), (xm, yb_m), 0, 2)

        # Dual matte-black tubular H-handles flanking the center seam
        h_span = yb_m - yt_m
        hy0 = int(yt_m + h_span * rng.uniform(0.32, 0.42))
        hy1 = int(yt_m + h_span * rng.uniform(0.68, 0.78))
        hw = max(5, int((x1 - x0) * 0.018))
        gap = max(14, int((x1 - x0) * 0.045))
        for hx in (xm - gap, xm + gap):
            cv2.rectangle(out, (hx - hw // 2, hy0), (hx + hw // 2, hy1), (22, 24, 28), -1)
            cv2.line(out, (hx - hw // 2 + 1, hy0), (hx - hw // 2 + 1, hy1), (80, 84, 92), 1)
            cv2.rectangle(mask, (hx - hw // 2, hy0), (hx + hw // 2, hy1), 0, -1)

        # Stainless floor patch fittings at bottom outer corners
        pf_w = max(16, int((x1 - x0) * 0.06))
        pf_h = max(10, int(h_span * 0.045))
        for pfx0, pfy in ((x0, y_bot_l), (x1 - pf_w, y_bot_r)):
            cv2.rectangle(out, (pfx0, pfy - pf_h), (pfx0 + pf_w, pfy), (175, 180, 185), -1)
            cv2.rectangle(mask, (pfx0, pfy - pf_h), (pfx0 + pf_w, pfy), 0, -1)

        # Subtle top edge highlight & faint floor bounce glow
        cv2.line(out, (x0, y_bot_l), (x1, y_bot_r), (140, 175, 160), 2, cv2.LINE_AA)

    elif style == "sliding_door":
        # Commercial automatic sliding door: overhead sensor beam + vertical aluminum stiles + frosted band
        bar_h = max(14, h // 22)
        cv2.rectangle(out, (x0, y_top_l), (x1, y_top_l + bar_h), (28, 30, 34), -1)
        cv2.rectangle(mask, (x0, y_top_l), (x1, y_top_l + bar_h), 0, -1)
        thick = max(6, int((x1 - x0) * 0.02))
        for f in (0.0, 0.25, 0.50, 0.75, 1.0):
            mx = int(x0 + f * (x1 - x0))
            mt = int(y_top_l + f * (y_top_r - y_top_l))
            mb = int(y_bot_l + f * (y_bot_r - y_bot_l))
            cv2.line(out, (mx, mt), (mx, mb), (36, 38, 42), thick, cv2.LINE_AA)
            cv2.line(mask, (mx, mt), (mx, mb), 0, thick)
        # Mandatory translucent safety frost stripe
        sy = int(0.5 * (y_top_l + y_bot_l))
        spx = (np.abs(yy - sy) <= max(6, h // 40)) & (mask > 0)
        out[spx] = np.clip(out[spx] * 0.55 + 225.0 * 0.45, 0, 255)

    else:  # framed_partition / oblique_wall
        frame_c = (32, 34, 38) if rng.random() < 0.7 else (155, 160, 166)
        thick = max(7, int((x1 - x0) * 0.024))
        cv2.polylines(out, [quad], True, frame_c, thick, cv2.LINE_AA)
        cv2.polylines(mask, [quad], True, 0, thick)
        n_div = rng.choice([1, 2])
        for d in range(1, n_div + 1):
            f = d / (n_div + 1)
            mx = int(x0 + f * (x1 - x0))
            mt = int(y_top_l + f * (y_top_r - y_top_l))
            mb = int(y_bot_l + f * (y_bot_r - y_bot_l))
            cv2.line(out, (mx, mt), (mx, mb), frame_c, max(5, thick - 2), cv2.LINE_AA)
            cv2.line(mask, (mx, mt), (mx, mb), 0, max(5, thick - 2))

    # Optional faint horizontal safety frost stripe across glass
    if rng.random() < 0.30:
        sy_l = int(y_top_l + 0.55 * (y_bot_l - y_top_l))
        sy_r = int(y_top_r + 0.55 * (y_bot_r - y_top_r))
        stripe_m = np.zeros((h, w), dtype=np.uint8)
        cv2.line(stripe_m, (x0, sy_l), (x1, sy_r), 255, max(8, h // 32))
        spx = (stripe_m > 0) & (mask > 0)
        out[spx] = np.clip(out[spx] * 0.65 + 225.0 * 0.35, 0, 255)

    out_u8 = np.clip(out, 0, 255).astype(np.uint8)
    return out_u8, mask, {"style": style, "glass_pct": round(float(np.mean(mask > 0)) * 100.0, 2)}


def make_contact_sheet(sample_dir: Path, out_png: Path, title: str, max_items: int = 12) -> None:
    meta_p = sample_dir / "metadata.jsonl"
    rows = [json.loads(ln) for ln in meta_p.read_text(encoding="utf-8").splitlines() if ln.strip()]
    # Pick evenly spaced samples across all archetypes/styles
    idxs = np.linspace(0, len(rows) - 1, min(max_items, len(rows)), dtype=int)
    picked = [rows[int(i)] for i in idxs]

    cols = 4
    n_rows = math.ceil(len(picked) / cols)
    tw, th = 320, 240
    # Each cell displays top=RGB, bottom=RGB+Green Mask overlay side by side (640x240)
    cell_w, cell_h = tw * 2 + 8, th + 28
    sheet = np.full((n_rows * cell_h + 44, cols * cell_w + 16, 3), (18, 22, 28), dtype=np.uint8)
    cv2.putText(sheet, title, (16, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (240, 245, 250), 2, cv2.LINE_AA)

    for idx, row in enumerate(picked):
        r, c = divmod(idx, cols)
        y0 = 44 + r * cell_h
        x0 = 8 + c * cell_w
        rgb = cv2.imread(str(sample_dir / row["rgb"]))
        msk = cv2.imread(str(sample_dir / row["mask"]), cv2.IMREAD_GRAYSCALE)
        if rgb is None or msk is None:
            continue
        rgb_s = cv2.resize(rgb, (tw, th), interpolation=cv2.INTER_AREA)
        msk_s = cv2.resize(msk, (tw, th), interpolation=cv2.INTER_NEAREST) > 127

        ov = rgb_s.astype(np.float32)
        if np.any(msk_s):
            ov[msk_s] = 0.45 * ov[msk_s] + 0.55 * np.array([70, 220, 45], np.float32)  # BGR emerald
        ov_u8 = np.clip(ov, 0, 255).astype(np.uint8)
        cnts, _ = cv2.findContours(msk_s.astype(np.uint8) * 255, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(ov_u8, cnts, -1, (255, 220, 0), 1)

        sheet[y0 + 22 : y0 + 22 + th, x0 : x0 + tw] = rgb_s
        sheet[y0 + 22 : y0 + 22 + th, x0 + tw + 4 : x0 + 2 * tw + 4] = ov_u8
        pct = float(np.mean(msk > 127)) * 100.0
        tag = row.get("archetype") or row.get("style") or row["id"]
        extra = f" pitch={row['pitch_deg']:+.0f}d" if "pitch_deg" in row else ""
        lbl = f"{tag}{extra} | glass {pct:.1f}%"
        cv2.putText(sheet, lbl[:48], (x0 + 2, y0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (215, 225, 238), 1, cv2.LINE_AA)

    out_png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_png), sheet)
    print(f"Saved QC contact sheet: {out_png}", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description="Real-camera physics glass compositor + QC sheets")
    ap.add_argument("--data-root", type=Path, default=Path(r"third_party\research\glass\datasets\ut-srl"))
    ap.add_argument("--out", type=Path, default=Path(r"test_results\glass\synthetic_samples\real_aug"))
    ap.add_argument("--blender-dir", type=Path, default=Path(r"test_results\glass\synthetic_samples\blender_cycles"))
    ap.add_argument("--qc-dir", type=Path, default=Path(r"test_results\glass"))
    ap.add_argument("--count", type=int, default=16)
    ap.add_argument("--seed", type=int, default=101)
    args = ap.parse_args()

    rng = random.Random(args.seed)
    bgs = _collect_real_backgrounds(args.data_root, max_glass_ratio=0.005)
    if len(bgs) < 8:
        bgs = _collect_real_backgrounds(args.data_root, max_glass_ratio=0.03)
    if not bgs:
        raise SystemExit(f"No low-glass background frames found under {args.data_root}")
    rng.shuffle(bgs)

    rgb_dir = args.out / "rgb"
    mask_dir = args.out / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    styles = ["frameless_double", "sliding_door", "framed_partition", "oblique_wall", "hard_negative"]
    meta_lines = []
    for i in range(args.count):
        bg_p, _ = bgs[i % len(bgs)]
        img = cv2.imread(str(bg_p))
        if img is None:
            continue
        style = styles[i % len(styles)]
        comp, msk, info = _composite_glass_quad(img, rng, style)
        stem = f"aug_{i:04d}_{style}"
        cv2.imwrite(str(rgb_dir / f"{stem}.png"), comp)
        cv2.imwrite(str(mask_dir / f"{stem}.png"), msk)
        info.update({"id": stem, "rgb": f"rgb/{stem}.png", "mask": f"mask/{stem}.png", "source_bg": bg_p.name})
        meta_lines.append(json.dumps(info, ensure_ascii=False))

    (args.out / "metadata.jsonl").write_text("\n".join(meta_lines) + "\n", encoding="utf-8")
    print(f"SYNTH_REAL_AUG_DONE: {len(meta_lines)} pairs in {args.out}", flush=True)

    if (args.blender_dir / "metadata.jsonl").is_file():
        make_contact_sheet(
            args.blender_dir,
            args.qc_dir / "08_synth_blender_cycles_samples.png",
            "Track 1: Blender 4.5 Cycles Raytraced Glass Dataset (Left=RGB, Right=Pixel-Exact GT Mask)",
            max_items=12,
        )
    make_contact_sheet(
        args.out,
        args.qc_dir / "09_synth_real_camera_aug_samples.png",
        "Track 2: Real-Camera Fresnel Glass Composite Samples (Left=RGB, Right=Exact GT Mask)",
        max_items=8,
    )


if __name__ == "__main__":
    main()
