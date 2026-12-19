#!/usr/bin/env python3
"""Crop multi-specimen botanical sheets to single lush specimens and decimate oversized CC0 OBJ meshes."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
ASSETS_DIR = PKG_DIR / "assets"
MANIFEST_PATH = ASSETS_DIR / "assets_manifest.json"


def _load_obj(path: Path) -> tuple[np.ndarray, np.ndarray | None, np.ndarray | None, np.ndarray]:
    verts, uvs, norms, tris = [], [], [], []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("v "):
            p = line.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith("vt "):
            p = line.split()
            uvs.append((float(p[1]), float(p[2])))
        elif line.startswith("vn "):
            p = line.split()
            norms.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith("f "):
            toks = line.split()[1:]
            idx = [int(t.split("/")[0]) - 1 for t in toks[:3]]
            tris.append(tuple(idx))
    v = np.asarray(verts, dtype=np.float64)
    uv = np.asarray(uvs, dtype=np.float64) if len(uvs) == len(verts) else None
    n = np.asarray(norms, dtype=np.float64) if len(norms) == len(verts) else None
    t = np.asarray(tris, dtype=np.int64)
    return v, n, uv, t


def _save_obj(path: Path, verts: np.ndarray, norms: np.ndarray | None, uvs: np.ndarray | None, tris: np.ndarray) -> None:
    lines = [f"# Optimized CC0 mesh ({len(verts)}v, {len(tris)}f)"]
    for v in verts:
        lines.append(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}")
    has_uv = uvs is not None and len(uvs) == len(verts)
    has_n = norms is not None and len(norms) == len(verts)
    if has_uv:
        for uv in uvs:
            lines.append(f"vt {uv[0]:.4f} {uv[1]:.4f}")
    if has_n:
        for n in norms:
            lines.append(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}")
    t1 = tris + 1
    if has_uv and has_n:
        for a, b, c in t1:
            lines.append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}")
    elif has_uv:
        for a, b, c in t1:
            lines.append(f"f {a}/{a} {b}/{b} {c}/{c}")
    elif has_n:
        for a, b, c in t1:
            lines.append(f"f {a}//{a} {b}//{b} {c}//{c}")
    else:
        for a, b, c in t1:
            lines.append(f"f {a} {b} {c}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _crop_to_x_band(verts: np.ndarray, norms: np.ndarray | None, uvs: np.ndarray | None, tris: np.ndarray, x_min: float, x_max: float):
    # Keep triangles whose centroids lie in [x_min, x_max]
    tri_cx = verts[tris].mean(axis=1)[:, 0]
    keep_t = (tri_cx >= x_min) & (tri_cx <= x_max)
    sub_t = tris[keep_t]
    if len(sub_t) < 20:
        return verts, norms, uvs, tris
    uniq, inv = np.unique(sub_t.ravel(), return_inverse=True)
    nv = verts[uniq]
    nn = norms[uniq] if norms is not None else None
    nuv = uvs[uniq] if uvs is not None else None
    nt = inv.reshape((-1, 3))
    return nv, nn, nuv, nt


def _cluster_decimate(verts: np.ndarray, norms: np.ndarray | None, uvs: np.ndarray | None, tris: np.ndarray, target_tris: int = 16000):
    if len(tris) <= target_tris:
        return verts, norms, uvs, tris
    bmin = verts.min(axis=0)
    bmax = verts.max(axis=0)
    span = np.maximum(bmax - bmin, 1e-6)
    # Estimate spatial grid cell size to hit ~target_tris
    ratio = (target_tris / float(len(tris))) ** 0.5
    grid_n = max(18, int(round(110 * ratio)))
    cell = float(span.max()) / grid_n
    keys = np.floor((verts - bmin) / max(cell, 1e-5)).astype(np.int64)
    # Include coarse UV bucket so UV seams aren't welded across texture islands
    if uvs is not None:
        uv_k = np.floor(uvs * 16.0).astype(np.int64)
        comb = np.hstack([keys, uv_k])
    else:
        comb = keys
    _, first_idx, inv = np.unique(comb, axis=0, return_index=True, return_inverse=True)
    # Average positions, normals, UVs per cluster
    k_cnt = len(first_idx)
    counts = np.bincount(inv, minlength=k_cnt).astype(np.float64)[:, None]
    nv = np.zeros((k_cnt, 3), dtype=np.float64)
    for c in range(3):
        nv[:, c] = np.bincount(inv, weights=verts[:, c], minlength=k_cnt)
    nv /= counts
    nn = None
    if norms is not None:
        nn = np.zeros((k_cnt, 3), dtype=np.float64)
        for c in range(3):
            nn[:, c] = np.bincount(inv, weights=norms[:, c], minlength=k_cnt)
        nn /= np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-9)
    nuv = None
    if uvs is not None:
        nuv = np.zeros((k_cnt, 2), dtype=np.float64)
        for c in range(2):
            nuv[:, c] = np.bincount(inv, weights=uvs[:, c], minlength=k_cnt)
        nuv /= counts
    nt = inv[tris]
    valid = (nt[:, 0] != nt[:, 1]) & (nt[:, 1] != nt[:, 2]) & (nt[:, 0] != nt[:, 2])
    nt = nt[valid]
    if len(nt) < 50:
        return verts, norms, uvs, tris
    # Compact unused vertices
    uniq, inv2 = np.unique(nt.ravel(), return_inverse=True)
    return (
        nv[uniq],
        nn[uniq] if nn is not None else None,
        nuv[uniq] if nuv is not None else None,
        inv2.reshape((-1, 3)),
    )


def main() -> None:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    models: dict[str, Any] = manifest["models"]

    # Multi-specimen botanical glTF sheets -> isolate single lush central plant!
    single_specimen_bands = {
        "pachira_aquatica_01": (-0.65, 0.65),
        "calathea_orbifolia_01": (-0.52, 0.52),
        "fern_02": (-0.45, 0.45),
    }

    for mid, mdata in models.items():
        all_parts_loaded = []
        for part in mdata["parts"]:
            p_path = ASSETS_DIR / part["obj"]
            v, n, uv, t = _load_obj(p_path)
            if mid in single_specimen_bands:
                x0, x1 = single_specimen_bands[mid]
                v, n, uv, t = _crop_to_x_band(v, n, uv, t, x0, x1)
            if len(t) > 18000:
                old_t = len(t)
                v, n, uv, t = _cluster_decimate(v, n, uv, t, target_tris=14000)
                print(f"  [Decimate] {part['mesh_name']}: {old_t} -> {len(t)} tris", flush=True)
            all_parts_loaded.append((part, p_path, v, n, uv, t))

        # Re-ground & center XY across all parts of this model
        stacked = np.vstack([x[2] for x in all_parts_loaded])
        bmin = stacked.min(axis=0)
        bmax = stacked.max(axis=0)
        shift = np.array([0.5 * (bmin[0] + bmax[0]), 0.5 * (bmin[1] + bmax[1]), bmin[2]], dtype=np.float64)
        mdata["dims_xyz_m"] = [round(float(d), 4) for d in (bmax - bmin)]
        for part, p_path, v, n, uv, t in all_parts_loaded:
            v_shifted = v - shift
            _save_obj(p_path, v_shifted, n, uv, t)
            part["verts"] = int(len(v_shifted))
            part["tris"] = int(len(t))

    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    total_mb = sum(p.stat().st_size for p in ASSETS_DIR.rglob("*") if p.is_file()) / (1024 * 1024)
    print(f"Optimized all CC0 meshes cleanly! Total assets size: {total_mb:.1f} MB", flush=True)
    for k in single_specimen_bands:
        if k in models:
            print(f"  Cropped {k}: dims={models[k]['dims_xyz_m']} tris={sum(p['tris'] for p in models[k]['parts'])}")


if __name__ == "__main__":
    main()
