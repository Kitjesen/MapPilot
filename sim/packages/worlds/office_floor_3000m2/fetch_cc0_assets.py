#!/usr/bin/env python3
"""Download & convert CC0 Poly Haven PBR textures and 3D glTF models into MuJoCo 4.1 assets.

All downloaded assets are CC0 Public Domain from Poly Haven (https://polyhaven.com).
Converted meshes are written as grounded, Z-up Wavefront .obj parts with UV coordinates
and smooth normals, accompanied by compact RGB/Normal/ORM textures and assets_manifest.json.
"""

from __future__ import annotations

import concurrent.futures
import json
import math
import os
import struct
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

PKG_DIR = Path(__file__).resolve().parent
ASSETS_DIR = PKG_DIR / "assets"
RAW_CACHE = Path(r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\polyhaven_cache")
PBR_DIR = ASSETS_DIR / "pbr"
MESH_DIR = ASSETS_DIR / "meshes"
MANIFEST_OUT = ASSETS_DIR / "assets_manifest.json"

UA = "LingTuOfficeSim/1.0 (CC0 Robotics Digital Twin)"

# Curated CC0 Poly Haven architectural PBR texture sets (Diffuse + nor_gl + arm/ORM)
PBR_TEXTURES: dict[str, dict[str, Any]] = {
    "terrazzo_tiles": {"max_dim": 1024, "albedo_scale": (0.86, 0.84, 0.81)},
    "floor_tiles_06": {"max_dim": 1024, "albedo_scale": (0.84, 0.82, 0.79)},
    "herringbone_parquet": {"max_dim": 1024, "albedo_scale": (0.88, 0.84, 0.78)},
    "laminate_floor_02": {"max_dim": 1024, "albedo_scale": (0.90, 0.88, 0.85)},
    "american_walnut_veneer": {"max_dim": 1024, "albedo_scale": (0.92, 0.88, 0.85)},
    "oak_veneer_01": {"max_dim": 1024, "albedo_scale": (0.92, 0.89, 0.85)},
    "hangar_concrete_floor": {"max_dim": 1024, "albedo_scale": (0.86, 0.87, 0.88)},
    "beige_wall_001": {"max_dim": 1024, "albedo_scale": (0.94, 0.93, 0.91)},
    "grey_plaster": {"max_dim": 1024, "albedo_scale": (0.88, 0.89, 0.90)},
    "marble_01": {"max_dim": 1024, "albedo_scale": (0.90, 0.89, 0.87)},
    "denim_fabric_05": {"max_dim": 512, "albedo_scale": (0.82, 0.88, 0.95)},
    "fabric_pattern_07": {"max_dim": 512, "albedo_scale": (0.72, 0.76, 0.82)},
    "caban": {"max_dim": 512, "albedo_scale": (0.94, 0.90, 0.84)},
    "brown_leather": {"max_dim": 512, "albedo_scale": (0.95, 0.92, 0.90)},
}

# Curated CC0 Poly Haven 3D furniture, plants & office props (gltf 1k -> multi-part Z-up .obj)
CC0_MODELS: list[str] = [
    # Real botanical plants & greenery
    "potted_plant_01",
    "potted_plant_02",
    "potted_plant_04",
    "pachira_aquatica_01",
    "calathea_orbifolia_01",
    "fern_02",
    # Modern seating & sofas
    "Sofa_01",
    "sofa_03",
    "modern_arm_chair_01",
    "mid_century_lounge_chair",
    "bar_chair_round_01",
    "dining_chair_02",
    # Tables, storage & industrial/workshop carts
    "modern_coffee_table_01",
    "coffee_table_round_01",
    "round_wooden_table_01",
    "modern_wooden_cabinet",
    "steel_frame_shelves_01",
    "wooden_display_shelves_01",
    "tool_cart",
    "metal_tool_chest",
    "CoffeeCart_01",
    # Office & architectural props
    "classic_laptop",
    "desk_lamp_arm_01",
    "modern_ceiling_lamp_01",
    "book_encyclopedia_set_01",
    "decorative_book_set_01",
    "binder_notebook",
    "office_notepads",
    "stationery_supplies",
    "ceramic_vase_01",
    "tea_set_01",
    "hanging_picture_frame_01",
    "wall_clock",
    "fire_alarm",
    "security_camera_01",
    "WetFloorSign_01",
    "cardboard_box_01",
    "standing_chalkboard_01",
    # Round 5 lived-in richness, hospitality, lab & safety CC0 props
    "throw_pillows_01",
    "korean_fire_extinguisher_01",
    "hand_truck",
    "industrial_microscope",
    "retro_multimeter",
    "screwdrivers_02",
    "metal_toolbox",
    "industrial_storage_cart",
    "plastic_crate_02",
    "vintage_electric_kettle",
    "plastic_thermos",
    "clipboard",
    "vintage_stapler",
    "standing_picture_frame_01",
    "ceramic_vase_02",
    "ceramic_vase_03",
    "side_table_01",
    "power_box_01",
    "sofa_02",
    "anthurium_botany_01",
    "metal_trash_can",
]


def _fetch_bytes(url: str, cache_path: Path | None = None) -> bytes:
    if cache_path is not None and cache_path.is_file() and cache_path.stat().st_size > 0:
        return cache_path.read_bytes()
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    data = urllib.request.urlopen(req, timeout=40).read()
    if cache_path is not None:
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        cache_path.write_bytes(data)
    return data


def _fetch_json(url: str, cache_path: Path | None = None) -> dict[str, Any]:
    return json.loads(_fetch_bytes(url, cache_path).decode("utf-8"))


def _save_texture_png(
    src_bytes: bytes,
    dst_png: Path,
    *,
    max_dim: int = 512,
    albedo_scale: tuple[float, float, float] | None = None,
    preserve_alpha: bool = False,
) -> tuple[int, int, bool]:
    from io import BytesIO

    img = Image.open(BytesIO(src_bytes))
    has_alpha = preserve_alpha and img.mode in ("RGBA", "LA", "P")
    img = img.convert("RGBA" if has_alpha else "RGB")
    if max(img.size) > max_dim:
        img.thumbnail((max_dim, max_dim), Image.Resampling.LANCZOS)
    if albedo_scale is not None:
        arr = np.asarray(img, dtype=np.float32)
        arr[:, :, 0] *= albedo_scale[0]
        arr[:, :, 1] *= albedo_scale[1]
        arr[:, :, 2] *= albedo_scale[2]
        img = Image.fromarray(np.clip(np.rint(arr), 0, 255).astype(np.uint8), mode=img.mode)
    dst_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(dst_png, format="PNG", optimize=True)
    return img.size[0], img.size[1], has_alpha


def _download_pbr_texture(tex_id: str, spec: dict[str, Any]) -> tuple[str, dict[str, Any]]:
    manifest = _fetch_json(
        f"https://api.polyhaven.com/files/{tex_id}",
        RAW_CACHE / "manifests" / f"tex_{tex_id}.json",
    )
    out: dict[str, Any] = {"id": tex_id}
    max_dim = int(spec.get("max_dim", 1024))
    albedo_scale = spec.get("albedo_scale")

    for role, ph_keys in (
        ("rgb", ("Diffuse",)),
        ("normal", ("nor_gl",)),
        ("orm", ("arm",)),
    ):
        url = ""
        ext = "jpg"
        for pk in ph_keys:
            node = manifest.get(pk, {})
            for res in ("1k", "2k"):
                if res in node:
                    for cand_ext in ("jpg", "png"):
                        if cand_ext in node[res]:
                            url = node[res][cand_ext]["url"]
                            ext = cand_ext
                            break
                if url:
                    break
            if url:
                break
        if not url:
            continue
        raw = _fetch_bytes(url, RAW_CACHE / "pbr" / f"{tex_id}_{role}.{ext}")
        dst_rel = f"pbr/{tex_id}_{role}.png"
        dst_abs = ASSETS_DIR / dst_rel
        _save_texture_png(
            raw,
            dst_abs,
            max_dim=max_dim,
            albedo_scale=albedo_scale if role == "rgb" else None,
            preserve_alpha=False,
        )
        out[role] = dst_rel
    return tex_id, out


# -----------------------------------------------------------------------------
# Pure-Python glTF 2.0 Scene-Graph -> Multi-Material Grounded Z-Up Wavefront OBJ
# -----------------------------------------------------------------------------
_COMP_FMT = {5120: "b", 5121: "B", 5122: "h", 5123: "H", 5125: "I", 5126: "f"}
_TYPE_COUNT = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def _read_accessor(gltf: dict[str, Any], buffers: list[bytes], acc_idx: int) -> np.ndarray:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    buf = buffers[bv["buffer"]]
    comp_fmt = _COMP_FMT[acc["componentType"]]
    n_comp = _TYPE_COUNT[acc["type"]]
    comp_size = struct.calcsize(comp_fmt)
    elem_size = comp_size * n_comp
    stride = bv.get("byteStride") or elem_size
    offset = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    count = acc["count"]
    dtype_map = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
    np_dt = dtype_map[acc["componentType"]]
    if stride == elem_size:
        arr = np.frombuffer(buf, dtype=np_dt, count=count * n_comp, offset=offset)
        arr = arr.reshape((count, n_comp)) if n_comp > 1 else arr
    else:
        rows = []
        for i in range(count):
            start = offset + i * stride
            rows.append(struct.unpack_from(f"<{n_comp}{comp_fmt}", buf, start))
        arr = np.asarray(rows, dtype=np_dt)
        if n_comp == 1:
            arr = arr.reshape((count,))
    if acc.get("normalized") and acc["componentType"] != 5126:
        arr = arr.astype(np.float32) / float(np.iinfo(np_dt).max)
    return arr.astype(np.float32) if acc["componentType"] == 5126 else arr


def _node_local_matrix(node: dict[str, Any]) -> np.ndarray:
    if "matrix" in node:
        return np.asarray(node["matrix"], dtype=np.float64).reshape((4, 4)).T
    M = np.eye(4, dtype=np.float64)
    if "scale" in node:
        sx, sy, sz = node["scale"]
        S = np.diag([sx, sy, sz, 1.0])
    else:
        S = np.eye(4, dtype=np.float64)
    if "rotation" in node:
        x, y, z, w = node["rotation"]
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0.0],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0.0],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)
    else:
        R = np.eye(4, dtype=np.float64)
    T = np.eye(4, dtype=np.float64)
    if "translation" in node:
        T[:3, 3] = node["translation"]
    return T @ R @ S


def _collect_node_transforms(gltf: dict[str, Any]) -> list[tuple[int, np.ndarray]]:
    nodes = gltf.get("nodes", [])
    scenes = gltf.get("scenes", [])
    scene_idx = gltf.get("scene", 0)
    roots = scenes[scene_idx].get("nodes", []) if scenes else list(range(len(nodes)))
    # If any node isn't referenced as a child and scenes is empty, collect roots
    out: list[tuple[int, np.ndarray]] = []

    def walk(nid: int, parent_m: np.ndarray) -> None:
        node = nodes[nid]
        cur_m = parent_m @ _node_local_matrix(node)
        if "mesh" in node:
            out.append((int(node["mesh"]), cur_m))
        for cid in node.get("children", []):
            walk(int(cid), cur_m)

    # Convert glTF (+Y up) -> MuJoCo (+Z up): x' = x, y' = -z, z' = y
    yup_to_zup = np.array([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)
    for r in roots:
        walk(int(r), yup_to_zup)
    return out


def _write_obj(path: Path, verts: np.ndarray, norms: np.ndarray | None, uvs: np.ndarray | None, tris: np.ndarray) -> None:
    lines: list[str] = [f"# CC0 Poly Haven mesh converted for MuJoCo 4.1 ({len(verts)}v, {len(tris)}f)"]
    for v in verts:
        lines.append(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}")
    has_uv = uvs is not None and len(uvs) == len(verts)
    has_n = norms is not None and len(norms) == len(verts)
    if has_uv:
        for uv in uvs:
            lines.append(f"vt {uv[0]:.5f} {1.0 - uv[1]:.5f}")
    if has_n:
        for n in norms:
            lines.append(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}")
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
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _download_and_convert_model(model_id: str) -> tuple[str, dict[str, Any]]:
    manifest = _fetch_json(
        f"https://api.polyhaven.com/files/{model_id}",
        RAW_CACHE / "manifests" / f"model_{model_id}.json",
    )
    gltf_block = manifest.get("gltf", {})
    entry = None
    for res in ("1k", "2k", "4k"):
        if res in gltf_block and "gltf" in gltf_block[res]:
            entry = gltf_block[res]["gltf"]
            break
    if entry is None:
        raise RuntimeError(f"No gltf entry for {model_id}")

    cache_root = RAW_CACHE / "models" / model_id
    gltf_bytes = _fetch_bytes(entry["url"], cache_root / f"{model_id}.gltf")
    gltf = json.loads(gltf_bytes.decode("utf-8"))

    # Download all included binary buffers & textures
    include_map: dict[str, bytes] = {}
    for rel_path, info in entry.get("include", {}).items():
        inc_bytes = _fetch_bytes(info["url"], cache_root / rel_path)
        include_map[rel_path.replace("\\", "/")] = inc_bytes

    # Resolve buffers in index order
    buffers: list[bytes] = []
    for buf_def in gltf.get("buffers", []):
        uri = buf_def["uri"].replace("\\", "/")
        if uri not in include_map:
            # Try matching basename
            for k, v in include_map.items():
                if k.endswith("/" + uri) or k == uri:
                    include_map[uri] = v
                    break
        buffers.append(include_map[uri])

    # Extract geometry grouped by material index
    by_mat: dict[int, list[tuple[np.ndarray, np.ndarray | None, np.ndarray | None, np.ndarray]]] = {}
    all_pts: list[np.ndarray] = []

    for mesh_idx, world_m in _collect_node_transforms(gltf):
        mesh_def = gltf["meshes"][mesh_idx]
        rot_m = world_m[:3, :3]
        det = float(np.linalg.det(rot_m))
        norm_m = np.linalg.inv(rot_m).T if abs(det) > 1e-12 else np.eye(3)
        for prim in mesh_def.get("primitives", []):
            mode = prim.get("mode", 4)
            if mode != 4:  # triangles only
                continue
            attrs = prim.get("attributes", {})
            if "POSITION" not in attrs:
                continue
            pos = _read_accessor(gltf, buffers, attrs["POSITION"]).astype(np.float64)
            pos_h = np.hstack([pos, np.ones((len(pos), 1), dtype=np.float64)])
            v_world = (pos_h @ world_m.T)[:, :3]
            all_pts.append(v_world)

            norms = None
            if "NORMAL" in attrs:
                n_raw = _read_accessor(gltf, buffers, attrs["NORMAL"]).astype(np.float64)
                n_w = n_raw @ norm_m.T
                lens = np.linalg.norm(n_w, axis=1, keepdims=True)
                norms = np.divide(n_w, np.maximum(lens, 1e-9))

            uvs = None
            if "TEXCOORD_0" in attrs:
                uvs = _read_accessor(gltf, buffers, attrs["TEXCOORD_0"]).astype(np.float64)

            if "indices" in prim:
                idx = _read_accessor(gltf, buffers, prim["indices"]).astype(np.int64).reshape((-1, 3))
            else:
                n_v = (len(pos) // 3) * 3
                idx = np.arange(n_v, dtype=np.int64).reshape((-1, 3))
            if det < 0.0:
                idx = idx[:, [0, 2, 1]]

            mat_idx = int(prim.get("material", -1))
            by_mat.setdefault(mat_idx, []).append((v_world, norms, uvs, idx))

    if not all_pts:
        raise RuntimeError(f"Empty mesh geometry for {model_id}")

    stacked = np.vstack(all_pts)
    min_b = stacked.min(axis=0)
    max_b = stacked.max(axis=0)
    # Center XY at 0 and ground bottom cleanly at Z = 0.0
    shift = np.array([0.5 * (min_b[0] + max_b[0]), 0.5 * (min_b[1] + max_b[1]), min_b[2]], dtype=np.float64)
    dims = (max_b - min_b).tolist()

    # Convert textures referenced by glTF materials
    images = gltf.get("images", [])
    textures = gltf.get("textures", [])
    materials = gltf.get("materials", [])

    def resolve_tex_bytes(tex_info: dict[str, Any] | None) -> tuple[str, bytes] | None:
        if not tex_info:
            return None
        ti = int(tex_info["index"])
        src_i = int(textures[ti]["source"])
        uri = images[src_i].get("uri", "").replace("\\", "/")
        if uri in include_map:
            return uri, include_map[uri]
        for k, v in include_map.items():
            if k.endswith("/" + uri) or Path(k).name == Path(uri).name:
                return k, v
        return None

    parts_meta: list[dict[str, Any]] = []
    for part_i, (mat_idx, chunks) in enumerate(sorted(by_mat.items())):
        v_list, n_list, uv_list, t_list = [], [], [], []
        v_off = 0
        all_have_n = all(c[1] is not None for c in chunks)
        all_have_uv = all(c[2] is not None for c in chunks)
        for v_w, n_w, uv_w, tri in chunks:
            v_list.append(v_w - shift)
            if all_have_n:
                n_list.append(n_w)
            if all_have_uv:
                uv_list.append(uv_w)
            t_list.append(tri + v_off)
            v_off += len(v_w)

        verts = np.vstack(v_list)
        norms = np.vstack(n_list) if all_have_n else None
        uvs = np.vstack(uv_list) if all_have_uv else None
        tris = np.vstack(t_list)

        obj_rel = f"meshes/{model_id}_p{part_i}.obj"
        _write_obj(ASSETS_DIR / obj_rel, verts, norms, uvs, tris)

        mat_meta: dict[str, Any] = {
            "base_rgba": [0.85, 0.85, 0.85, 1.0],
            "metallic": 0.0,
            "roughness": 0.65,
            "alpha_mask": False,
        }
        if 0 <= mat_idx < len(materials):
            mdef = materials[mat_idx]
            pbr = mdef.get("pbrMetallicRoughness", {})
            if "baseColorFactor" in pbr:
                mat_meta["base_rgba"] = [float(x) for x in pbr["baseColorFactor"]]
            mat_meta["metallic"] = float(pbr.get("metallicFactor", 0.0))
            mat_meta["roughness"] = float(pbr.get("roughnessFactor", 0.65))
            alpha_mode = mdef.get("alphaMode", "OPAQUE")
            is_alpha = alpha_mode in ("MASK", "BLEND")
            mat_meta["alpha_mask"] = is_alpha

            # Save diffuse, normal, and metallicRoughness (ORM) textures
            for role, tinfo in (
                ("rgb", pbr.get("baseColorTexture")),
                ("normal", mdef.get("normalTexture")),
                ("orm", pbr.get("metallicRoughnessTexture")),
            ):
                resolved = resolve_tex_bytes(tinfo)
                if resolved is not None:
                    _, raw_b = resolved
                    tex_rel = f"meshes/{model_id}_p{part_i}_{role}.png"
                    _save_texture_png(
                        raw_b,
                        ASSETS_DIR / tex_rel,
                        max_dim=512,
                        preserve_alpha=(role == "rgb" and is_alpha),
                    )
                    mat_meta[role] = tex_rel

        parts_meta.append({
            "mesh_name": f"cc0_{model_id}_p{part_i}",
            "obj": obj_rel,
            "verts": int(len(verts)),
            "tris": int(len(tris)),
            "material": mat_meta,
        })

    return model_id, {
        "id": model_id,
        "dims_xyz_m": [round(float(d), 4) for d in dims],
        "parts": parts_meta,
    }


def main() -> None:
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    PBR_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)

    pbr_out: dict[str, Any] = {}
    models_out: dict[str, Any] = {}
    errors: list[str] = []

    print(f"Downloading {len(PBR_TEXTURES)} CC0 PBR texture sets & {len(CC0_MODELS)} CC0 3D models from Poly Haven...", flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        f_tex = {pool.submit(_download_pbr_texture, tid, spec): tid for tid, spec in PBR_TEXTURES.items()}
        f_mod = {pool.submit(_download_and_convert_model, mid): mid for mid in CC0_MODELS}

        for fut in concurrent.futures.as_completed(f_tex):
            tid = f_tex[fut]
            try:
                k, v = fut.result()
                pbr_out[k] = v
                print(f"  [PBR OK] {k}: {[r for r in ('rgb','normal','orm') if r in v]}", flush=True)
            except Exception as e:
                errors.append(f"PBR {tid}: {e}")
                print(f"  [PBR ERR] {tid}: {e}", flush=True)

        for fut in concurrent.futures.as_completed(f_mod):
            mid = f_mod[fut]
            try:
                k, v = fut.result()
                models_out[k] = v
                ntri = sum(p["tris"] for p in v["parts"])
                print(f"  [3D OK]  {k:28s} dims={v['dims_xyz_m']} parts={len(v['parts'])} tris={ntri}", flush=True)
            except Exception as e:
                errors.append(f"Model {mid}: {e}")
                print(f"  [3D ERR] {mid}: {e}", flush=True)

    manifest = {
        "source": "Poly Haven (CC0 Public Domain, https://polyhaven.com)",
        "pbr_textures": dict(sorted(pbr_out.items())),
        "models": dict(sorted(models_out.items())),
        "errors": errors,
    }
    MANIFEST_OUT.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    total_mb = sum(p.stat().st_size for p in ASSETS_DIR.rglob("*") if p.is_file()) / (1024 * 1024)
    print(
        f"\nDone! {len(pbr_out)} PBR sets + {len(models_out)} 3D models saved to {ASSETS_DIR} "
        f"({total_mb:.1f} MB total, {len(errors)} errors)",
        flush=True,
    )


if __name__ == "__main__":
    main()
