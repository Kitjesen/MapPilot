"""Ground PBR texture mutation and low-profile micro-terrain injection."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter
from sim.tools.vln_sim.contracts import SemanticObject
from sim.tools.vln_sim.mutator.base_worlds import SpawnZone

MAX_MICRO_TERRAIN_H_M = 0.08

GROUND_PRESETS: tuple[str, ...] = (
    "terrazzo_clean",
    "marble_wet_reflective",
    "dark_carpet",
    "concrete_worn",
    "gravel_patch",
    "tile_checker",
)

_FLOOR_MAT_HINTS = (
    "floor_stone",
    "floor_corridor",
    "floor_concrete",
    "asphalt",
    "concrete",
    "gravel",
    "terrain_ground",
)


@dataclass(frozen=True)
class _PresetSpec:
    roughness_range: tuple[float, float]
    reflectance_range: tuple[float, float]
    specular_range: tuple[float, float]
    texrepeat: tuple[float, float]
    rgba: str
    normal_strength: float


_PRESET_SPECS: dict[str, _PresetSpec] = {
    "terrazzo_clean": _PresetSpec(
        roughness_range=(0.28, 0.42),
        reflectance_range=(0.12, 0.22),
        specular_range=(0.20, 0.34),
        texrepeat=(0.45, 0.45),
        rgba="0.82 0.81 0.79 1",
        normal_strength=1.8,
    ),
    "marble_wet_reflective": _PresetSpec(
        roughness_range=(0.06, 0.14),
        reflectance_range=(0.38, 0.55),
        specular_range=(0.58, 0.82),
        texrepeat=(0.36, 0.36),
        rgba="0.80 0.82 0.84 1",
        normal_strength=1.2,
    ),
    "dark_carpet": _PresetSpec(
        roughness_range=(0.86, 0.96),
        reflectance_range=(0.01, 0.04),
        specular_range=(0.04, 0.10),
        texrepeat=(0.55, 0.55),
        rgba="0.88 0.89 0.92 1",
        normal_strength=2.8,
    ),
    "concrete_worn": _PresetSpec(
        roughness_range=(0.56, 0.78),
        reflectance_range=(0.04, 0.10),
        specular_range=(0.10, 0.22),
        texrepeat=(0.32, 0.32),
        rgba="0.78 0.79 0.80 1",
        normal_strength=3.0,
    ),
    "gravel_patch": _PresetSpec(
        roughness_range=(0.85, 0.96),
        reflectance_range=(0.01, 0.03),
        specular_range=(0.05, 0.12),
        texrepeat=(0.50, 0.50),
        rgba="0.80 0.78 0.74 1",
        normal_strength=4.2,
    ),
    "tile_checker": _PresetSpec(
        roughness_range=(0.24, 0.44),
        reflectance_range=(0.14, 0.26),
        specular_range=(0.26, 0.42),
        texrepeat=(0.48, 0.48),
        rgba="0.84 0.84 0.84 1",
        normal_strength=2.6,
    ),
}


@dataclass(frozen=True)
class GroundMutationResult:
    preset: str
    rewired_materials: tuple[str, ...]
    texture_relpaths: tuple[str, str, str]
    reflectance: float
    specular: float
    roughness: float
    micro_terrain_objects: tuple[SemanticObject, ...]


def _fbm(
    size: int,
    rng: np.random.Generator,
    octaves: tuple[tuple[float, float], ...] = ((10.0, 0.50), (3.5, 0.32), (1.2, 0.18)),
) -> np.ndarray:
    acc = np.zeros((size, size), dtype=np.float32)
    for sigma, weight in octaves:
        noise = rng.random((size, size), dtype=np.float32)
        acc += gaussian_filter(noise, sigma=sigma, mode="wrap") * weight
    lo = float(acc.min())
    span = max(float(acc.max()) - lo, 1e-6)
    return (acc - lo) / span


def _height_to_normal(height: np.ndarray, strength: float) -> np.ndarray:
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    gy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    nx, ny, nz = -gx, -gy, np.ones_like(height, dtype=np.float32)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    rgb = np.stack((nx * inv * 0.5 + 0.5, ny * inv * 0.5 + 0.5, nz * inv * 0.5 + 0.5), axis=-1)
    return np.clip(rgb * 255.0, 0.0, 255.0).astype(np.uint8)


def _synthesize_pbr(
    preset: str,
    size: int,
    rng: np.random.Generator,
    rough_target: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (albedo_u8, height_f32, ao_f32, rough_f32) for a ground preset."""
    n1 = _fbm(size, rng, ((12.0, 0.52), (4.0, 0.30), (1.2, 0.18)))
    n2 = _fbm(size, rng, ((5.0, 0.45), (1.6, 0.55)))
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) / float(size)

    if preset == "terrazzo_clean":
        base = np.zeros((size, size, 3), dtype=np.float32)
        base[..., 0] = 204.0 + (n1 - 0.5) * 14.0
        base[..., 1] = 199.0 + (n1 - 0.5) * 14.0
        base[..., 2] = 191.0 + (n1 - 0.5) * 12.0
        chips = rng.random((size, size), dtype=np.float32)
        dark_mask = gaussian_filter((chips > 0.965).astype(np.float32), sigma=1.1, mode="wrap") > 0.14
        warm_mask = gaussian_filter((chips < 0.032).astype(np.float32), sigma=1.1, mode="wrap") > 0.14
        base[dark_mask] = np.array([108.0, 105.0, 101.0], dtype=np.float32)
        base[warm_mask] = np.array([178.0, 152.0, 126.0], dtype=np.float32)
        joint = ((np.arange(size) % (size // 4)) < 2)[:, None] | ((np.arange(size) % (size // 4)) < 2)[None, :]
        base[joint] *= 0.78
        height = np.where(joint, 0.35, 0.72 + 0.18 * n2)
        ao = np.where(joint, 0.65, 0.90 + 0.08 * n1)
        rough = np.clip(rough_target + (n2 - 0.5) * 0.10 + joint * 0.18, 0.08, 0.95)
        return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough

    if preset == "marble_wet_reflective":
        phase = 2.0 * math.pi * (xx * 2.0 + yy * 1.0) + 4.2 * n1 + 1.6 * n2
        vein = np.abs(np.sin(phase)) ** 0.35
        v_tone = 148.0 + 74.0 * vein + (n2 - 0.5) * 10.0
        base = np.stack((v_tone * 0.97, v_tone * 0.99, v_tone * 1.03), axis=-1)
        puddle = np.clip((n1 - 0.42) * 2.2, 0.0, 1.0)
        base *= (1.0 - 0.10 * puddle)[..., None]
        height = 0.78 + 0.12 * vein + 0.06 * n2
        ao = 0.92 + 0.06 * vein
        rough = np.clip(rough_target * (1.0 - 0.45 * puddle) + (1.0 - vein) * 0.04, 0.04, 0.24)
        return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough

    if preset == "dark_carpet":
        weave = 0.5 * (np.sin(2.0 * math.pi * xx * 64.0) * np.sin(2.0 * math.pi * yy * 64.0) + 1.0)
        tile = ((np.arange(size) % (size // 4)) < 2)[:, None] | ((np.arange(size) % (size // 4)) < 2)[None, :]
        shade = 48.0 + 18.0 * n1 + 10.0 * n2 + 6.0 * weave
        tint_r, tint_g, tint_b = rng.uniform(0.88, 1.04), rng.uniform(0.92, 1.06), rng.uniform(1.02, 1.18)
        base = np.stack((shade * tint_r, shade * tint_g, shade * tint_b), axis=-1)
        base[tile] *= 0.75
        height = np.where(tile, 0.25, 0.50 + 0.25 * weave + 0.20 * n2)
        ao = np.where(tile, 0.58, 0.76 + 0.20 * n1)
        rough = np.clip(rough_target + (n2 - 0.5) * 0.08, 0.78, 0.98)
        return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough

    if preset == "concrete_worn":
        joint = ((np.arange(size) % (size // 2)) < 2)[:, None] | ((np.arange(size) % (size // 2)) < 2)[None, :]
        speck = (rng.random((size, size), dtype=np.float32) > 0.92).astype(np.float32)
        scuff = np.clip((n1 - 0.55) * 2.4, 0.0, 1.0)
        v = 118.0 + 30.0 * (n1 - 0.5) + 18.0 * (n2 - 0.5) + 16.0 * speck - 16.0 * scuff
        v[joint] *= 0.58
        base = np.stack((v * 1.00, v * 0.99, v * 0.97), axis=-1)
        height = np.where(joint, 0.20, np.clip(0.45 * n1 + 0.40 * n2 + 0.15 * speck, 0.0, 1.0))
        ao = np.where(joint, 0.52, np.clip(0.76 + 0.22 * height, 0.45, 1.0))
        rough = np.clip(rough_target - 0.14 * scuff + (n2 - 0.5) * 0.14, 0.35, 0.95)
        return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough

    if preset == "gravel_patch":
        pebble = _fbm(size, rng, ((2.2, 0.45), (0.9, 0.55)))
        granule = rng.random((size, size), dtype=np.float32)
        v = 96.0 + 48.0 * (pebble - 0.5) + 24.0 * (n1 - 0.5)
        v += (granule > 0.88).astype(np.float32) * 32.0
        v -= (granule < 0.12).astype(np.float32) * 26.0
        base = np.stack((v * 1.05, v * 0.99, v * 0.90), axis=-1)
        height = np.clip(0.55 * pebble + 0.30 * n2 + 0.15 * granule, 0.0, 1.0)
        ao = np.clip(0.55 + 0.45 * height, 0.38, 1.0)
        rough = np.clip(rough_target + (0.5 - pebble) * 0.12, 0.78, 0.98)
        return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough

    # tile_checker
    tiles = 4
    ix = (np.floor(xx * tiles).astype(np.int32) + np.floor(yy * tiles).astype(np.int32)) % 2
    step = size // tiles
    grout = ((np.arange(size) % step) < 3)[:, None] | ((np.arange(size) % step) < 3)[None, :]
    light_v = 202.0 + (n1 - 0.5) * 16.0
    dark_v = 74.0 + (n1 - 0.5) * 14.0
    v = np.where(ix == 0, light_v, dark_v) + (n2 - 0.5) * 8.0
    v = np.where(grout, 110.0, v)
    base = np.stack((v * 1.00, v * 0.99, v * 0.97), axis=-1)
    height = np.where(grout, 0.25, 0.80 + 0.12 * n2)
    ao = np.where(grout, 0.55, 0.92 + 0.06 * n1)
    rough = np.clip(rough_target + grout * 0.32 + (n2 - 0.5) * 0.08, 0.12, 0.96)
    return np.clip(base, 0, 255).astype(np.uint8), height, ao, rough


def _write_pbr_triplet(
    tex_dir: Path,
    stem: str,
    preset: str,
    size: int,
    rng: np.random.Generator,
    rough_target: float,
    normal_strength: float,
) -> tuple[str, str, str]:
    tex_dir.mkdir(parents=True, exist_ok=True)
    alb, height, ao, rough = _synthesize_pbr(preset, size, rng, rough_target)
    nrm = _height_to_normal(height, normal_strength)
    metal = np.zeros_like(ao, dtype=np.float32)
    orm = np.stack(
        (
            np.clip(ao * 255.0, 0.0, 255.0),
            np.clip(rough * 255.0, 0.0, 255.0),
            np.clip(metal * 255.0, 0.0, 255.0),
        ),
        axis=-1,
    ).astype(np.uint8)

    paths = (f"{stem}_alb.png", f"{stem}_nrm.png", f"{stem}_orm.png")
    Image.fromarray(alb).save(tex_dir / paths[0])
    Image.fromarray(nrm).save(tex_dir / paths[1])
    Image.fromarray(orm).save(tex_dir / paths[2])
    return (f"textures/{paths[0]}", f"textures/{paths[1]}", f"textures/{paths[2]}")


def _ensure_material(asset: ET.Element, name: str, **attrs: str) -> None:
    for elem in asset.findall("material"):
        if elem.get("name") == name:
            return
    ET.SubElement(asset, "material", {"name": name, **attrs})


def _find_floor_materials(
    xml_root: ET.Element,
) -> tuple[list[ET.Element], set[str], list[ET.Element]]:
    """Return (floor_only_materials, hfield_material_names, shared_floor_geoms)."""
    asset = xml_root.find("asset")
    wb = xml_root.find("worldbody")
    if asset is None:
        return [], set(), []

    hfield_mats: set[str] = set()
    floor_geoms_by_mat: dict[str, list[ET.Element]] = {}
    non_floor_mats: set[str] = set()

    if wb is not None:
        for geom in wb.iter("geom"):
            mat = geom.get("material", "")
            if not mat:
                continue
            gtype = geom.get("type", "")
            gname = geom.get("name", "").lower()
            is_floor = (
                gtype in ("hfield", "plane")
                or any(
                    k in gname
                    for k in ("ground", "floor", "inlay_blvd", "inlay_ave", "road_", "apron", "pad")
                )
            )
            if gtype == "hfield":
                hfield_mats.add(mat)
            if is_floor:
                floor_geoms_by_mat.setdefault(mat, []).append(geom)
            else:
                non_floor_mats.add(mat)

    targets: list[ET.Element] = []
    shared_geoms: list[ET.Element] = []
    seen: set[str] = set()
    for mat in asset.findall("material"):
        mname = mat.get("name", "")
        if mname not in floor_geoms_by_mat and mname not in _FLOOR_MAT_HINTS:
            continue
        if mname in non_floor_mats:
            # Avoid overwriting materials shared with vertical structures (e.g., concrete docks).
            shared_geoms.extend(floor_geoms_by_mat.get(mname, ()))
            continue
        if mname not in seen:
            seen.add(mname)
            targets.append(mat)
    return targets, hfield_mats, shared_geoms


def _aabb_clear(
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    footprints: Sequence[tuple[float, float, float, float]],
    margin: float,
) -> bool:
    for fx0, fy0, fx1, fy1 in footprints:
        if x1 + margin > fx0 and x0 - margin < fx1 and y1 + margin > fy0 and y0 - margin < fy1:
            return False
    return True


def _add_micro_strip(
    wb: ET.Element,
    strip_id: str,
    kind: str,
    cx: float,
    cy: float,
    floor_z: float,
    yaw: float,
    width_m: float,
    rng: np.random.Generator,
) -> SemanticObject:
    """Emit a walkable low-profile 3D micro-terrain strip strictly <= 0.08 m tall."""
    # Local +X is strip travel direction; local +Y is strip span across corridor.
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    def _emit_box(suffix: str, lx: float, ly: float, lz: float, hx: float, hy: float, hz: float, mat: str, pitch: float = 0.0) -> None:
        wx = cx + cos_y * lx - sin_y * ly
        wy = cy + sin_y * lx + cos_y * ly
        wz = floor_z + lz
        ET.SubElement(
            wb,
            "geom",
            {
                "name": f"{strip_id}_{suffix}",
                "type": "box",
                "pos": f"{wx:.4f} {wy:.4f} {wz:.4f}",
                "euler": f"0.0000 {pitch:.5f} {yaw:.5f}",
                "size": f"{hx:.4f} {hy:.4f} {hz:.4f}",
                "material": mat,
                "contype": "1",
                "conaffinity": "1",
                "condim": "3",
                "friction": "0.95 0.02 0.001",
            },
        )

    hy = 0.5 * width_m
    if kind == "speed_bump":
        h = float(rng.uniform(0.042, 0.062))
        run = float(rng.uniform(0.38, 0.48))
        _emit_box("base", 0.0, 0.0, 0.25 * h, 0.5 * run, hy, 0.25 * h, "mut_mt_rubber")
        _emit_box("crown", 0.0, 0.0, 0.5 * h, 0.26 * run, hy, 0.5 * h, "mut_mt_yellow")
        return SemanticObject(
            id=strip_id,
            semantic_class="speed_bump",
            label_zh="减速带",
            position_m=(cx, cy, floor_z + 0.5 * h),
            size_m=(run, width_m, h),
            yaw_rad=yaw,
            collision=True,
            searchable=False,
        )

    if kind == "cable_ramp":
        h = float(rng.uniform(0.036, 0.052))
        run = float(rng.uniform(0.36, 0.46))
        _emit_box("pad", 0.0, 0.0, 0.24 * h, 0.5 * run, hy, 0.24 * h, "mut_mt_rubber")
        _emit_box("deck", 0.0, 0.0, 0.5 * h, 0.28 * run, hy, 0.5 * h, "mut_mt_yellow")
        return SemanticObject(
            id=strip_id,
            semantic_class="cable_ramp",
            label_zh="线缆过桥板",
            position_m=(cx, cy, floor_z + 0.5 * h),
            size_m=(run, width_m, h),
            yaw_rad=yaw,
            collision=True,
            searchable=False,
        )

    if kind == "low_curb_strip":
        h = float(rng.uniform(0.030, 0.052))
        run = float(rng.uniform(0.22, 0.32))
        _emit_box("curb", 0.0, 0.0, 0.5 * h, 0.5 * run, hy, 0.5 * h, "mut_mt_curb")
        return SemanticObject(
            id=strip_id,
            semantic_class="low_curb_strip",
            label_zh="低矮路缘条",
            position_m=(cx, cy, floor_z + 0.5 * h),
            size_m=(run, width_m, h),
            yaw_rad=yaw,
            collision=True,
            searchable=False,
        )

    # shallow_ramp_plate: flat plateau + two gently inclined ramp plates <= 0.072 m peak.
    h = float(rng.uniform(0.048, 0.070))
    plat_len = 0.42
    ramp_len = 0.48
    thick = 0.014
    angle = math.asin(min(0.14, max(0.03, (h - thick) / ramp_len)))
    peak_z = min(MAX_MICRO_TERRAIN_H_M - 0.004, h)
    # Center tilted plates so top crest never exceeds peak_z and toe sits near floor_z.
    ramp_cz = max(0.5 * thick, peak_z - 0.5 * ramp_len * math.sin(angle) - 0.5 * thick * math.cos(angle))
    offset_x = 0.5 * plat_len + 0.5 * ramp_len * math.cos(angle)
    _emit_box("plateau", 0.0, 0.0, 0.5 * peak_z, 0.5 * plat_len, hy, 0.5 * peak_z, "mut_mt_steel")
    _emit_box("ramp_neg", -offset_x, 0.0, ramp_cz, 0.5 * ramp_len, hy, 0.5 * thick, "mut_mt_steel", pitch=-angle)
    _emit_box("ramp_pos", offset_x, 0.0, ramp_cz, 0.5 * ramp_len, hy, 0.5 * thick, "mut_mt_steel", pitch=angle)
    total_run = plat_len + 2.0 * ramp_len * math.cos(angle)
    return SemanticObject(
        id=strip_id,
        semantic_class="shallow_ramp_plate",
        label_zh="缓坡踏板",
        position_m=(cx, cy, floor_z + 0.5 * peak_z),
        size_m=(total_run, width_m, peak_z),
        yaw_rad=yaw,
        collision=True,
        searchable=False,
    )


class GroundMutator:
    """Mutates floor PBR textures/materials and injects walkable micro-terrain."""

    def __init__(self, tex_size: int = 256) -> None:
        self.tex_size = int(tex_size)

    def apply(
        self,
        xml_root: ET.Element,
        out_dir: Path,
        *,
        preset: str = "auto",
        micro_terrain_enabled: bool = True,
        spawnable_zones: Sequence[SpawnZone] = (),
        existing_footprints: Sequence[tuple[float, float, float, float]] = (),
        safe_points_xy: Sequence[tuple[float, float]] = (),
        world_kind: str = "indoor",
        rng: np.random.Generator | None = None,
    ) -> GroundMutationResult:
        gen = rng if rng is not None else np.random.default_rng(0)
        if preset == "auto":
            chosen = str(GROUND_PRESETS[int(gen.integers(0, len(GROUND_PRESETS)))])
        elif preset in _PRESET_SPECS:
            chosen = preset
        else:
            raise ValueError(f"unknown ground_preset {preset!r} (expected 'auto' or {GROUND_PRESETS})")

        spec = _PRESET_SPECS[chosen]
        roughness = float(gen.uniform(*spec.roughness_range))
        reflectance = float(gen.uniform(*spec.reflectance_range))
        specular = float(gen.uniform(*spec.specular_range))

        stem = f"mut_ground_{chosen}"
        alb_rel, nrm_rel, orm_rel = _write_pbr_triplet(
            Path(out_dir) / "textures",
            stem,
            chosen,
            self.tex_size,
            gen,
            roughness,
            spec.normal_strength,
        )

        asset = xml_root.find("asset")
        if asset is None:
            asset = ET.SubElement(xml_root, "asset")

        tex_names = (f"tex_{stem}_alb", f"tex_{stem}_nrm", f"tex_{stem}_orm")
        existing_tex = {t.get("name") for t in asset.findall("texture")}
        for tname, rel in zip(tex_names, (alb_rel, nrm_rel, orm_rel)):
            if tname not in existing_tex:
                # MuJoCo 4.1 Filament infers color spaces from layer roles; never set colorspace.
                ET.SubElement(asset, "texture", {"name": tname, "type": "2d", "file": rel})

        floor_mats, hfield_mats, shared_floor_geoms = _find_floor_materials(xml_root)
        rewired: list[str] = []
        rep_scale = float(gen.uniform(0.88, 1.15))
        rep_x = spec.texrepeat[0] * rep_scale
        rep_y = spec.texrepeat[1] * rep_scale

        def _populate_pbr_mat(mat_elem: ET.Element, *, is_hfield: bool) -> None:
            # Strip legacy single-texture attr and prior layers before adding Filament 3-layer PBR.
            mat_elem.attrib.pop("texture", None)
            for child in list(mat_elem):
                if child.tag == "layer":
                    mat_elem.remove(child)
            mat_elem.set("texuniform", "false" if is_hfield else "true")
            mat_elem.set("texrepeat", "44 36" if is_hfield else f"{rep_x:.3f} {rep_y:.3f}")
            mat_elem.set("rgba", spec.rgba)
            mat_elem.set("roughness", f"{roughness:.3f}")
            mat_elem.set("reflectance", f"{reflectance:.3f}")
            mat_elem.set("specular", f"{specular:.3f}")
            mat_elem.set("metallic", "0.00")
            ET.SubElement(mat_elem, "layer", {"texture": tex_names[0], "role": "rgb"})
            ET.SubElement(mat_elem, "layer", {"texture": tex_names[1], "role": "normal"})
            ET.SubElement(mat_elem, "layer", {"texture": tex_names[2], "role": "orm"})

        for mat in floor_mats:
            mname = mat.get("name", "")
            _populate_pbr_mat(mat, is_hfield=(mname in hfield_mats))
            rewired.append(mname)

        if not floor_mats or shared_floor_geoms:
            ded_name = f"mat_{stem}"
            mat = ET.SubElement(asset, "material", {"name": ded_name})
            _populate_pbr_mat(mat, is_hfield=False)
            for g in shared_floor_geoms:
                g.set("material", ded_name)
            rewired.append(ded_name)

        micro_objs: list[SemanticObject] = []
        if micro_terrain_enabled:
            micro_objs = self._inject_micro_terrain(
                xml_root,
                spawnable_zones=spawnable_zones,
                existing_footprints=existing_footprints,
                safe_points_xy=safe_points_xy,
                world_kind=world_kind,
                rng=gen,
            )

        return GroundMutationResult(
            preset=chosen,
            rewired_materials=tuple(rewired),
            texture_relpaths=(alb_rel, nrm_rel, orm_rel),
            reflectance=reflectance,
            specular=specular,
            roughness=roughness,
            micro_terrain_objects=tuple(micro_objs),
        )

    def _inject_micro_terrain(
        self,
        xml_root: ET.Element,
        *,
        spawnable_zones: Sequence[SpawnZone],
        existing_footprints: Sequence[tuple[float, float, float, float]],
        safe_points_xy: Sequence[tuple[float, float]],
        world_kind: str,
        rng: np.random.Generator,
    ) -> list[SemanticObject]:
        asset = xml_root.find("asset")
        wb = xml_root.find("worldbody")
        if asset is None or wb is None:
            return []

        _ensure_material(asset, "mut_mt_rubber", rgba="0.14 0.14 0.15 1", roughness="0.88", metallic="0.02")
        _ensure_material(asset, "mut_mt_yellow", rgba="0.90 0.72 0.10 1", roughness="0.58", metallic="0.04")
        _ensure_material(asset, "mut_mt_curb", rgba="0.64 0.64 0.62 1", roughness="0.82", metallic="0.00")
        _ensure_material(asset, "mut_mt_steel", rgba="0.56 0.59 0.62 1", roughness="0.42", metallic="0.55")

        corridors = [z for z in spawnable_zones if z.micro_terrain_ok and z.area >= 4.0]
        if not corridors:
            return []

        kinds = (
            ("cable_ramp", "speed_bump", "low_curb_strip", "shallow_ramp_plate")
            if world_kind == "indoor"
            else ("speed_bump", "low_curb_strip", "shallow_ramp_plate", "cable_ramp")
        )
        target_count = min(5, max(2, len(corridors)))
        placed_centers: list[tuple[float, float]] = []
        results: list[SemanticObject] = []

        weights = np.array([z.area for z in corridors], dtype=np.float64)
        weights /= weights.sum()

        for idx in range(target_count):
            kind = kinds[idx % len(kinds)]
            for _ in range(90):
                z_idx = int(rng.choice(len(corridors), p=weights))
                zone = corridors[z_idx]
                x0, x1, y0, y1 = zone.bounds_xy
                along_x = zone.width_x >= zone.width_y
                yaw = 0.0 if along_x else 0.5 * math.pi
                corridor_w = zone.width_y if along_x else zone.width_x
                strip_w = float(min(max(1.2, corridor_w * 0.65), 2.6))
                half_run = 0.75 if kind == "shallow_ramp_plate" else 0.30
                half_span = 0.5 * strip_w

                hx = half_run if along_x else half_span
                hy = half_span if along_x else half_run
                if (x1 - x0) <= 2.0 * (hx + 0.25) or (y1 - y0) <= 2.0 * (hy + 0.25):
                    continue
                cx = float(rng.uniform(x0 + hx + 0.25, x1 - hx - 0.25))
                cy = float(rng.uniform(y0 + hy + 0.25, y1 - hy - 0.25))

                if any(math.hypot(cx - sx, cy - sy) < 1.35 + max(hx, hy) for sx, sy in safe_points_xy):
                    continue
                if any(math.hypot(cx - px, cy - py) < 3.0 for px, py in placed_centers):
                    continue
                if not _aabb_clear(cx - hx, cy - hy, cx + hx, cy + hy, existing_footprints, 0.35):
                    continue

                obj = _add_micro_strip(
                    wb,
                    f"mut_micro_{idx:02d}",
                    kind,
                    cx,
                    cy,
                    zone.floor_z_m,
                    yaw,
                    strip_w,
                    rng,
                )
                placed_centers.append((cx, cy))
                results.append(obj)
                break

        return results
