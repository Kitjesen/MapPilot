"""Pre-generate reusable multi-channel PBR maps and sculpted vehicle/tree templates from real2sim_mj41."""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any


def _relocate_cached_path(raw: str | None, base_dir: Path, anchor: str) -> str | None:
    """Resolve a cached path across Windows/Linux hosts, preferring local cache_dir/anchor."""
    if not raw:
        return None
    norm = raw.replace("\\", "/")
    marker = f"/{anchor}/"
    idx = norm.lower().find(marker.lower())
    if idx >= 0:
        cand = base_dir / norm[idx + len(marker) :]
        if cand.is_file():
            return str(cand.resolve())
    cand2 = base_dir / Path(norm).name
    if cand2.is_file():
        return str(cand2.resolve())
    p = Path(raw)
    return str(p.resolve()) if p.is_file() else None


def prepare_procedural_templates(repo_root: Path, cache_dir: Path, pbr_size: int = 1024) -> dict[str, Any]:
    """Generate or reuse 1024px PBR maps, sculpted cars, multi-branch trees, and CC0 photogrammetry kits."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    pbr_dir = cache_dir / "pbr_1024"
    veh_dir = cache_dir / "vehicles"
    tree_dir = cache_dir / "trees"

    car_parts = ("paint", "glass", "trim", "tires", "rims", "lights_front", "lights_rear", "plates")
    tree_parts = ("bark", "foliage_deep", "foliage_mid", "foliage_sun")
    pbr_ready = (pbr_dir / ".ready_1024").is_file()
    veh_ready = all((veh_dir / f"car_{bt}_{pk}.obj").is_file() for bt in ("sedan", "suv", "hatch") for pk in car_parts)
    tree_ready = all((tree_dir / f"v{v}" / f"tree_v{v}_{pk}.obj").is_file() for v in (0, 1, 2) for pk in tree_parts)

    # Lazily import real2sim_mj41 (scipy/PIL) only when procedural cache is missing; cloud GPU skips extra pip deps.
    if not (pbr_ready and veh_ready and tree_ready):
        if str(repo_root) not in sys.path:
            sys.path.insert(0, str(repo_root))
        from sim.tools.worlds.real2sim_mj41.assets_procedural import (
            generate_tree_mesh_set,
            generate_vehicle_mesh_set,
        )
        from sim.tools.worlds.real2sim_mj41.pbr_materials import generate_pbr_suite

        if not pbr_ready:
            pbr_dir.mkdir(parents=True, exist_ok=True)
            generate_pbr_suite(pbr_dir, size=pbr_size)
            (pbr_dir / ".ready_1024").write_text("ok", encoding="utf-8")
        if not veh_ready:
            for body_type in ("sedan", "suv", "hatch"):
                generate_vehicle_mesh_set(body_type, veh_dir)
        if not tree_ready:
            for variant in (0, 1, 2):
                generate_tree_mesh_set(tree_dir / f"v{variant}", variant=variant)

    vehicles: dict[str, dict[str, str]] = {
        bt: {pk: str((veh_dir / f"car_{bt}_{pk}.obj").resolve()) for pk in car_parts}
        for bt in ("sedan", "suv", "hatch")
    }
    trees: dict[str, dict[str, str]] = {
        f"v{v}": {pk: str((tree_dir / f"v{v}" / f"tree_v{v}_{pk}.obj").resolve()) for pk in tree_parts}
        for v in (0, 1, 2)
    }

    # 4. Discover on-disk Poly Haven 2K/4K scans, planetary_assets photogrammetry, v6 CC0 models, OpenVDB pyro & MakeHuman
    ph_root = repo_root / "sim" / "library" / "sources" / "polyhaven"
    fp_surf = repo_root / "sim" / "packages" / "worlds" / "factory_park_hf" / "visual" / "surfaces"
    ind_root = repo_root / "sim" / "library" / "industrial"
    plan_ph = repo_root / "build" / "planetary_assets" / "polyhaven"
    plan_m = plan_ph / "models"
    plan_t = plan_ph / "textures"
    human_dir = repo_root / "sim" / "packages" / "scenarios" / "industrial_park_walking_person" / "physics" / "assets" / "walking_person"
    human_v3_tex = repo_root / "build" / "asset-research" / "walking-person-v3" / "materials" / "textures"

    ph_dis_dir = cache_dir / "polyhaven_disaster"
    ph_dis_raw = json.loads((ph_dis_dir / "manifest.json").read_text(encoding="utf-8")) if (ph_dis_dir / "manifest.json").is_file() else {}
    ph_dis: dict[str, Any] = {}
    for role, entry in ph_dis_raw.items():
        if isinstance(entry, dict):
            ph_dis[role] = {
                k: (_relocate_cached_path(v, ph_dis_dir, "polyhaven_disaster") if k in ("diffuse", "nor_gl", "rough") else v)
                for k, v in entry.items()
            }

    v6_mod_dir = cache_dir / "polyhaven_v6_models"
    v6_mods_raw = json.loads((v6_mod_dir / "manifest.json").read_text(encoding="utf-8")) if (v6_mod_dir / "manifest.json").is_file() else {}
    v6_mods = {
        k: _relocate_cached_path(v, v6_mod_dir, "polyhaven_v6_models")
        for k, v in v6_mods_raw.items()
    }

    pyro_dir = next(
        (cache_dir / d for d in ("pyro_vdb_v8", "pyro_vdb_v7", "pyro_vdb") if (cache_dir / d / "manifest.json").is_file()),
        cache_dir / "pyro_vdb",
    )
    pyro_anchor = pyro_dir.name
    pyro_raw = json.loads((pyro_dir / "manifest.json").read_text(encoding="utf-8")) if (pyro_dir / "manifest.json").is_file() else {}
    pyro_vdbs = {
        k: _relocate_cached_path(v, pyro_dir, pyro_anchor)
        for k, v in pyro_raw.items()
    }

    hdri_v7_dir = cache_dir / "polyhaven_v7_hdri"
    hdri_v7_raw = json.loads((hdri_v7_dir / "manifest.json").read_text(encoding="utf-8")) if (hdri_v7_dir / "manifest.json").is_file() else {}
    hdri_v7 = {
        k: _relocate_cached_path(v, hdri_v7_dir, "polyhaven_v7_hdri")
        for k, v in hdri_v7_raw.items()
    }

    trees_v7_dir = cache_dir / "polyhaven_v7_trees"
    trees_v7_raw = json.loads((trees_v7_dir / "manifest.json").read_text(encoding="utf-8")) if (trees_v7_dir / "manifest.json").is_file() else {}
    trees_v7 = {
        k: _relocate_cached_path(v, trees_v7_dir, "polyhaven_v7_trees")
        for k, v in trees_v7_raw.items()
    }
    baked_trees_raw = json.loads((trees_v7_dir / "baked_manifest.json").read_text(encoding="utf-8")) if (trees_v7_dir / "baked_manifest.json").is_file() else {}
    baked_trees = {
        k: _relocate_cached_path(v, trees_v7_dir, "polyhaven_v7_trees")
        for k, v in baked_trees_raw.items()
    }

    def _opt(p: Path) -> str | None:
        return str(p.resolve()) if p.is_file() else None

    def _plan_gltf(name: str) -> str | None:
        return _opt(plan_m / name / "2k" / f"{name}_2k.gltf")

    def _plan_tex(name: str, suffix: str) -> str | None:
        d = plan_t / name / "2k"
        if not d.is_dir():
            return None
        for ext in ("jpg", "png"):
            p = d / f"{name}_{suffix}_2k.{ext}"
            if p.is_file():
                return str(p.resolve())
        return None

    manifest = {
        "pbr_dir": str(pbr_dir.resolve()),
        "vehicles": vehicles,
        "trees": trees,
        "disaster_scans": ph_dis,
        "pyro_vdbs": pyro_vdbs,
        "scans": {
            "asphalt_base": _opt(fp_surf / "asphalt_02_base.jpg"),
            "asphalt_normal": _opt(fp_surf / "asphalt_02_normal.png"),
            "asphalt_rough": _opt(fp_surf / "asphalt_02_rough.jpg"),
            "grass_rock_base": _opt(fp_surf / "aerial_grass_rock_base.jpg"),
            "grass_rock_normal": _opt(fp_surf / "aerial_grass_rock_normal.png"),
            "grass_rock_rough": _opt(fp_surf / "aerial_grass_rock_rough.jpg"),
            "metal_base": _opt(fp_surf / "box_profile_metal_sheet_base.jpg"),
            "metal_normal": _opt(fp_surf / "box_profile_metal_sheet_normal.png"),
            "metal_rough": _opt(fp_surf / "box_profile_metal_sheet_rough.jpg"),
            "concrete_diff": _opt(ph_root / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_diff_2k.jpg"),
            "concrete_nor": _opt(ph_root / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_nor_gl_2k.jpg"),
            "concrete_rough": _opt(ph_root / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_rough_2k.jpg"),
            "hangar_diff": _opt(ph_root / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_diff_4k.jpg"),
            "hangar_nor": _opt(ph_root / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_nor_gl_4k.jpg"),
            "hangar_rough": _opt(ph_root / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_rough_4k.jpg"),
            "rocky_diff": _opt(ph_root / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_diff_2k.jpg"),
            "rocky_nor": _opt(ph_root / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_nor_gl_2k.jpg"),
            "rocky_rough": _opt(ph_root / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_rough_2k.jpg"),
            "concrete_debris_diff": _plan_tex("concrete_debris", "diff"),
            "concrete_debris_nor": _plan_tex("concrete_debris", "nor_gl"),
            "concrete_debris_rough": _plan_tex("concrete_debris", "rough"),
            "gravel_diff": _plan_tex("bicolour_gravel", "diff"),
            "gravel_nor": _plan_tex("bicolour_gravel", "nor_gl"),
            "gravel_rough": _plan_tex("bicolour_gravel", "rough"),
        },
        "hdri": {
            "factory_yard": _opt(ph_root / "hdris" / "factory_yard" / "4k" / "factory_yard_4k.exr"),
            "meadow": _opt(ph_root / "hdris" / "meadow" / "4k" / "meadow_4k.exr"),
            "dusk_bluehour": hdri_v7.get("dusk_bluehour"),
            "day_cloudy": hdri_v7.get("day_cloudy"),
        },
        "baked_trees": baked_trees,
        "kits": {
            "pine_tree": _opt(ph_root / "pine_tree_01" / "2k" / "pine_tree_01_2k.gltf"),
            "rock": _opt(ph_root / "rock_09" / "2k" / "rock_09_2k.gltf"),
            "boulder_01": _plan_gltf("boulder_01"),
            "boulder_02": _plan_gltf("namaqualand_boulder_02"),
            "boulder_03": _plan_gltf("namaqualand_boulder_03"),
            "rocks_cluster": _plan_gltf("namaqualand_rocks_01"),
            "road_barrier": _opt(ph_root / "concrete_road_barrier" / "2k" / "concrete_road_barrier_2k.gltf"),
            "road_barrier_02": _plan_gltf("concrete_road_barrier_02"),
            "barrel": _opt(ph_root / "Barrel_02" / "2k" / "Barrel_02_2k.gltf"),
            "barrel_03": _plan_gltf("barrel_03"),
            "box_truck": _opt(ind_root / "box_truck" / "2.0.0" / "model.glb"),
            "forklift": _opt(ind_root / "forklift" / "1.0.0" / "model.glb"),
            "hvac": _opt(ind_root / "hvac" / "1.0.0" / "model.glb"),
            "exterior_ac": _plan_gltf("exterior_aircon_unit"),
            "airduct": _plan_gltf("modular_airduct_circular_01"),
            "waste_container": _opt(ind_root / "waste_container" / "1.0.0" / "model.glb"),
            "fire_hydrant": _opt(ind_root / "fire_hydrant" / "1.0.0" / "model.glb"),
            "utility_box": _plan_gltf("utility_box_01"),
            "power_box": _plan_gltf("power_box_01"),
            "chainlink_fence": _opt(ph_root / "modular_chainlink_fence" / "2k" / "modular_chainlink_fence_2k.gltf"),
            "grass_01": _plan_gltf("grass_medium_01"),
            "grass_02": _plan_gltf("grass_medium_02"),
            "shrub_01": _plan_gltf("shrub_01"),
            "shrub_02": _plan_gltf("shrub_02"),
            "fern_02": _plan_gltf("fern_02"),
            "dead_trunk": _plan_gltf("dead_tree_trunk"),
            "dead_trunk_02": _plan_gltf("dead_tree_trunk_02"),
            "tree_stump": _plan_gltf("tree_stump_01"),
            "bark_debris": _plan_gltf("bark_debris_01"),
            "street_lamp_01": v6_mods.get("street_lamp_01"),
            "street_lamp_02": v6_mods.get("street_lamp_02"),
            "jacaranda_tree": v6_mods.get("jacaranda_tree"),
            "tree_small_02": v6_mods.get("tree_small_02"),
            "root_cluster": v6_mods.get("root_cluster_01"),
            "trashbag": v6_mods.get("trashbag"),
            "trash_can": v6_mods.get("metal_trash_can"),
            "old_tyre": v6_mods.get("old_tyre"),
            "manhole": v6_mods.get("water_manhole_cover"),
            "wood_crate": v6_mods.get("wooden_crate_01"),
            "park_bench": v6_mods.get("painted_wooden_bench"),
            "weed_plant": v6_mods.get("weed_plant_02") or trees_v7.get("weed_plant_02"),
            "street_seating": trees_v7.get("modular_street_seating"),
            "elec_pole": v6_mods.get("modular_electricity_poles"),
        },
        "human": {
            "body": _opt(human_dir / "body.obj"),
            "jeans": _opt(human_dir / "jeans.obj"),
            "tshirt": _opt(human_dir / "tshirt.obj"),
            "hair": _opt(human_dir / "hair.obj"),
            "skin_tex": _opt(human_dir / "skin_diffuse.png"),
            "jeans_tex": _opt(human_dir / "jeans_diffuse.png"),
            "jeans_nrm": _opt(human_v3_tex / "jeans01_normals.png"),
            "tshirt_tex": _opt(human_v3_tex / "tshirt02_texture.png"),
            "tshirt_nrm": _opt(human_v3_tex / "tshirt02_normals.png"),
            "hair_tex": _opt(human_dir / "hair_diffuse.png"),
        },
    }
    manifest_path = cache_dir / "asset_templates.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest
