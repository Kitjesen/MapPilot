"""Unified 7-axis SceneMutator engine with automated MuJoCo QA verification."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Sequence

import mujoco
import numpy as np
from sim.tools.vln_sim.contracts import (
    SCHEMA_VERSION,
    BaseWorldSpec,
    MutatedWorldBundle,
    MutationRecipe,
    SemanticObject,
    write_json,
)
from sim.tools.vln_sim.mutator.base_worlds import (
    LoadedBaseWorld,
    extract_solid_footprints_xy,
    load_base_world,
)
from sim.tools.vln_sim.mutator.ground import MAX_MICRO_TERRAIN_H_M, GroundMutator
from sim.tools.vln_sim.mutator.lighting_doors import (
    MAX_ACTIVE_LIGHTS,
    DoorGlassMutator,
    LightingMutator,
)
from sim.tools.vln_sim.mutator.obstacles import (
    ObstacleMutator,
    inject_adversarial_blockers,
    inject_crowd_actors,
    obstacle_radius_xy,
    pick_auto_adversarial_block,
)

_TEX_FILE_ATTRS = (
    "file",
    "fileback",
    "filedown",
    "filefront",
    "fileleft",
    "fileright",
    "fileup",
)


def _resolve_asset_file(raw: str, search_dirs: Sequence[Path]) -> str:
    p = Path(raw)
    if p.is_absolute():
        return p.resolve().as_posix()
    for base in search_dirs:
        cand = (base / raw).resolve()
        if cand.exists():
            return cand.as_posix()
    return (search_dirs[0] / raw).resolve().as_posix()


def _rewrite_asset_paths(xml_root: ET.Element, src_xml_path: Path) -> None:
    """Rewrite existing asset file references to POSIX paths so XML loads from out_dir."""
    src_dir = src_xml_path.parent.resolve()
    compiler = xml_root.find("compiler")
    assetdir = src_dir
    meshdir = src_dir
    texturedir = src_dir
    if compiler is not None:
        if compiler.get("assetdir"):
            assetdir = (src_dir / compiler.get("assetdir", "")).resolve()
            meshdir = assetdir
            texturedir = assetdir
        if compiler.get("meshdir"):
            meshdir = (src_dir / compiler.get("meshdir", "")).resolve()
        if compiler.get("texturedir"):
            texturedir = (src_dir / compiler.get("texturedir", "")).resolve()
        for attr in ("assetdir", "meshdir", "texturedir"):
            compiler.attrib.pop(attr, None)

    for inc in xml_root.iter("include"):
        if inc.get("file"):
            inc.set("file", _resolve_asset_file(inc.get("file", ""), (src_dir,)))

    asset = xml_root.find("asset")
    if asset is None:
        return

    for mesh in asset.findall("mesh"):
        if mesh.get("file"):
            mesh.set("file", _resolve_asset_file(mesh.get("file", ""), (meshdir, assetdir, src_dir)))
    for skin in asset.findall("skin"):
        if skin.get("file"):
            skin.set("file", _resolve_asset_file(skin.get("file", ""), (meshdir, assetdir, src_dir)))
    for hfield in asset.findall("hfield"):
        if hfield.get("file"):
            hfield.set(
                "file",
                _resolve_asset_file(hfield.get("file", ""), (assetdir, src_dir, texturedir, meshdir)),
            )
    for tex in asset.findall("texture"):
        for attr in _TEX_FILE_ATTRS:
            val = tex.get(attr)
            if val:
                tex.set(attr, _resolve_asset_file(val, (texturedir, assetdir, src_dir)))


def _run_qa(
    mutated_xml_path: Path,
    *,
    placed_obstacles: Sequence[SemanticObject],
    micro_objects: Sequence[SemanticObject],
    safe_points_xy: Sequence[tuple[float, float]],
    clearance_m: float,
    crowd_actor_names: Sequence[str],
) -> tuple[bool, list[str]]:
    notes: list[str] = []
    passed = True

    # (a) Load mutated MJCF cleanly in MuJoCo.
    model: mujoco.MjModel | None = None
    try:
        model = mujoco.MjModel.from_xml_path(str(mutated_xml_path))
    except Exception as exc:
        passed = False
        notes.append(f"mujoco_load_failed: {exc}")

    # (b) Enforce Filament <= 8 light limit.
    if model is not None:
        active_lights = int(model.light_active.sum())
        if active_lights > MAX_ACTIVE_LIGHTS or model.nlight > MAX_ACTIVE_LIGHTS:
            passed = False
            notes.append(
                f"light_limit_exceeded: active={active_lights}, total={model.nlight} > {MAX_ACTIVE_LIGHTS}"
            )
        else:
            notes.append(f"lights_ok: active={active_lights}, total={model.nlight}")

        for actor in crowd_actor_names:
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, actor)
            if bid < 0 or int(model.body_mocapid[bid]) < 0:
                passed = False
                notes.append(f"missing_mocap_actor: {actor}")

    # (c) Verify newly placed random obstacles have zero pairwise overlap and respect POI clearance.
    for i in range(len(placed_obstacles)):
        a = placed_obstacles[i]
        ra = obstacle_radius_xy(a.size_m)
        ax, ay = a.position_m[0], a.position_m[1]
        for j in range(i + 1, len(placed_obstacles)):
            b = placed_obstacles[j]
            rb = obstacle_radius_xy(b.size_m)
            dist = math.hypot(ax - b.position_m[0], ay - b.position_m[1])
            if dist < ra + rb - 1e-6:
                passed = False
                notes.append(f"obstacle_overlap: {a.id} vs {b.id} dist={dist:.3f} < {ra + rb:.3f}")
        for sx, sy in safe_points_xy:
            dist = math.hypot(ax - sx, ay - sy)
            if dist < clearance_m + ra - 1e-6:
                passed = False
                notes.append(
                    f"poi_clearance_violation: {a.id} dist={dist:.3f} < {clearance_m + ra:.3f}"
                )

    for mt in micro_objects:
        if mt.size_m[2] > MAX_MICRO_TERRAIN_H_M + 1e-6:
            passed = False
            notes.append(f"micro_terrain_too_tall: {mt.id} h={mt.size_m[2]:.4f}")

    if passed:
        notes.append(
            f"qa_ok: obstacles={len(placed_obstacles)}, micro_terrain={len(micro_objects)}, crowd={len(crowd_actor_names)}"
        )
    return passed, notes


class SceneMutator:
    """7-axis deterministic MuJoCo 4.1 world mutator for VLN data generation."""

    def __init__(self, *, ground_tex_size: int = 256) -> None:
        self.ground = GroundMutator(tex_size=ground_tex_size)
        self.obstacles = ObstacleMutator()
        self.door_glass = DoorGlassMutator()
        self.lighting = LightingMutator()

    def mutate_world(
        self,
        base: BaseWorldSpec | LoadedBaseWorld | str,
        recipe: MutationRecipe,
        out_dir: Path,
        *,
        adversarial_blocks: Sequence[tuple[float, float, float, float]] = (),
        crowd_actors: Sequence[str] = (),
    ) -> MutatedWorldBundle:
        loaded = load_base_world(base)
        spec = loaded.spec
        out_path = Path(out_dir).resolve()
        out_path.mkdir(parents=True, exist_ok=True)

        # Spawn independent deterministic child RNGs per mutation axis.
        child_seeds = np.random.SeedSequence(int(recipe.seed)).spawn(6)
        rng_ground = np.random.default_rng(child_seeds[0])
        rng_adv = np.random.default_rng(child_seeds[1])
        rng_obs = np.random.default_rng(child_seeds[2])
        rng_crowd = np.random.default_rng(child_seeds[3])
        rng_door = np.random.default_rng(child_seeds[4])
        rng_light = np.random.default_rng(child_seeds[5])

        src_xml = Path(spec.mjcf_path).resolve()
        tree = ET.parse(src_xml)
        xml_root = tree.getroot()
        _rewrite_asset_paths(xml_root, src_xml)

        wb = xml_root.find("worldbody")
        if wb is None:
            wb = ET.SubElement(xml_root, "worldbody")
        existing_footprints = extract_solid_footprints_xy(wb, floor_z_m=spec.floor_z_m)
        clearance_m = max(0.70, float(spec.spawn_margin_m))

        # Axes 1 & 2: Ground PBR materials + walkable micro-terrain strips.
        ground_res = self.ground.apply(
            xml_root,
            out_path,
            preset=recipe.ground_preset,
            micro_terrain_enabled=recipe.micro_terrain_enabled,
            spawnable_zones=loaded.spawnable_zones,
            existing_footprints=existing_footprints,
            safe_points_xy=loaded.safe_points_xy,
            world_kind=spec.kind,
            rng=rng_ground,
        )

        # Axis 4: Adversarial mid-route blockers (placed before random obstacles so clutter avoids them).
        adv_poses: list[tuple[float, float, float, float]] = []
        if recipe.adversarial_block_enabled:
            if adversarial_blocks:
                adv_poses = [
                    (float(p[0]), float(p[1]), float(p[2]), float(p[3])) for p in adversarial_blocks
                ]
            else:
                auto_pose = pick_auto_adversarial_block(
                    loaded.spawnable_zones,
                    existing_footprints,
                    loaded.safe_points_xy,
                    rng_adv,
                )
                if auto_pose is not None:
                    adv_poses = [auto_pose]
        adv_objects, blocked_centers_xy = inject_adversarial_blockers(xml_root, adv_poses)
        for bx, by in blocked_centers_xy:
            existing_footprints.append((bx - 0.95, by - 0.95, bx + 0.95, by + 0.95))

        # Axis 3: Poisson-style random obstacles with strict solid & POI clearance.
        obs_objects = self.obstacles.place_random_obstacles(
            xml_root,
            obstacle_count=recipe.obstacle_count,
            spawnable_zones=loaded.spawnable_zones,
            existing_footprints=existing_footprints,
            safe_points_xy=loaded.safe_points_xy,
            clearance_m=clearance_m,
            world_kind=spec.kind,
            rng=rng_obs,
        )
        for obj in obs_objects:
            r = obstacle_radius_xy(obj.size_m)
            ox, oy = obj.position_m[0], obj.position_m[1]
            existing_footprints.append((ox - r, oy - r, ox + r, oy + r))

        # Axis 5: Door angle randomization and glass partition conversion/injection.
        door_res = self.door_glass.apply(
            xml_root,
            glass_ratio=recipe.glass_ratio,
            door_randomize=recipe.door_randomize,
            spawnable_zones=loaded.spawnable_zones,
            existing_footprints=existing_footprints,
            safe_points_xy=loaded.safe_points_xy,
            floor_z_m=spec.floor_z_m,
            rng=rng_door,
        )

        # Axis 6: Filament-safe lighting presets (<= 8 active lights).
        light_res = self.lighting.apply(
            xml_root,
            preset=recipe.lighting_preset,
            bounds_xy=spec.bounds_xy,
            floor_z_m=spec.floor_z_m,
            world_kind=spec.kind,
            rng=rng_light,
        )

        # Axis 7: Mocap pedestrian placeholders matching CrowdSchedule actor names.
        actor_names = (
            list(crowd_actors)
            if crowd_actors
            else [f"ped_{i}_root" for i in range(recipe.crowd_count)]
        )
        mocap_poses = inject_crowd_actors(
            xml_root,
            actor_names,
            spawnable_zones=loaded.spawnable_zones,
            existing_footprints=existing_footprints,
            safe_points_xy=loaded.safe_points_xy,
            floor_z_m=spec.floor_z_m,
            rng=rng_crowd,
        )

        mutated_xml_path = out_path / f"{spec.world_id}_mut_{recipe.seed}.xml"
        ET.indent(xml_root, space="  ")
        tree.write(mutated_xml_path, encoding="utf-8", xml_declaration=False)

        qa_passed, qa_notes = _run_qa(
            mutated_xml_path,
            placed_obstacles=obs_objects,
            micro_objects=ground_res.micro_terrain_objects,
            safe_points_xy=loaded.safe_points_xy,
            clearance_m=clearance_m,
            crowd_actor_names=actor_names,
        )

        all_objects = (
            loaded.objects
            + ground_res.micro_terrain_objects
            + tuple(obs_objects)
            + tuple(adv_objects)
            + door_res.added_objects
        )

        mocap_table_path: str | None = None
        if mocap_poses:
            mt_file = out_path / "mocap_table.json"
            write_json(
                mt_file,
                {
                    "schema": SCHEMA_VERSION,
                    "world_id": spec.world_id,
                    "seed": int(recipe.seed),
                    "actors": {k: list(v) for k, v in mocap_poses.items()},
                },
            )
            mocap_table_path = mt_file.as_posix()

        sem_path = out_path / "semantic-entities.json"
        write_json(
            sem_path,
            {
                "schema": SCHEMA_VERSION,
                "world_id": spec.world_id,
                "seed": int(recipe.seed),
                "mjcf_path": mutated_xml_path.as_posix(),
                "ground_preset": ground_res.preset,
                "ground_reflectance": round(ground_res.reflectance, 4),
                "ground_roughness": round(ground_res.roughness, 4),
                "lighting_preset": light_res.preset,
                "active_lights": light_res.active_lights,
                "doors_randomized": door_res.doors_randomized,
                "door_states": door_res.door_states,
                "glass_partitions_converted": door_res.glass_partitions_converted,
                "glass_partitions_inserted": door_res.glass_partitions_inserted,
                "pois": {k: list(v) for k, v in loaded.pois.items()},
                "default_spawn_xyz": list(loaded.default_spawn_xyz),
                "blocked_centers_xy": [list(pt) for pt in blocked_centers_xy],
                "crowd_actors": actor_names,
                "objects": [obj.to_dict() for obj in all_objects],
            },
        )

        bundle = MutatedWorldBundle(
            world_id=spec.world_id,
            seed=int(recipe.seed),
            mjcf_path=mutated_xml_path.as_posix(),
            semantic_entities_path=sem_path.as_posix(),
            recipe=recipe,
            mocap_table_path=mocap_table_path,
            objects=all_objects,
            blocked_centers_xy=tuple(blocked_centers_xy),
            qa_passed=qa_passed,
            qa_notes=tuple(qa_notes),
        )
        write_json(out_path / "bundle.json", bundle.to_dict())
        return bundle


def mutate_world(
    base: BaseWorldSpec | LoadedBaseWorld | str,
    recipe: MutationRecipe,
    out_dir: Path,
    *,
    adversarial_blocks: Sequence[tuple[float, float, float, float]] = (),
    crowd_actors: Sequence[str] = (),
) -> MutatedWorldBundle:
    """Convenience entry point running SceneMutator with default settings."""
    return SceneMutator().mutate_world(
        base,
        recipe,
        out_dir,
        adversarial_blocks=adversarial_blocks,
        crowd_actors=crowd_actors,
    )
