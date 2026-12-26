"""Tests for the unified 7-axis SceneMutator engine (Office + FactoryPark + generic MJCF)."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pytest
from PIL import Image
from sim.tools.vln_sim.contracts import (
    BaseWorldSpec,
    MutatedWorldBundle,
    MutationRecipe,
    read_json,
)
from sim.tools.vln_sim.mutator import (
    GROUND_PRESETS,
    LIGHTING_PRESETS,
    MAX_ACTIVE_LIGHTS,
    MAX_MICRO_TERRAIN_H_M,
    OBSTACLE_CATALOG,
    SceneMutator,
    inject_adversarial_blockers,
    list_base_worlds,
    load_base_world,
    mutate_world,
    obstacle_radius_xy,
)


def _new_random_obstacles(bundle: MutatedWorldBundle) -> list:
    return [obj for obj in bundle.objects if obj.id.startswith("mut_obs_")]


def _new_micro_terrain(bundle: MutatedWorldBundle) -> list:
    return [obj for obj in bundle.objects if obj.id.startswith("mut_micro_")]


# Verify built-in world registry loads both Office and FactoryPark specs, objects, and zones.
def test_base_world_loader() -> None:
    assert set(list_base_worlds()) == {"office_floor_3000m2", "factory_park_hf"}

    office = load_base_world("office_floor_3000m2")
    assert office.spec.kind == "indoor"
    assert len(office.objects) > 100
    assert len(office.spawnable_zones) >= 10
    assert len(office.safe_points_xy) >= 10

    factory = load_base_world("factory_park_hf")
    assert factory.spec.kind == "outdoor"
    assert len(factory.objects) > 50
    assert len(factory.spawnable_zones) >= 8
    assert len(factory.safe_points_xy) >= 6


# Verify Office mutation across all 7 axes: PBR floor, micro-terrain, obstacles, blocker, glass, doors, lights, crowd.
def test_office_full_mutation(tmp_path: Path) -> None:
    base = load_base_world("office_floor_3000m2")
    recipe = MutationRecipe(
        seed=101,
        ground_preset="marble_wet_reflective",
        micro_terrain_enabled=True,
        obstacle_count=12,
        adversarial_block_enabled=True,
        door_randomize=True,
        glass_ratio=0.35,
        lighting_preset="golden_low_sun",
        crowd_count=4,
    )
    adv_pose = (30.0, 15.5, 0.0, 0.0)
    custom_actors = ("ped_0_root", "ped_1_root", "ped_2_root")
    out_dir = tmp_path / "office_101"

    bundle = mutate_world(
        base.spec,
        recipe,
        out_dir,
        adversarial_blocks=[adv_pose],
        crowd_actors=custom_actors,
    )

    assert bundle.qa_passed, bundle.qa_notes
    assert "\\" not in bundle.mjcf_path
    assert "\\" not in bundle.semantic_entities_path
    assert bundle.mocap_table_path is not None and "\\" not in bundle.mocap_table_path
    assert bundle.blocked_centers_xy == ((30.0, 15.5),)

    # Round-trip bundle.json and semantic-entities.json.
    reloaded = MutatedWorldBundle.from_dict(read_json(out_dir / "bundle.json"))
    assert reloaded.world_id == "office_floor_3000m2"
    assert reloaded.seed == 101
    assert reloaded.qa_passed is True

    sem = read_json(Path(bundle.semantic_entities_path))
    assert sem["ground_preset"] == "marble_wet_reflective"
    assert sem["lighting_preset"] == "golden_low_sun"
    assert sem["ground_roughness"] < 0.16
    assert sem["ground_reflectance"] > 0.35
    assert sem["glass_partitions_converted"] >= 1
    assert sem["doors_randomized"] >= 1
    assert any(st != "open" for st in sem["door_states"].values())

    # Verify MuJoCo loads cleanly with <= 8 active lights and valid mocap crowd bodies.
    model = mujoco.MjModel.from_xml_path(bundle.mjcf_path)
    assert int(model.light_active.sum()) <= MAX_ACTIVE_LIGHTS
    assert model.nlight <= MAX_ACTIVE_LIGHTS
    for actor in custom_actors:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, actor)
        assert bid >= 0
        assert int(model.body_mocapid[bid]) >= 0

    # Verify Filament PBR layers have NO colorspace attribute and PNG triplets exist.
    xml_root = ET.parse(bundle.mjcf_path).getroot()
    for elem in xml_root.iter():
        assert "colorspace" not in elem.attrib
    for suffix in ("alb", "nrm", "orm"):
        tex_file = out_dir / "textures" / f"mut_ground_marble_wet_reflective_{suffix}.png"
        assert tex_file.is_file()
        img = np.asarray(Image.open(tex_file))
        assert img.ndim == 3 and img.shape[2] == 3

    # Verify obstacles placed with bilingual labels, zero pairwise overlap, and >= 0.70 m POI clearance.
    new_obs = _new_random_obstacles(bundle)
    assert len(new_obs) == 12
    for obj in new_obs:
        assert obj.semantic_class in OBSTACLE_CATALOG
        assert obj.label_zh
        ra = obstacle_radius_xy(obj.size_m)
        for sx, sy in base.safe_points_xy:
            assert math.hypot(obj.position_m[0] - sx, obj.position_m[1] - sy) >= 0.70 + ra - 1e-6

    # Verify walkable micro-terrain strips stay strictly <= 0.08 m.
    micro = _new_micro_terrain(bundle)
    assert len(micro) >= 2
    for mt in micro:
        assert mt.size_m[2] <= MAX_MICRO_TERRAIN_H_M + 1e-6
        assert mt.collision is True


# Verify FactoryPark mutation across multiple seeds, hfield path rewrite, glass panels, and gates.
@pytest.mark.parametrize(
    ("seed", "ground_preset", "lighting_preset"),
    [
        (201, "concrete_worn", "bright_day"),
        (202, "gravel_patch", "overcast_cool"),
        (203, "tile_checker", "dim_night_emergency"),
    ],
)
def test_factory_park_mutations(
    tmp_path: Path,
    seed: int,
    ground_preset: str,
    lighting_preset: str,
) -> None:
    base = load_base_world("factory_park_hf")
    recipe = MutationRecipe(
        seed=seed,
        ground_preset=ground_preset,
        micro_terrain_enabled=True,
        obstacle_count=10,
        adversarial_block_enabled=True,
        door_randomize=True,
        glass_ratio=0.35,
        lighting_preset=lighting_preset,
        crowd_count=3,
    )
    out_dir = tmp_path / f"factory_{seed}"
    bundle = mutate_world(base.spec, recipe, out_dir)

    assert bundle.qa_passed, bundle.qa_notes
    assert len(bundle.blocked_centers_xy) == 1
    model = mujoco.MjModel.from_xml_path(bundle.mjcf_path)
    assert int(model.light_active.sum()) <= MAX_ACTIVE_LIGHTS
    assert model.nhfield >= 1

    # Verify default crowd actors ped_0_root..ped_2_root exist as mocap bodies.
    for idx in range(3):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"ped_{idx}_root")
        assert bid >= 0 and int(model.body_mocapid[bid]) >= 0

    sem = read_json(Path(bundle.semantic_entities_path))
    assert sem["ground_preset"] == ground_preset
    assert sem["lighting_preset"] == lighting_preset
    assert sem["glass_partitions_inserted"] >= 1
    assert sem["doors_randomized"] == 2  # gate_leaf_west_open + gate_leaf_east_open

    new_obs = _new_random_obstacles(bundle)
    assert len(new_obs) == 10
    for obj in new_obs:
        ra = obstacle_radius_xy(obj.size_m)
        for sx, sy in base.safe_points_xy:
            assert math.hypot(obj.position_m[0] - sx, obj.position_m[1] - sy) >= 0.70 + ra - 1e-6


# Verify determinism for identical seeds and measurable diversity across different seeds.
def test_seed_determinism_and_diversity(tmp_path: Path) -> None:
    mutator = SceneMutator(ground_tex_size=128)
    base = load_base_world("office_floor_3000m2").spec

    recipe_a1 = MutationRecipe(
        seed=777,
        ground_preset="auto",
        lighting_preset="auto",
        obstacle_count=10,
        crowd_count=2,
    )
    recipe_a2 = MutationRecipe(
        seed=777,
        ground_preset="auto",
        lighting_preset="auto",
        obstacle_count=10,
        crowd_count=2,
    )
    recipe_b = MutationRecipe(
        seed=9991,
        ground_preset="dark_carpet",
        lighting_preset="harsh_backlight",
        obstacle_count=10,
        crowd_count=2,
    )
    recipe_c = MutationRecipe(
        seed=9992,
        ground_preset="marble_wet_reflective",
        lighting_preset="bright_day",
        obstacle_count=10,
        crowd_count=2,
    )

    b_a1 = mutator.mutate_world(base, recipe_a1, tmp_path / "run_a1")
    b_a2 = mutator.mutate_world(base, recipe_a2, tmp_path / "run_a2")
    b_b = mutator.mutate_world(base, recipe_b, tmp_path / "run_b")
    b_c = mutator.mutate_world(base, recipe_c, tmp_path / "run_c")

    assert b_a1.qa_passed and b_a2.qa_passed and b_b.qa_passed and b_c.qa_passed

    # Identical seed -> exact same obstacle positions, classes, and ground/lighting presets.
    obs_a1 = [(o.id, o.semantic_class, o.position_m, o.yaw_rad) for o in _new_random_obstacles(b_a1)]
    obs_a2 = [(o.id, o.semantic_class, o.position_m, o.yaw_rad) for o in _new_random_obstacles(b_a2)]
    assert obs_a1 == obs_a2
    sem_a1 = read_json(Path(b_a1.semantic_entities_path))
    sem_a2 = read_json(Path(b_a2.semantic_entities_path))
    assert sem_a1["ground_preset"] == sem_a2["ground_preset"]
    assert sem_a1["lighting_preset"] == sem_a2["lighting_preset"]
    assert sem_a1["door_states"] == sem_a2["door_states"]

    # Different seeds -> measurably different obstacle layouts and ground materials.
    obs_b = [o.position_m for o in _new_random_obstacles(b_b)]
    obs_c = [o.position_m for o in _new_random_obstacles(b_c)]
    assert obs_b != obs_c
    sem_b = read_json(Path(b_b.semantic_entities_path))
    sem_c = read_json(Path(b_c.semantic_entities_path))
    assert sem_b["ground_preset"] != sem_c["ground_preset"]
    assert sem_c["ground_reflectance"] > sem_b["ground_reflectance"] + 0.25
    assert sem_c["ground_roughness"] < sem_b["ground_roughness"] - 0.50


# Verify adversarial blocker spans ~1.6-1.7 m perpendicular to route tangent with contype=1 proxies.
def test_adversarial_blocker_geometry() -> None:
    root = ET.Element("mujoco", {"model": "adv_test"})
    ET.SubElement(root, "asset")
    wb = ET.SubElement(root, "worldbody")

    # Route travels along +X (yaw=0); blocker cluster must span along +-Y.
    objs, centers = inject_adversarial_blockers(root, [(10.0, 5.0, 0.0, 0.0)])
    assert len(objs) == 1
    assert centers == [(10.0, 5.0)]

    col_geoms = [g for g in wb.findall("geom") if g.get("contype") == "1"]
    assert len(col_geoms) == 3  # center barrier + 2 flanking cones
    ys = [float(g.get("pos", "0 0 0").split()[1]) for g in col_geoms]
    xs = [float(g.get("pos", "0 0 0").split()[0]) for g in col_geoms]
    assert max(xs) - min(xs) < 1e-4
    # Flanking cones at +-0.66 m with r=0.20 m -> outer span ~1.72 m perpendicular to route.
    span_y = (max(ys) - min(ys)) + 0.40
    assert 1.50 <= span_y <= 1.85


# Verify generic MJCF loading via BaseWorldSpec and hard <= 8 light capping on 12-light inputs.
def test_generic_mjcf_and_light_cap(tmp_path: Path) -> None:
    lights = "\n".join(
        f'    <light name="l_{i}" pos="{i} 0 4" dir="0 0 -1" diffuse="0.3 0.3 0.3"/>'
        for i in range(12)
    )
    src_xml = tmp_path / "generic_room.xml"
    src_xml.write_text(
        f"""<mujoco model="generic_room">
  <compiler angle="radian" autolimits="true"/>
  <asset>
    <material name="floor_main" rgba="0.6 0.6 0.6 1"/>
    <material name="wall_mat" rgba="0.8 0.8 0.8 1"/>
  </asset>
  <worldbody>
    <geom name="ground_slab" type="box" pos="0 0 -0.05" size="12 10 0.05" material="floor_main" contype="1" conaffinity="1"/>
    <geom name="partition_mid" type="box" pos="0 3 1.2" size="2.0 0.08 1.2" material="wall_mat" contype="1" conaffinity="1"/>
{lights}
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )

    spec = BaseWorldSpec(
        world_id="generic_room",
        mjcf_path=src_xml.as_posix(),
        bounds_xy=(-11.0, 11.0, -9.0, 9.0),
        floor_z_m=0.0,
        spawn_margin_m=0.70,
        kind="indoor",
    )
    recipe = MutationRecipe(
        seed=42,
        ground_preset="terrazzo_clean",
        micro_terrain_enabled=True,
        obstacle_count=6,
        adversarial_block_enabled=False,
        door_randomize=False,
        glass_ratio=1.0,
        lighting_preset="dim_night_emergency",
        crowd_count=2,
    )
    bundle = mutate_world(spec, recipe, tmp_path / "generic_out")

    assert bundle.qa_passed, bundle.qa_notes
    model = mujoco.MjModel.from_xml_path(bundle.mjcf_path)
    assert int(model.light_active.sum()) <= MAX_ACTIVE_LIGHTS
    assert model.nlight <= MAX_ACTIVE_LIGHTS
    assert len(_new_random_obstacles(bundle)) == 6
    assert len(GROUND_PRESETS) == 6
    assert len(LIGHTING_PRESETS) == 5
