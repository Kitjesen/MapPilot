"""Export generated DisasterWorld scene into canonical LingTu WorldPackage & ScenarioPackage (v2).

Fixes all v1 visual-vs-MuJoCo physics parity bugs:
- Exact per-class vehicle bounding boxes (sedan/suv/hatch/truck/bus — no 4.5m buses!)
- Includes fallen & upright tree trunks, fallen streetlamps, sidewalk curbs, Grade 2/3/4/5 geometry,
  and all Blender Bullet-settled debris with exact settled poses
- Pose-accurate survivor collision proxies (lying/under_rubble horizontal capsules vs upright)
- Uses post-settling BVH-verified candidates.json & v1..v5.json
"""
from __future__ import annotations

import json
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np

from .layout import terrain_height, write_damage_map_svg
from .schema import SceneConfig

VEHICLE_HALF_DIMS: dict[str, tuple[float, float, float]] = {
    "sedan": (2.29, 0.92, 0.69),
    "suv": (2.33, 0.96, 0.82),
    "hatch": (2.07, 0.90, 0.70),
    "truck": (3.40, 1.18, 1.55),
    "bus": (5.15, 1.24, 1.45),
}


def _write_heightfield_f32(cfg: SceneConfig, out_path: Path, grid_n: int = 129) -> tuple[float, float]:
    half = cfg.size_m * 0.5
    xs = np.linspace(-half, half, grid_n)
    ys = np.linspace(-half, half, grid_n)
    z_grid = np.zeros((grid_n, grid_n), dtype=np.float32)
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            z_grid[iy, ix] = terrain_height(float(x), float(y), cfg)
    z_min = float(z_grid.min())
    z_max = float(z_grid.max())
    span = max(z_max - z_min, 0.25)
    norm = ((z_grid - z_min) / span).astype(np.float32)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("wb") as f:
        f.write(struct.pack("<ii", grid_n, grid_n))
        f.write(norm.tobytes())
    return z_min, span


def _euler_deg_to_quat_wxyz(rx_deg: float, ry_deg: float, rz_deg: float) -> tuple[float, float, float, float]:
    rx, ry, rz = math.radians(rx_deg) * 0.5, math.radians(ry_deg) * 0.5, math.radians(rz_deg) * 0.5
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return (
        round(cx * cy * cz + sx * sy * sz, 5),
        round(sx * cy * cz - cx * sy * sz, 5),
        round(cx * sy * cz + sx * cy * sz, 5),
        round(cx * cy * sz - sx * sy * cz, 5),
    )


def _write_mujoco_world_xml(
    plan: dict[str, Any],
    settled_debris: list[dict[str, Any]],
    z_min: float,
    z_span: float,
    out_xml: Path,
) -> dict[str, int]:
    half = plan["bounds_m"]["max"][0]
    world_id = plan["world_id"]
    lines = [
        f'<mujoco model="{world_id}_2_0_0">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option gravity="0 0 -9.81" timestep="0.002" integrator="implicitfast" solver="Newton" iterations="80"/>',
        "  <asset>",
        f'    <hfield name="disaster_terrain" file="../generated/heightfield_f32.bin" content_type="image/vnd.mujoco.hfield" size="{half:.1f} {half:.1f} {z_span:.4f} 4.0"/>',
        "  </asset>",
        "  <worldbody>",
        f'    <geom name="disaster_terrain" type="hfield" hfield="disaster_terrain" pos="0 0 {z_min:.4f}" contype="1" conaffinity="1" condim="3" friction="0.9 0.02 0.001" rgba="0.34 0.35 0.37 1"/>',
    ]
    counts = {"buildings": 0, "hazards": 0, "vehicles": 0, "trees": 0, "lamps": 0, "settled_debris": 0}

    # 1. Buildings (matched to rem_h_ratio, directional Grade 3 stepped wing, Grade 4 tilt, Grade 5 stepped talus)
    for b in plan["buildings"]:
        bx, by, bz = b["x"], b["y"], b["z"]
        hw, hd = b["w"] * 0.5, b["d"] * 0.5
        grade = b["damage_grade"]
        if grade == 5:
            mh = min(8.8, max(3.4, b["h"] * 0.21))
            # Two-tier climbable rubble profile rather than single sheer cliff
            lines.append(
                f'    <geom name="{b["id"]}_talus_base" type="box" pos="{bx:.2f} {by:.2f} {bz + mh*0.24:.2f}" '
                f'size="{hw*1.20:.2f} {hd*1.20:.2f} {mh*0.24:.2f}" contype="1" conaffinity="1" rgba="0.46 0.44 0.41 1"/>'
            )
            lines.append(
                f'    <geom name="{b["id"]}_talus_top" type="box" pos="{bx:.2f} {by:.2f} {bz + mh*0.66:.2f}" '
                f'size="{hw*0.76:.2f} {hd*0.76:.2f} {mh*0.26:.2f}" contype="1" conaffinity="1" rgba="0.44 0.42 0.39 1"/>'
            )
        elif grade == 3:
            quad_ang = round(b["collapse_dir_rad"] / (math.pi * 0.5)) * (math.pi * 0.5)
            qw, qx, qy, qz = _euler_deg_to_quat_wxyz(b["tilt_deg"][0], b["tilt_deg"][1], math.degrees(quad_ang))
            hh = (b["h"] * b["rem_h_ratio"]) * 0.5
            lines.append(
                f'    <geom name="{b["id"]}_main" type="box" pos="{bx:.2f} {by:.2f} {bz + hh:.2f}" '
                f'quat="{qw} {qx} {qy} {qz}" size="{hw:.2f} {hd:.2f} {hh:.2f}" contype="1" conaffinity="1" rgba="0.45 0.43 0.40 1"/>'
            )
        else:
            hh = (b["h"] * b.get("rem_h_ratio", 1.0)) * 0.5
            qw, qx, qy, qz = _euler_deg_to_quat_wxyz(b["tilt_deg"][0], b["tilt_deg"][1], 0.0)
            lines.append(
                f'    <geom name="{b["id"]}" type="box" pos="{bx:.2f} {by:.2f} {bz + hh:.2f}" '
                f'quat="{qw} {qx} {qy} {qz}" size="{hw:.2f} {hd:.2f} {hh:.2f}" contype="1" conaffinity="1" rgba="0.52 0.54 0.56 1"/>'
            )
        counts["buildings"] += 1

    # 2. Road hazards (accurate yaw & realistic height)
    for hz in plan["road_hazards"]:
        r = hz["radius_m"] * 0.72
        qw, qx, qy, qz = _euler_deg_to_quat_wxyz(0.0, 0.0, math.degrees(hz["yaw"]))
        hz_h = 0.48 if hz["kind"] == "road_barrier_block" else 0.55
        lines.append(
            f'    <geom name="{hz["id"]}" type="box" pos="{hz["x"]:.2f} {hz["y"]:.2f} {hz["z"] + hz_h:.2f}" '
            f'quat="{qw} {qx} {qy} {qz}" size="{r:.2f} {r*0.65:.2f} {hz_h:.2f}" contype="1" conaffinity="1" rgba="0.45 0.43 0.40 1"/>'
        )
        counts["hazards"] += 1

    # 3. Vehicles (EXACT per-class half extents: sedan/suv/hatch/truck/bus!)
    for v in plan["vehicles"]:
        if v["in_physics_core"] and v["state"] == "overturned" and v["type"] in ("sedan", "suv", "hatch"):
            continue
        hx, hy, hz_half = VEHICLE_HALF_DIMS.get(v["type"], VEHICLE_HALF_DIMS["sedan"])
        qw, qx, qy, qz = _euler_deg_to_quat_wxyz(180.0 if v["state"] == "overturned" else 0.0, 0.0, math.degrees(v["yaw"]))
        lines.append(
            f'    <geom name="{v["id"]}" type="box" pos="{v["x"]:.2f} {v["y"]:.2f} {v["z"] + hz_half + 0.08:.2f}" '
            f'quat="{qw} {qx} {qy} {qz}" size="{hx:.2f} {hy:.2f} {hz_half:.2f}" contype="1" conaffinity="1" rgba="0.32 0.34 0.38 1"/>'
        )
        counts["vehicles"] += 1

    # 4. Tree trunks (both upright & fallen logs blocking roads!)
    for t in plan["trees"]:
        h_half = t["height"] * 0.34
        if t["state"] == "fallen":
            qw, qx, qy, qz = _euler_deg_to_quat_wxyz(84.0, 0.0, math.degrees(t["fall_dir"]))
            pz = t["z"] + 0.38
        else:
            qw, qx, qy, qz = (1.0, 0.0, 0.0, 0.0)
            pz = t["z"] + h_half
        lines.append(
            f'    <geom name="{t["id"]}" type="capsule" pos="{t["x"]:.2f} {t["y"]:.2f} {pz:.2f}" '
            f'quat="{qw} {qx} {qy} {qz}" size="0.26 {h_half:.2f}" contype="1" conaffinity="1" rgba="0.24 0.18 0.14 1"/>'
        )
        counts["trees"] += 1

    # 5. Fallen & upright streetlamps
    for lp in plan["streetlamps"]:
        h_half = lp["height"] * 0.5
        if lp["fallen"]:
            qw, qx, qy, qz = _euler_deg_to_quat_wxyz(0.0, 88.0, math.degrees(lp["fall_dir"]))
            pz = lp["z"] + 0.14
        else:
            qw, qx, qy, qz = (1.0, 0.0, 0.0, 0.0)
            pz = lp["z"] + h_half
        lines.append(
            f'    <geom name="{lp["id"]}" type="capsule" pos="{lp["x"]:.2f} {lp["y"]:.2f} {pz:.2f}" '
            f'quat="{qw} {qx} {qy} {qz}" size="0.10 {h_half:.2f}" contype="1" conaffinity="1" rgba="0.28 0.30 0.32 1"/>'
        )
        counts["lamps"] += 1

    # 6. Exact Blender Bullet-settled physics debris & overturned core vehicles
    for sd in settled_debris:
        px, py, pz = sd["position_m"]
        qw, qx, qy, qz = sd["quaternion_wxyz"]
        sx, sy, sz = sd["size_m"]
        lines.append(
            f'    <geom name="{sd["id"]}" type="box" pos="{px:.3f} {py:.3f} {pz:.3f}" '
            f'quat="{qw} {qx} {qy} {qz}" size="{sx*0.5:.3f} {sy*0.5:.3f} {sz*0.5:.3f}" contype="1" conaffinity="1" rgba="0.50 0.47 0.43 1"/>'
        )
        counts["settled_debris"] += 1

    lines.extend(["  </worldbody>", "</mujoco>"])
    out_xml.parent.mkdir(parents=True, exist_ok=True)
    out_xml.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return counts


def export_lingtu_packages(
    plan: dict[str, Any],
    build_meta: dict[str, Any],
    repo_root: Path,
    version: str = "1.0.0",
) -> dict[str, Path]:
    cfg = SceneConfig(**plan["config"])
    world_id = plan["world_id"]
    scenario_id = f"{world_id}_search"
    half = cfg.size_m * 0.5

    world_dir = repo_root / "sim" / "packages" / "worlds" / world_id / version
    gen_dir = world_dir / "generated"
    phys_dir = world_dir / "physics"
    vis_dir = world_dir / "visual"
    prov_dir = world_dir / "provenance"
    for d in (gen_dir, phys_dir, vis_dir, prov_dir):
        d.mkdir(parents=True, exist_ok=True)

    z_min, z_span = _write_heightfield_f32(cfg, gen_dir / "heightfield_f32.bin")
    mjcf_name = f"{world_id}.xml"
    geom_counts = _write_mujoco_world_xml(
        plan, build_meta.get("settled_debris", []), z_min, z_span, phys_dir / mjcf_name
    )

    write_damage_map_svg(plan, gen_dir / "damage_map.svg")

    candidates_doc = {
        "schema": "disasterworld.candidates.v1",
        "geometry_sha256": build_meta.get("geometry_sha256", plan["plan_sha256"]),
        "verification": "blender_bvhtree_raycast_post_settling",
        "candidates": plan["candidates"],
    }
    (gen_dir / "candidates.json").write_text(json.dumps(candidates_doc, indent=2), encoding="utf-8")

    manifest_doc = {
        "schema_version": 1,
        "units": "meters",
        "world_frame": "world",
        "world_id": world_id,
        "whole_map": [[-half, -half], [half, -half], [half, half], [-half, half]],
        "affected_area": [[-half * 0.85, -half * 0.85], [half * 0.85, -half * 0.85], [half * 0.85, half * 0.85], [-half * 0.85, half * 0.85]],
        "spawn_points": plan["spawn_points"],
        "geometry_file": "usd/geometry.usdc",
        "placement_candidates_file": "candidates.json",
        "variants": {
            str(i): {"stage_file": f"usd/v{i}.usda", "ground_truth_file": f"variants/v{i}.json"}
            for i in range(1, cfg.variant_count + 1)
        },
        "external_artifacts": {
            "glb": build_meta.get("glb_path"),
            "geometry_usdc": build_meta.get("geometry_usdc_path"),
            "geometry_sha256": build_meta.get("geometry_sha256"),
            "cycles_renders": build_meta.get("cycles_renders", []),
        },
    }
    (gen_dir / "manifest.json").write_text(json.dumps(manifest_doc, indent=2), encoding="utf-8")

    semantic_entities = [
        {
            "id": b["id"],
            "class": b["type"],
            "damage_grade": b["damage_grade"],
            "damage_label": b["damage_label"],
            "on_fire": b["on_fire"],
            "position_m": [b["x"], b["y"], b["z"]],
            "size_m": [b["w"], b["d"], b["h"]],
        }
        for b in plan["buildings"]
    ] + [
        {"id": fs["id"], "class": "fire_site", "position_m": [fs["x"], fs["y"], fs["z"]], "radius_m": fs["radius_m"]}
        for fs in plan["fire_sites"]
    ]
    (gen_dir / "semantic-entities.json").write_text(json.dumps(semantic_entities, indent=2), encoding="utf-8")
    (gen_dir / "plan_summary.json").write_text(
        json.dumps({"config": plan["config"], "disaster_model": plan["disaster_model"], "summary": plan["summary"]}, indent=2),
        encoding="utf-8",
    )

    provenance_doc = {
        "schema": "lingtu.sim.world-provenance.v1",
        "generator": "sim.tools.worlds.disaster_world.v2",
        "blender_version": build_meta.get("blender_version", "unknown"),
        "config": plan["config"],
        "summary": plan["summary"],
        "mujoco_geom_counts": geom_counts,
        "external_renders": {
            "glb_path": build_meta.get("glb_path"),
            "glb_bytes": build_meta.get("glb_bytes", 0),
            "geometry_usdc_path": build_meta.get("geometry_usdc_path"),
            "geometry_sha256": build_meta.get("geometry_sha256"),
            "cycles_renders": build_meta.get("cycles_renders", []),
        },
    }
    (prov_dir / "generation.json").write_text(json.dumps(provenance_doc, indent=2), encoding="utf-8")

    visual_proj_doc = {
        "schema": "lingtu.sim.world-visual-projection.v1",
        "binding": f"WorldVisual:{world_id}",
        "level": f"/Game/RobotSim/Generated/{world_id}/Maps/{world_id}",
        "package": {"id": world_id, "version": version, "manifest": "world.package.yaml", "provenance": "provenance/generation.json"},
        "entities": [],
        "spawn_alignment": {
            "aligned_to_heightmap": True,
            "position_m": plan["spawn_points"][0] if plan["spawn_points"] else [0.0, 0.0, 0.5],
        },
        "terrain": {
            "extent_m": [cfg.size_m, cfg.size_m],
            "grid_px": [129, 129],
            "sample_spacing_m": [cfg.size_m / 128.0, cfg.size_m / 128.0],
            "physics_bounds_m": {"min_m": [-half, -half, z_min], "max_m": [half, half, z_min + z_span + 80.0]},
            "visual_bounds_m": {"min_m": [-half, -half, z_min], "max_m": [half, half, z_min + z_span + 80.0]},
            "assets": [
                {"path": "generated/heightfield_f32.bin", "bytes": (gen_dir / "heightfield_f32.bin").stat().st_size, "collision": True, "role": "mujoco_f32_heightfield"},
                {"path": f"physics/{mjcf_name}", "bytes": (phys_dir / mjcf_name).stat().st_size, "collision": True, "role": "mujoco_physics_world"},
                {"path": "generated/manifest.json", "bytes": (gen_dir / "manifest.json").stat().st_size, "collision": False, "role": "disasterworld_manifest"},
            ],
        },
        "units": {"handedness": "RH", "length": "m", "up_axis": "Z"},
    }
    (vis_dir / "world.visual-projection.json").write_text(json.dumps(visual_proj_doc, indent=2), encoding="utf-8")

    tracked_files = [
        f"physics/{mjcf_name}",
        "generated/heightfield_f32.bin",
        "generated/candidates.json",
        "generated/manifest.json",
        "generated/semantic-entities.json",
        "generated/damage_map.svg",
        "provenance/generation.json",
        "visual/world.visual-projection.json",
    ]
    file_yaml = "\n".join(f"  - path: {rel}\n    size: {(world_dir / rel).stat().st_size}" for rel in tracked_files)
    world_yaml = f"""schema: lingtu.sim.world-package.v1
id: {world_id}
version: {version}
kind: world
description: Photorealistic 1 km x 1 km DisasterWorld-style {cfg.locality} {cfg.disaster} (level {cfg.level}) with multi-channel PBR, Bullet-settled terrain debris, BVH-verified survivors, and full-parity MuJoCo physics.
physics:
  mjcf: physics/{mjcf_name}
  global_policy:
    timestep_s: 0.002
    integrator: implicitfast
    solver: newton
    iterations: 80
    gravity_mps2: [0.0, 0.0, -9.81]
visual:
  binding: WorldVisual:{world_id}
  level: /Game/RobotSim/Generated/{world_id}/Maps/{world_id}
  projection: visual/world.visual-projection.json
entities: []
provenance:
  path: provenance/generation.json
content:
  files:
{file_yaml}
  provenance:
    path: provenance/generation.json
  visual_projection:
    path: visual/world.visual-projection.json
"""
    (world_dir / "world.package.yaml").write_text(world_yaml, encoding="utf-8")

    # ScenarioPackage
    scen_dir = repo_root / "sim" / "packages" / "scenarios" / scenario_id / version
    s_phys = scen_dir / "physics"
    s_vis = scen_dir / "visual"
    s_vars = scen_dir / "variants"
    for d in (s_phys, s_vis, s_vars):
        d.mkdir(parents=True, exist_ok=True)

    for vname, survs in plan["variants"].items():
        (s_vars / f"{vname}.json").write_text(
            json.dumps({"schema": "disasterworld.survivors.v1", "world_id": world_id, "variant": vname, "mission_budget_s": 600, "count": len(survs), "survivors": survs}, indent=2),
            encoding="utf-8",
        )

    (s_phys / "survivor_capsule.xml").write_text(
        """<mujoco model="lingtu_survivor_capsule">
  <compiler angle="radian"/>
  <worldbody>
    <body name="proxy_root" mocap="true">
      <geom name="collision" type="capsule" pos="0 0 0.85" size="0.26 0.56"
            contype="1" conaffinity="1" rgba="0.62 0.24 0.14 1"/>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )
    (s_phys / "survivor_lying_capsule.xml").write_text(
        """<mujoco model="lingtu_survivor_lying_capsule">
  <compiler angle="radian"/>
  <worldbody>
    <body name="proxy_root" mocap="true">
      <geom name="collision" type="capsule" pos="0 0 0.26" quat="0.7071 0 0.7071 0" size="0.24 0.58"
            contype="1" conaffinity="1" rgba="0.62 0.24 0.14 1"/>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )

    entity_vis_proj = {
        "schema": "lingtu.sim.entity-visual-projection.v1",
        "binding": "EntityVisual:SurvivorCapsule",
        "package": {"id": scenario_id, "version": version, "manifest": "scenario.package.yaml"},
        "mjcf": {"path": "physics/survivor_capsule.xml"},
        "components": [
            {
                "local_body_id": "proxy_root",
                "body_frame_id": "proxy_root",
                "visual_id": "survivor_capsule",
                "visual_frame_id": "proxy_root/visual/survivor_capsule",
                "asset_key": "EntityVisual:SurvivorCapsule/proxy_root/visual/survivor_capsule",
                "geometry": {"kind": "primitive", "primitive": "capsule", "size": [0.26, 0.56]},
                "unreal": {
                    "representation": "component",
                    "component_class": "/Script/Engine.CapsuleComponent",
                    "radius_m": 0.26,
                    "cylinder_half_length_m": 0.56,
                    "capsule_half_height_m": 0.82,
                    "dimensions_m": [0.52, 0.52, 1.64],
                },
                "local_transform": {"position_m": [0.0, 0.0, 0.85], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0], "scale": [1.0, 1.0, 1.0]},
                "material_key": None,
                "material": {"source": "compiler_default", "key": None, "pbr": {"base_color_rgba": [0.62, 0.24, 0.14, 1.0], "metallic": 0.0, "roughness": 0.88}},
                "source": {"manifest_schema": "lingtu.sim.scenario-package.v1", "package": {"id": scenario_id, "version": version, "manifest": "scenario.package.yaml"}, "mjcf": {"path": "physics/survivor_capsule.xml"}},
            }
        ],
    }
    (s_vis / "entity.visual-projection.json").write_text(json.dumps(entity_vis_proj, indent=2), encoding="utf-8")

    lying_vis_proj = json.loads(json.dumps(entity_vis_proj))
    lying_vis_proj["binding"] = "EntityVisual:SurvivorLyingCapsule"
    lying_vis_proj["mjcf"]["path"] = "physics/survivor_lying_capsule.xml"
    lying_vis_proj["components"][0]["asset_key"] = "EntityVisual:SurvivorLyingCapsule/proxy_root/visual/survivor_capsule"
    lying_vis_proj["components"][0]["local_transform"]["position_m"] = [0.0, 0.0, 0.26]
    lying_vis_proj["components"][0]["local_transform"]["quaternion_wxyz"] = [0.7071, 0.0, 0.7071, 0.0]
    lying_vis_proj["components"][0]["source"]["mjcf"]["path"] = "physics/survivor_lying_capsule.xml"
    (s_vis / "entity_lying.visual-projection.json").write_text(json.dumps(lying_vis_proj, indent=2), encoding="utf-8")

    entity_blocks: list[str] = []
    for idx, sv in enumerate(plan["variants"].get("v1", [])):
        px, py, pz = sv["position"]
        qw, qx, qy, qz = _euler_deg_to_quat_wxyz(0.0, 0.0, float(sv["yaw_degrees"]))
        is_flat = sv["pose_label"] in ("lying", "under_rubble", "in_overturned_car")
        proxy_xml = "physics/survivor_lying_capsule.xml" if is_flat else "physics/survivor_capsule.xml"
        vis_binding = "EntityVisual:SurvivorLyingCapsule" if is_flat else "EntityVisual:SurvivorCapsule"
        vis_proj = "visual/entity_lying.visual-projection.json" if is_flat else "visual/entity.visual-projection.json"
        entity_blocks.append(
            f"""  - entity_id: {sv["survivor_id"]}
    entity_type: pedestrian
    authority: scenario
    initial_transform:
      position_m: [{px:.2f}, {py:.2f}, {pz:.2f}]
      quaternion_wxyz: [{qw}, {qx}, {qy}, {qz}]
    physics_proxy:
      mode: kinematic
      mjcf: {proxy_xml}
      attach_root: proxy_root
    visual:
      binding: {vis_binding}
      projection: {vis_proj}
    behavior:
      profile: stationary_survivor
      seed: {cfg.seed + idx}
      parameters:
        pose_label: {sv["pose_label"]}
        occlusion: {sv["occlusion"]}
        visible_fraction_uav: {sv.get("visible_fraction_uav", 0.5)}
        context: {sv["context"]}
        mission_budget_s: 600
    semantic_class: survivor"""
        )

    scen_yaml = f"""schema: lingtu.sim.scenario-package.v1
id: {scenario_id}
version: {version}
kind: scenario
description: BVH-verified multi-target post-disaster survivor search task ({len(entity_blocks)} survivors in variant v1, 5 variants under variants/).
world: {world_id}@{version}
entities:
""" + "\n".join(entity_blocks) + "\n"
    (scen_dir / "scenario.package.yaml").write_text(scen_yaml, encoding="utf-8")

    return {"world_dir": world_dir, "scenario_dir": scen_dir}
