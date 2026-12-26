"""Single-source 3-track compiler: Forma GLB + MuJoCo 4.1 MJCF + Nav-Truth grid.

Usage:
  python -m sim.tools.worlds.forma_daxuerd.compiler --repo-root .
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import struct
import subprocess
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from .layout import (
    WORLD_ID,
    WORLD_VERSION,
    build_world_spec,
    check_robot_spawn_clearance,
    check_zero_interpenetration,
    compute_layout_sha256,
)


def _find_forma() -> str:
    found = shutil.which("forma")
    if found:
        return found
    fallback = Path.home() / ".cargo" / "bin" / "forma.exe"
    if fallback.is_file():
        return str(fallback)
    raise FileNotFoundError("forma executable not found in PATH or ~/.cargo/bin/forma.exe")


TARGET_UE_LEVEL = "/Game/RobotSim/Maps/DaxueRd_Forma"


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _file_record(repo_root: Path, path: Path) -> dict[str, Any]:
    return {
        "path": path.resolve().relative_to(repo_root.resolve()).as_posix(),
        "bytes": int(path.stat().st_size),
        "sha256": _sha256_file(path),
    }


def _emit_ue_bridge_files(
    repo_root: Path,
    pkg_dir: Path,
    sem_path: Path,
    mjcf_path: Path,
) -> tuple[Path, Path]:
    """Emit 3-tier hot-swap overrides and Unreal Editor 5.8 import recipe."""
    overrides_path = pkg_dir / "visual" / "ue_asset_overrides.json"
    recipe_path = pkg_dir / "visual" / "ue_import.recipe.json"
    ext = "build/daxuerd-urban-ue/external_assets"
    overrides_doc = {
        "schema": "lingtu.sim.ue-visual-overrides.v1",
        "world_package": f"{WORLD_ID}@{WORLD_VERSION}",
        "resolution_order": [
            "fab_or_tripo_override",
            "external_cc0_asset",
            "robotsimue_builtin_fallback",
        ],
        "notes": "Set fab_or_tripo_override to a /Game/... asset (e.g. Fab City Streets or Tripo /Game/RobotSim/Staging/Tripo/...) to hot-swap without changing code.",
        "bindings": {
            "road_asphalt": {
                "kind": "material",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Materials/MI_Asphalt_Main",
                "external_cc0_asset": f"{ext}/polyhaven/textures/asphalt_04/2k/asphalt_04_diff_2k.jpg",
                "robotsimue_builtin_fallback": "/Game/RobotSim/Worlds/FactoryParkHF/Materials/IndustrialRealismV2/MI_FP_asphalt_road_9e1a55c370",
            },
            "bike_lane": {
                "kind": "material",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Materials/MI_BikeLane_Green",
                "external_cc0_asset": f"{ext}/polyhaven/textures/asphalt_04/2k/asphalt_04_nor_gl_2k.jpg",
                "robotsimue_builtin_fallback": "/Game/RobotSim/Worlds/FactoryParkHF/Materials/Photographic/M_PhotographicWorld",
            },
            "sidewalk": {
                "kind": "material",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Materials/MI_Sidewalk_Tile",
                "external_cc0_asset": f"{ext}/polyhaven/textures/brick_pavement_02/2k/brick_pavement_02_diff_2k.jpg",
                "robotsimue_builtin_fallback": "/Game/RobotSim/Lookdev/InspectionMaterials20261016/MI_FP_concrete_curb_4f77f8657e",
            },
            "curb": {
                "kind": "material",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Materials/MI_Curb_Granite",
                "external_cc0_asset": f"{ext}/polyhaven/textures/concrete_floor_worn_001/2k/concrete_floor_worn_001_diff_2k.jpg",
                "robotsimue_builtin_fallback": "/Game/RobotSim/Worlds/FactoryParkHF/Materials/IndustrialRealismV2/MI_FP_curb_concrete_curb_f4a11987a1",
            },
            "building_facade": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Meshes/SM_Storefront_Module_A",
                "external_cc0_asset": f"{ext}/polyhaven/models/modular_urban_apartments_facade/2k/modular_urban_apartments_facade_2k.gltf",
                "robotsimue_builtin_fallback": "/Game/Materials/MI_BrickWallBlend",
            },
            "storefront_glass": {
                "kind": "material",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Materials/MI_ShopGlass",
                "external_cc0_asset": f"{ext}/polyhaven/models/rollershutter_door/1k/rollershutter_door_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Materials/M_GlassWithRoughness",
            },
            "street_tree": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CityStreets/Foliage/SM_LondonPlane_Tree",
                "external_cc0_asset": f"{ext}/polyhaven/models/jacaranda_tree/2k/jacaranda_tree_2k.gltf",
                "robotsimue_builtin_fallback": "/Game/RobotSim/Worlds/ForestHF2km/Assets/SM_Forest_Birch_final",
            },
            "vehicle_sedan": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/CitySample/Vehicles/SM_Sedan_Modern",
                "external_cc0_asset": f"{ext}/fuel/suv/meshes/suv.obj",
                "robotsimue_builtin_fallback": "/Game/Materials/M_TruckMetallic_Master",
            },
            "street_lamp": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Shanghai_StreetLamp",
                "external_cc0_asset": f"{ext}/polyhaven/models/street_lamp_01/1k/street_lamp_01_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_Lamp03",
            },
            "street_seating": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Cafe_Bench",
                "external_cc0_asset": f"{ext}/polyhaven/models/modular_street_seating/1k/modular_street_seating_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_Chair01",
            },
            "trash_bin": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Shanghai_TrashBin",
                "external_cc0_asset": f"{ext}/polyhaven/models/metal_trash_can/1k/metal_trash_can_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_PlasticBin01",
            },
            "utility_box": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Street_PowerBox",
                "external_cc0_asset": f"{ext}/polyhaven/models/utility_box_01/1k/utility_box_01_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_AssemblyLineBox01",
            },
            "fire_hydrant": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_China_FireHydrant",
                "external_cc0_asset": f"{ext}/polyhaven/models/fire_hydrant/1k/fire_hydrant_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_Canister01",
            },
            "coffee_cart": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Daxue_CoffeeCart",
                "external_cc0_asset": f"{ext}/polyhaven/models/CoffeeCart_01/1k/CoffeeCart_01_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_AssemblyLineTable02",
            },
            "delivery_locker": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_HiveBox_Locker",
                "external_cc0_asset": f"{ext}/polyhaven/models/utility_box_01/1k/utility_box_01_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_AssemblyLineBox02",
            },
            "bollard": {
                "kind": "static_mesh",
                "fab_or_tripo_override": None,
                "example_override": "/Game/RobotSim/Staging/Tripo/SM_Smart_Bollard",
                "external_cc0_asset": f"{ext}/polyhaven/models/concrete_road_barrier_02/1k/concrete_road_barrier_02_1k.gltf",
                "robotsimue_builtin_fallback": "/Game/Materials/M_BaseMetal",
            },
        },
    }
    overrides_path.write_text(json.dumps(overrides_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    recipe_doc = {
        "schema": "lingtu.sim.unreal-world-import-recipe.v1",
        "world_package": f"{WORLD_ID}@{WORLD_VERSION}",
        "binding": f"WorldVisual:{WORLD_ID}",
        "target_level": TARGET_UE_LEVEL,
        "coordinate_contract": {
            "source_frame": "mujoco_rh_z_up_m",
            "unreal_frame": "unreal_lh_z_up_cm",
            "linear_scale_m_to_cm": 100.0,
            "axis_mapping": ["x", "-y", "z"],
            "quaternion_conversion": "(-qx, qy, -qz, qw)",
        },
        "preplaced_robot_bindings": 0,
        "visual_collision_policy": "NoCollision",
        "lighting": {
            "global_illumination": "Lumen",
            "reflections": "Lumen",
            "shadow_method": "VirtualShadowMaps",
        },
        "sources": {
            "semantic_entities": _file_record(repo_root, sem_path),
            "mujoco_mjcf": _file_record(repo_root, mjcf_path),
            "ue_asset_overrides": _file_record(repo_root, overrides_path),
        },
    }
    recipe_path.write_text(json.dumps(recipe_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return overrides_path, recipe_path


def _emit_forma_script(spec: dict[str, Any], out_path: Path) -> None:
    """Emit a standalone strict Forma-Pipe script directly from spec."""
    mats = spec["materials"]
    lines = [
        f"# Generated single-source Forma world: {spec['world_id']}@{spec['version']}",
        "# RH Z-up meters — exact 1:1 parity with MuJoCo MJCF and Nav-Truth grid.",
        "",
    ]
    for e in spec["entities"]:
        eid = e["id"]
        x, y, z = e["position_m"]
        grp = e["group"]
        m_name = e["material"]
        m = mats[m_name]
        r, g, b, _ = m["rgba"]
        mat_args = f'"{m_name}",color=({r:.3f},{g:.3f},{b:.3f}),metallic={m["metallic"]:.2f},roughness={m["roughness"]:.2f}'
        if "emissive" in m:
            er, eg, eb = m["emissive"]
            mat_args += f",emissive=({er:.3f},{eg:.3f},{eb:.3f}),emissive_strength=2.4"

        # Tiny 0.0002 m visual inset only on collision boxes prevents shared coplanar non-manifold edges
        # if flattened, while preserving <= 0.2 mm parity with MuJoCo physics.
        if e["shape"] == "box":
            sx, sy, sz = e["size_m"]
            if e["collision"] and min(sx, sy, sz) > 0.02:
                sx, sy, sz = sx - 0.0004, sy - 0.0004, sz - 0.0004
            yaw = float(e.get("yaw_deg", 0.0))
            prim = f"box({sx:.5f},{sy:.5f},{sz:.5f})"
            if abs(yaw) > 1e-5:
                prim += f" | rot(0,0,{yaw:.4f})"
            prim += f" | move({x:.5f},{y:.5f},{z:.5f})"
        else:
            rad = float(e["radius_m"])
            h = float(e["height_m"])
            if e["collision"] and h > 0.02:
                h -= 0.0004
            prim = f"cyl({rad:.5f},{h:.5f},segs=20) | move({x:.5f},{y:.5f},{z:.5f})"
            if h >= 0.30:
                prim += " | smooth(angle=35)"

        lines.append(f'{eid} = {prim} | mat({mat_args}) | group("{grp}")')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _emit_mujoco_xml(spec: dict[str, Any], out_xml: Path) -> None:
    """Emit zero-interpenetration MuJoCo 4.1 MJCF directly from spec."""
    mats = spec["materials"]
    lines = [
        f'<mujoco model="{spec["world_id"]}">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.005" integrator="implicitfast" solver="Newton" iterations="100" gravity="0 0 -9.81"/>',
        '  <size memory="128M"/>',
        "  <visual>",
        '    <global offwidth="1280" offheight="720"/>',
        '    <headlight diffuse="0.62 0.59 0.54" ambient="0.30 0.32 0.35" specular="0.08 0.08 0.08"/>',
        '    <quality shadowsize="4096"/>',
        '    <map znear="0.0002" zfar="2.0"/>',
        "  </visual>",
        "  <asset>",
    ]
    for m_name, m in sorted(mats.items()):
        r, g, b, a = m["rgba"]
        shin = max(0.02, 1.0 - float(m["roughness"]))
        spec_val = 0.35 if m["metallic"] > 0.3 else 0.08
        em_attr = ' emission="0.65"' if "emissive" in m else ""
        lines.append(
            f'    <material name="{m_name}" rgba="{r:.4f} {g:.4f} {b:.4f} {a:.4f}" '
            f'specular="{spec_val:.2f}" shininess="{shin:.2f}"{em_attr}/>'
        )
    lines.append("  </asset>")
    lines.append("  <worldbody>")
    lines.append('    <light name="sun_golden" pos="30 -40 42" dir="0.28 0.85 -0.45" diffuse="0.95 0.78 0.56" castshadow="true"/>')
    lines.append('    <light name="sky_fill" pos="60 30 60" dir="-0.1 -0.2 -1" diffuse="0.28 0.34 0.44" castshadow="false"/>')

    for e in spec["entities"]:
        x, y, z = e["position_m"]
        yaw_rad = math.radians(float(e.get("yaw_deg", 0.0)))
        quat_attr = ""
        if abs(yaw_rad) > 1e-6:
            qw = math.cos(0.5 * yaw_rad)
            qz = math.sin(0.5 * yaw_rad)
            quat_attr = f' quat="{qw:.6f} 0 0 {qz:.6f}"'
        if e["collision"]:
            fx, fy, fz = e["friction"]
            phys_attr = f'contype="1" conaffinity="1" condim="3" group="1" friction="{fx:.4f} {fy:.4f} {fz:.4f}"'
        else:
            phys_attr = 'contype="0" conaffinity="0" group="2"'

        if e["shape"] == "box":
            sx, sy, sz = e["size_m"]
            lines.append(
                f'    <geom name="{e["id"]}" type="box" pos="{x:.5f} {y:.5f} {z:.5f}"{quat_attr} '
                f'size="{0.5*sx:.5f} {0.5*sy:.5f} {0.5*sz:.5f}" material="{e["material"]}" {phys_attr}/>'
            )
        else:
            r = float(e["radius_m"])
            h = float(e["height_m"])
            lines.append(
                f'    <geom name="{e["id"]}" type="cylinder" pos="{x:.5f} {y:.5f} {z:.5f}"{quat_attr} '
                f'size="{r:.5f} {0.5*h:.5f}" material="{e["material"]}" {phys_attr}/>'
            )

    lines.append("  </worldbody>")
    lines.append("</mujoco>")
    out_xml.parent.mkdir(parents=True, exist_ok=True)
    out_xml.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_heightfield(spec: dict[str, Any], out_bin: Path) -> tuple[list[int], list[float], list[float]]:
    """Write a compact corridor elevation grid matching visual-projection metadata."""
    nx, ny = 65, 33
    xmin, xmax = -28.0, 192.0
    ymin, ymax = -21.5, 21.5
    ys = np.linspace(ymin, ymax, ny)
    # 0.00 m roadway/bike lanes (|y| <= 5.55), 0.14 m sidewalks & building plinths (|y| > 5.55).
    z_grid = np.zeros((ny, nx), dtype=np.float32)
    for iy, yv in enumerate(ys):
        if abs(float(yv)) > 5.55:
            z_grid[iy, :] = 0.14
    z_min = float(z_grid.min())
    z_max = float(z_grid.max())
    norm = ((z_grid - z_min) / max(z_max - z_min, 0.14)).astype(np.float32)
    out_bin.parent.mkdir(parents=True, exist_ok=True)
    with out_bin.open("wb") as f:
        f.write(struct.pack("<ii", nx, ny))
        f.write(norm.tobytes())
    return [nx, ny], [xmax - xmin, ymax - ymin], [(xmax - xmin) / (nx - 1), (ymax - ymin) / (ny - 1)]


def _rasterize_nav_truth_grid(spec: dict[str, Any], out_npz: Path) -> dict[str, Any]:
    """Rasterize exact solid occupancy & semantic surface IDs from collision=True entities."""
    cfg = spec["nav_truth_grid"]
    ox, oy, oz = (float(v) for v in cfg["origin_m"])
    mx, my, mz = (float(v) for v in cfg["max_m"])
    vs = float(cfg["voxel_size_m"])
    nx = int(round((mx - ox) / vs))
    ny = int(round((my - oy) / vs))
    nz = int(round((mz - oz) / vs))
    occupied = np.zeros((nx, ny, nz), dtype=np.uint8)
    surface_id = np.zeros((nx, ny, nz), dtype=np.uint8)
    sids = spec["surface_ids"]

    for e in spec["entities"]:
        if not e["collision"]:
            continue
        x, y, z = e["position_m"]
        sid = int(sids[e["sensor_surface"]])
        if e["shape"] == "box":
            hx, hy, hz = 0.5 * e["size_m"][0], 0.5 * e["size_m"][1], 0.5 * e["size_m"][2]
            ix0 = max(0, int(math.floor((x - hx - ox) / vs)))
            ix1 = min(nx, int(math.ceil((x + hx - ox) / vs)))
            iy0 = max(0, int(math.floor((y - hy - oy) / vs)))
            iy1 = min(ny, int(math.ceil((y + hy - oy) / vs)))
            iz0 = max(0, int(math.floor((z - hz - oz) / vs)))
            iz1 = min(nz, int(math.ceil((z + hz - oz) / vs)))
            if ix1 <= ix0 or iy1 <= iy0 or iz1 <= iz0:
                continue
            occupied[ix0:ix1, iy0:iy1, iz0:iz1] = 1
            surface_id[ix0:ix1, iy0:iy1, iz0:iz1] = sid
        else:
            r = float(e["radius_m"])
            hz = 0.5 * float(e["height_m"])
            ix0 = max(0, int(math.floor((x - r - ox) / vs)))
            ix1 = min(nx, int(math.ceil((x + r - ox) / vs)))
            iy0 = max(0, int(math.floor((y - r - oy) / vs)))
            iy1 = min(ny, int(math.ceil((y + r - oy) / vs)))
            iz0 = max(0, int(math.floor((z - hz - oz) / vs)))
            iz1 = min(nz, int(math.ceil((z + hz - oz) / vs)))
            if ix1 <= ix0 or iy1 <= iy0 or iz1 <= iz0:
                continue
            xs = ox + (np.arange(ix0, ix1) + 0.5) * vs - x
            ys = oy + (np.arange(iy0, iy1) + 0.5) * vs - y
            # Include cylinder boundary voxels generously within half-voxel tolerance.
            disk = (xs[:, None] ** 2 + ys[None, :] ** 2) <= (r + 0.5 * vs) ** 2
            occ_sl = occupied[ix0:ix1, iy0:iy1, iz0:iz1]
            sid_sl = surface_id[ix0:ix1, iy0:iy1, iz0:iz1]
            occ_sl[disk[:, :, None] & np.ones((1, 1, iz1 - iz0), dtype=bool)] = 1
            sid_sl[disk[:, :, None] & np.ones((1, 1, iz1 - iz0), dtype=bool)] = sid

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_npz,
        occupied=occupied,
        surface_id=surface_id,
        origin_m=np.asarray([ox, oy, oz], dtype=np.float64),
        voxel_size_m=np.asarray([vs], dtype=np.float64),
    )
    return {
        "shape": [nx, ny, nz],
        "voxel_size_m": vs,
        "occupied_voxels": int(occupied.sum()),
        "bytes": int(out_npz.stat().st_size),
    }


def compile_world(repo_root: Path, *, seed: int = 20261225) -> dict[str, Any]:
    repo_root = Path(repo_root).resolve()
    pkg_dir = repo_root / "sim" / "packages" / "worlds" / WORLD_ID / WORLD_VERSION
    pkg_dir.mkdir(parents=True, exist_ok=True)
    for sub in ("physics", "visual", "generated", "provenance"):
        (pkg_dir / sub).mkdir(exist_ok=True)

    spec = build_world_spec(seed=seed)
    check_zero_interpenetration(spec, eps_m=1e-4)
    clearance = check_robot_spawn_clearance(spec)
    layout_sha = compute_layout_sha256(spec)

    forma_path = pkg_dir / "generated" / f"{WORLD_ID}.forma"
    glb_path = pkg_dir / "visual" / f"{WORLD_ID}.glb"
    quad_path = pkg_dir / "visual" / f"{WORLD_ID}_quad.png"
    mjcf_path = pkg_dir / "physics" / f"{WORLD_ID}.xml"
    sem_path = pkg_dir / "generated" / "semantic-entities.json"
    hf_path = pkg_dir / "generated" / "heightfield_f32.bin"
    grid_path = pkg_dir / "generated" / "nav_truth_grid.npz"
    proj_path = pkg_dir / "visual" / "world.visual-projection.json"
    prov_path = pkg_dir / "provenance" / "generation.json"
    manifest_path = pkg_dir / "world.package.yaml"

    # Track 1: Forma strict watertight build + inspect.
    forma_bin = _find_forma()
    _emit_forma_script(spec, forma_path)
    t0 = time.perf_counter()
    ev = subprocess.run(
        [
            forma_bin, "eval", "--strict", "--scene",
            "--out", str(glb_path),
            "--render", str(quad_path),
            "--view", "quad", "--size", "1024",
            str(forma_path),
        ],
        capture_output=True, text=True, check=False,
    )
    forma_wall_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    if ev.returncode != 0:
        raise RuntimeError(f"forma eval failed (rc={ev.returncode}): {ev.stderr}\n{ev.stdout[:600]}")

    forma_ver = subprocess.run([forma_bin, "--version"], capture_output=True, text=True, check=True).stdout.strip()
    ins = subprocess.run([forma_bin, "inspect", "--json", str(glb_path)], capture_output=True, text=True, check=True)
    inspect_data = json.loads(ins.stdout)

    # Track 2: MuJoCo 4.1 MJCF emit + immediate load & zero-error check.
    _emit_mujoco_xml(spec, mjcf_path)
    mj_model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    mj_data = mujoco.MjData(mj_model)
    mujoco.mj_forward(mj_model, mj_data)
    if int(mj_model.ngeom) != len(spec["entities"]):
        raise RuntimeError(f"MJCF geom count {mj_model.ngeom} != spec entity count {len(spec['entities'])}")

    # Track 3: Semantic entities + heightfield + 0.10 m voxel Nav-Truth grid.
    grid_px, extent_m, spacing_m = _write_heightfield(spec, hf_path)
    grid_info = _rasterize_nav_truth_grid(spec, grid_path)
    sem_doc = {
        "schema": "lingtu.sim.forma-semantic-entities.v1",
        "world_id": WORLD_ID,
        "version": WORLD_VERSION,
        "layout_sha256": layout_sha,
        "coordinate_frame": spec["coordinate_frame"],
        "spawn_m": spec["spawn_m"],
        "surface_ids": spec["surface_ids"],
        "entities": spec["entities"],
    }
    sem_path.write_text(json.dumps(sem_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # Canonical provenance & visual-projection metadata.
    n_col = sum(1 for e in spec["entities"] if e["collision"])
    n_vis = len(spec["entities"]) - n_col
    prov_doc = {
        "schema": "lingtu.sim.world-provenance.v1",
        "generator": "sim.tools.worlds.forma_daxuerd.compiler",
        "forma_version": forma_ver,
        "layout_sha256": layout_sha,
        "forma_wall_ms": forma_wall_ms,
        "zero_interpenetration_verified": True,
        "spawn_clearance": clearance,
        "entity_counts": {"total": len(spec["entities"]), "collision": n_col, "visual_only": n_vis},
        "glb_bytes": int(glb_path.stat().st_size),
        "mjcf_bytes": int(mjcf_path.stat().st_size),
        "nav_truth_grid": grid_info,
        "forma_inspect_invariants": {
            k: inspect_data["invariants"][k]
            for k in ("verts", "tris", "watertight", "non_manifold_edges", "boundary_edges", "components", "size")
        },
    }
    prov_path.write_text(json.dumps(prov_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    overrides_path, recipe_path = _emit_ue_bridge_files(repo_root, pkg_dir, sem_path, mjcf_path)

    bounds_min = spec["corridor_bounds_m"]["min"]
    bounds_max = spec["corridor_bounds_m"]["max"]
    proj_doc = {
        "schema": "lingtu.sim.world-visual-projection.v1",
        "binding": f"WorldVisual:{WORLD_ID}",
        "level": TARGET_UE_LEVEL,
        "package": {
            "id": WORLD_ID,
            "version": WORLD_VERSION,
            "manifest": "world.package.yaml",
            "provenance": "provenance/generation.json",
        },
        "units": {"length": "m", "up_axis": "Z", "handedness": "RH"},
        "terrain": {
            "extent_m": extent_m,
            "grid_px": grid_px,
            "sample_spacing_m": spacing_m,
            "physics_bounds_m": {"min_m": bounds_min, "max_m": bounds_max},
            "visual_bounds_m": {"min_m": bounds_min, "max_m": bounds_max},
            "assets": [
                {"path": "generated/heightfield_f32.bin", "bytes": int(hf_path.stat().st_size), "collision": True, "role": "mujoco_f32_heightfield"},
                {"path": "physics/daxuerd_forma.xml", "bytes": int(mjcf_path.stat().st_size), "collision": True, "role": "mujoco_physics_world"},
                {"path": "visual/daxuerd_forma.glb", "bytes": int(glb_path.stat().st_size), "collision": False, "role": "forma_visual_glb"},
                {"path": "visual/ue_import.recipe.json", "bytes": int(recipe_path.stat().st_size), "collision": False, "role": "ue_import_recipe"},
                {"path": "visual/ue_asset_overrides.json", "bytes": int(overrides_path.stat().st_size), "collision": False, "role": "ue_asset_overrides"},
                {"path": "generated/semantic-entities.json", "bytes": int(sem_path.stat().st_size), "collision": False, "role": "forma_semantic_entities"},
                {"path": "generated/nav_truth_grid.npz", "bytes": int(grid_path.stat().st_size), "collision": False, "role": "nav_truth_occupancy_grid"},
            ],
        },
        "entities": [],
        "spawn_alignment": {"aligned_to_heightmap": True, "position_m": spec["spawn_m"]},
    }
    proj_path.write_text(json.dumps(proj_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # Canonical world.package.yaml manifest validated by CatalogResolver.
    content_files = [
        {"path": rel, "size": int((pkg_dir / rel).stat().st_size)}
        for rel in (
            f"physics/{WORLD_ID}.xml",
            f"visual/{WORLD_ID}.glb",
            f"visual/{WORLD_ID}_quad.png",
            "visual/world.visual-projection.json",
            "visual/ue_import.recipe.json",
            "visual/ue_asset_overrides.json",
            f"generated/{WORLD_ID}.forma",
            "generated/semantic-entities.json",
            "generated/heightfield_f32.bin",
            "generated/nav_truth_grid.npz",
            "provenance/generation.json",
        )
    ]
    manifest = {
        "schema": "lingtu.sim.world-package.v1",
        "id": WORLD_ID,
        "version": WORLD_VERSION,
        "kind": "world",
        "description": "Single-source Forma 0.4.5 Daxue Rd corridor with zero-interpenetration MuJoCo 4.1 physics, 0.10 m nav-truth grid, and UE 5.8 RobotSimUE bridge.",
        "physics": {
            "mjcf": f"physics/{WORLD_ID}.xml",
            "global_policy": {
                "timestep_s": 0.005,
                "integrator": "implicitfast",
                "solver": "newton",
                "iterations": 100,
                "gravity_mps2": [0.0, 0.0, -9.81],
            },
        },
        "visual": {
            "binding": f"WorldVisual:{WORLD_ID}",
            "level": TARGET_UE_LEVEL,
            "projection": "visual/world.visual-projection.json",
        },
        "entities": [],
        "provenance": {"path": "provenance/generation.json"},
        "content": {
            "files": content_files,
            "provenance": {"path": "provenance/generation.json"},
            "visual_projection": {"path": "visual/world.visual-projection.json"},
        },
    }
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return prov_doc


def main() -> None:
    parser = argparse.ArgumentParser(description="Compile single-source Forma Daxue Rd LingTu world package.")
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[4])
    parser.add_argument("--seed", type=int, default=20261225)
    args = parser.parse_args()
    summary = compile_world(args.repo_root, seed=args.seed)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
