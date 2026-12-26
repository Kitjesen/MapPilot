"""Contract tests for the single-source Forma Daxue Rd world & UE 5.8 bridge."""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

import mujoco

from sim.catalog import CatalogResolver
from sim.tools.worlds.forma_daxuerd.layout import (
    WORLD_ID,
    WORLD_VERSION,
    build_world_spec,
    check_robot_spawn_clearance,
    check_zero_interpenetration,
)
from sim.tools.worlds.forma_daxuerd.verify_closed_loop import (
    EXPECTED_PLANS,
    SESSION_REL,
    _gate2_static_parity,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
WORLD_DIR = REPO_ROOT / "sim" / "packages" / "worlds" / WORLD_ID / WORLD_VERSION
WORLD_MJCF = WORLD_DIR / "physics" / f"{WORLD_ID}.xml"
UNREAL_SESSION_REL = Path("sim/sessions/examples/thunderv4_daxuerd_unreal/session.yaml")
UE_CONTENT_ROOT = REPO_ROOT / "sim" / "runtime" / "visual" / "RobotSimUE" / "Content"
UE_BUILDER_PATH = REPO_ROOT / "sim" / "runtime" / "visual" / "RobotSimUE" / "Scripts" / "build_daxuerd_ue.py"


def _load_ue_builder():
    spec = importlib.util.spec_from_file_location("build_daxuerd_ue", UE_BUILDER_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_layout_zero_overlap() -> None:
    # Ensure canonical corridor entities have no interpenetration or blocked spawn.
    spec = build_world_spec()
    check_zero_interpenetration(spec, eps_m=1e-4)
    check_robot_spawn_clearance(spec)


def test_catalog_resolves_session(tmp_path: Path) -> None:
    resolver = CatalogResolver.from_repository(REPO_ROOT)
    resolved = resolver.resolve(REPO_ROOT / SESSION_REL)
    resolved.write_bundle(tmp_path)
    for name in EXPECTED_PLANS:
        plan_path = tmp_path / name
        assert plan_path.is_file()
        doc = json.loads(plan_path.read_text(encoding="utf-8"))
        assert doc.get("session_id") == "thunderv4_daxuerd_forma"


def test_static_three_track_parity() -> None:
    parity = _gate2_static_parity(REPO_ROOT)
    assert parity["ok"] is True
    assert parity["zero_interpenetration_pairs"] == 0
    assert parity["collision_entities_matched"] == 181
    assert parity["missing_glb_collision_parts"] == []
    assert parity["max_glb_vs_mjcf_part_aabb_err_m"] <= 0.005
    assert parity["max_world_bbox_err_m"] <= 0.01

    model = mujoco.MjModel.from_xml_path(str(WORLD_MJCF))
    assert int(model.ngeom) == 446
    assert float(model.vis.map.znear) * float(model.stat.extent) <= 0.5


def test_unreal_session_resolves(tmp_path: Path) -> None:
    # Verify official CatalogResolver produces UE 5.8 visual + sensor plans.
    resolver = CatalogResolver.from_repository(REPO_ROOT)
    resolved = resolver.resolve(REPO_ROOT / UNREAL_SESSION_REL)
    resolved.write_bundle(tmp_path)
    for name in EXPECTED_PLANS:
        doc = json.loads((tmp_path / name).read_text(encoding="utf-8"))
        assert doc.get("session_id") == "thunderv4_daxuerd_unreal"

    visual = json.loads((tmp_path / "visual.plan.json").read_text(encoding="utf-8"))
    assert visual["backends"] == {"physics": "mujoco", "visual": "unreal"}
    assert visual["world"]["level"] == "/Game/RobotSim/Maps/DaxueRd_Forma"
    assert visual["robots"][0]["binding"] == "RobotVisual:ThunderV4"

    sensor = json.loads((tmp_path / "sensor.plan.json").read_text(encoding="utf-8"))
    assert {"rgb", "depth", "mid360", "imu", "truth_odom"}.issubset(set(sensor["streams"]))


def test_ue_bridge_contracts() -> None:
    recipe = json.loads((WORLD_DIR / "visual" / "ue_import.recipe.json").read_text(encoding="utf-8"))
    overrides = json.loads((WORLD_DIR / "visual" / "ue_asset_overrides.json").read_text(encoding="utf-8"))
    assert recipe["schema"] == "lingtu.sim.unreal-world-import-recipe.v1"
    assert recipe["target_level"] == "/Game/RobotSim/Maps/DaxueRd_Forma"
    assert recipe["preplaced_robot_bindings"] == 0
    assert recipe["visual_collision_policy"] == "NoCollision"
    assert recipe["lighting"] == {
        "global_illumination": "Lumen",
        "reflections": "Lumen",
        "shadow_method": "VirtualShadowMaps",
    }

    # Confirm every built-in RobotSimUE fallback asset exists on disk.
    assert overrides["schema"] == "lingtu.sim.ue-visual-overrides.v1"
    for sem_cls, entry in overrides["bindings"].items():
        fb = entry["robotsimue_builtin_fallback"]
        assert fb.startswith("/Game/"), f"{sem_cls} fallback must start with /Game/"
        uasset = UE_CONTENT_ROOT / (fb.removeprefix("/Game/") + ".uasset")
        assert uasset.is_file(), f"Missing fallback asset for {sem_cls}: {uasset}"

    # Verify coordinate transform matches LingTuSimVisualTransform.cpp verbatim.
    ue_mod = _load_ue_builder()
    pos_cm, q_xyzw = ue_mod.mujoco_to_unreal_transform((26.0, -4.5, 0.5), (0.70710678, 0.0, 0.0, 0.70710678))
    assert math.isclose(pos_cm[0], 2600.0, abs_tol=1e-6)
    assert math.isclose(pos_cm[1], 450.0, abs_tol=1e-6)
    assert math.isclose(pos_cm[2], 50.0, abs_tol=1e-6)
    assert math.isclose(q_xyzw[2], -0.70710678, abs_tol=1e-6)
    assert math.isclose(q_xyzw[3], 0.70710678, abs_tol=1e-6)

    # Verify 3-tier priority: Fab/Tripo -> external CC0 -> builtin fallback.
    sample = {
        "bindings": {
            "street_lamp": {
                "kind": "static_mesh",
                "fab_or_tripo_override": "/Game/Fab/SM_Lamp",
                "external_cc0_asset": "ext/lamp.gltf",
                "robotsimue_builtin_fallback": "/Game/Meshes/SM_Lamp03",
            }
        }
    }
    assert ue_mod.resolve_visual_binding("street_lamp", sample, lambda p: p == "/Game/Fab/SM_Lamp")["source"] == "fab_or_tripo_override"
    assert ue_mod.resolve_visual_binding("street_lamp", sample, lambda p: p == "ext/lamp.gltf")["source"] == "external_cc0_asset"
    assert ue_mod.resolve_visual_binding("street_lamp", sample, lambda _p: False)["source"] == "robotsimue_builtin_fallback"
