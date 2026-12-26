"""Build /Game/RobotSim/Maps/DaxueRd_Forma in Unreal Editor 5.8.

Pure coordinate & override helpers can be imported and unit-tested outside UE.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import traceback
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

try:
    import unreal  # type: ignore[import-not-found]
except ModuleNotFoundError:
    unreal = None

PROJECT_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[5]
WORLD_PKG_DIR = REPO_ROOT / "sim" / "packages" / "worlds" / "daxuerd_forma" / "1.0.0"
RECIPE_PATH = Path(os.environ.get("LINGTU_DAXUERD_RECIPE", WORLD_PKG_DIR / "visual" / "ue_import.recipe.json")).resolve()
OVERRIDES_PATH = Path(os.environ.get("LINGTU_DAXUERD_OVERRIDES", WORLD_PKG_DIR / "visual" / "ue_asset_overrides.json")).resolve()
ENV_GLB_PATH = Path(os.environ.get("LINGTU_DAXUERD_ENV_GLB", REPO_ROOT / "build" / "daxuerd-urban-ue" / "daxuerd_urban_env.glb")).resolve()
EVIDENCE_ROOT = Path(os.environ.get("LINGTU_DAXUERD_EVIDENCE_ROOT", REPO_ROOT / "build" / "daxuerd-urban-ue" / "unreal")).resolve()
SUCCESS_SENTINEL = EVIDENCE_ROOT / "DaxueRd_Forma.success.json"
ERROR_SENTINEL = EVIDENCE_ROOT / "DaxueRd_Forma.error.json"
SCREENSHOT_PATH = EVIDENCE_ROOT / "DaxueRd_Forma_Hero_1920x1080.png"
UNATTENDED = os.environ.get("LINGTU_DAXUERD_UNATTENDED") == "1"

TARGET_LEVEL = "/Game/RobotSim/Maps/DaxueRd_Forma"
ASSET_ROOT = "/Game/RobotSim/Worlds/DaxueRdForma"
PREPLACED_ROBOT_BINDINGS = 0
FORBIDDEN_BINDING_TAGS = {"LingTuBodyBinding"}


def mujoco_to_unreal_transform(
    pos_m: tuple[float, float, float] | list[float],
    quat_wxyz: tuple[float, float, float, float] | list[float] = (1.0, 0.0, 0.0, 0.0),
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """Convert MuJoCo RH Z-up meters (wxyz) to UE LH Z-up cm (xyzw).

    Matches LingTuSimVisualTransform.cpp verbatim:
      pos_cm = (100 * x, -100 * y, 100 * z)
      quat_xyzw = (-qx, qy, -qz, qw)
    """
    px, py, pz = (float(v) for v in pos_m)
    qw, qx, qy, qz = (float(v) for v in quat_wxyz)
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if norm <= 1e-12:
        raise ValueError("quaternion must have non-zero length")
    inv = 1.0 / norm
    qw, qx, qy, qz = qw * inv, qx * inv, qy * inv, qz * inv
    return (100.0 * px, -100.0 * py, 100.0 * pz), (-qx, qy, -qz, qw)


def resolve_visual_binding(
    semantic_class: str,
    overrides_doc: Mapping[str, Any],
    asset_exists_fn: Callable[[str], bool] | None = None,
) -> dict[str, Any]:
    """Resolve one semantic class using priority: Fab/Tripo -> external CC0 -> builtin fallback."""
    bindings = overrides_doc.get("bindings", {})
    if semantic_class not in bindings:
        raise KeyError(f"Unknown semantic_class in ue_asset_overrides.json: {semantic_class}")
    entry = bindings[semantic_class]
    exists = asset_exists_fn if asset_exists_fn is not None else (lambda _path: True)

    fab = entry.get("fab_or_tripo_override")
    if isinstance(fab, str) and fab.strip() and exists(fab.strip()):
        return {"source": "fab_or_tripo_override", "asset": fab.strip(), "kind": entry.get("kind", "material")}

    ext = entry.get("external_cc0_asset")
    if isinstance(ext, str) and ext.strip() and exists(ext.strip()):
        return {"source": "external_cc0_asset", "asset": ext.strip(), "kind": entry.get("kind", "material")}

    fb = entry.get("robotsimue_builtin_fallback")
    if isinstance(fb, str) and fb.strip():
        return {"source": "robotsimue_builtin_fallback", "asset": fb.strip(), "kind": entry.get("kind", "material")}

    raise ValueError(f"No valid visual binding found for semantic_class={semantic_class}")


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _asset_exists_ue(asset_path: str) -> bool:
    if asset_path.startswith("/Game/"):
        return bool(unreal.EditorAssetLibrary.does_asset_exist(asset_path))
    return (REPO_ROOT / asset_path).is_file()


def _import_env_glb() -> list[Any]:
    if not ENV_GLB_PATH.is_file():
        raise FileNotFoundError(
            f"External environment GLB missing: {ENV_GLB_PATH}. Run build_urban_city.py first."
        )
    dest = f"{ASSET_ROOT}/ImportedEnv"
    task = unreal.AssetImportTask()
    task.filename = str(ENV_GLB_PATH)
    task.destination_path = dest
    task.automated = True
    task.replace_existing = True
    task.save = True
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    return list(task.get_objects() or [])


def _spawn_lighting_rig(actor_subsys: Any) -> None:
    sun = actor_subsys.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0.0, 0.0, 3000.0))
    sun.set_actor_label("DaxueRd_Sun")
    sun.set_actor_rotation(unreal.Rotator(pitch=-24.0, yaw=32.0, roll=0.0), False)
    lc = sun.get_component_by_class(unreal.DirectionalLightComponent)
    lc.set_intensity(10.0)
    lc.set_atmosphere_sun_light(True)
    lc.set_use_temperature(True)
    lc.set_temperature(5400.0)

    sky = actor_subsys.spawn_actor_from_class(unreal.SkyLight, unreal.Vector(0.0, 0.0, 3000.0))
    sky.set_actor_label("DaxueRd_SkyLight")
    sky.get_component_by_class(unreal.SkyLightComponent).set_real_time_capture(True)

    atmo = actor_subsys.spawn_actor_from_class(unreal.SkyAtmosphere, unreal.Vector(0.0, 0.0, 0.0))
    atmo.set_actor_label("DaxueRd_SkyAtmosphere")

    fog = actor_subsys.spawn_actor_from_class(unreal.ExponentialHeightFog, unreal.Vector(0.0, 0.0, 0.0))
    fog.set_actor_label("DaxueRd_HeightFog")
    fc = fog.get_component_by_class(unreal.ExponentialHeightFogComponent)
    fc.set_fog_density(0.004)
    fc.set_fog_height_falloff(0.2)

    ppv = actor_subsys.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector(0.0, 0.0, 0.0))
    ppv.set_actor_label("DaxueRd_LumenPostProcess")
    ppv.unbound = True
    settings = ppv.settings
    settings.override_dynamic_global_illumination_method = True
    settings.dynamic_global_illumination_method = unreal.DynamicGlobalIlluminationMethod.LUMEN
    settings.override_reflection_method = True
    settings.reflection_method = unreal.ReflectionMethod.LUMEN


def _set_no_collision_and_tag(actor: Any, stable_id: str, authority_tag: str) -> None:
    actor.set_actor_enable_collision(False)
    for comp in actor.get_components_by_class(unreal.StaticMeshComponent):
        comp.set_collision_profile_name("NoCollision")
        comp.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    actor.tags = [unreal.Name("DaxueRdForma"), unreal.Name(authority_tag), unreal.Name(f"StableId:{stable_id}")]


def build_level() -> dict[str, Any]:
    if unreal is None:
        raise RuntimeError("build_level() must run inside Unreal Editor 5.8 Python")

    recipe = json.loads(RECIPE_PATH.read_text(encoding="utf-8"))
    overrides = json.loads(OVERRIDES_PATH.read_text(encoding="utf-8"))
    if recipe.get("schema") != "lingtu.sim.unreal-world-import-recipe.v1":
        raise RuntimeError(f"Unsupported recipe schema: {recipe.get('schema')}")
    if recipe.get("target_level") != TARGET_LEVEL:
        raise RuntimeError(f"Unexpected target_level: {recipe.get('target_level')}")

    resolved_bindings = {
        sem_cls: resolve_visual_binding(sem_cls, overrides, _asset_exists_ue)
        for sem_cls in overrides.get("bindings", {})
    }

    level_subsys = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    actor_subsys = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    level_subsys.new_level(TARGET_LEVEL)
    _spawn_lighting_rig(actor_subsys)

    imported_objs = _import_env_glb()
    mesh_actors = 0
    for obj in imported_objs:
        if isinstance(obj, unreal.StaticMesh):
            act = actor_subsys.spawn_actor_from_object(obj, unreal.Vector(0.0, 0.0, 0.0))
            if act is not None:
                _set_no_collision_and_tag(act, obj.get_name(), "VisualOnly")
                mesh_actors += 1

    # Assert zero preplaced robot body bindings (MuJoCo spawns Thunder V4 dynamically at runtime).
    for act in actor_subsys.get_all_level_actors():
        tag_strs = {str(t) for t in act.tags}
        if tag_strs & FORBIDDEN_BINDING_TAGS:
            raise RuntimeError(f"Forbidden preplaced robot binding found: {act.get_actor_label()}")

    # Position hero chase camera along Eastbound bike lane (MuJoCo [22.0, -5.8, 1.9] -> UE cm).
    cam_pos, _ = mujoco_to_unreal_transform((22.0, -5.8, 1.9))
    cam = actor_subsys.spawn_actor_from_class(unreal.CameraActor, unreal.Vector(*cam_pos))
    cam.set_actor_label("DaxueRd_HeroCamera")
    cam.set_actor_rotation(unreal.Rotator(pitch=-6.0, yaw=8.0, roll=0.0), False)
    cam.get_camera_component().set_field_of_view(52.0)

    if not level_subsys.save_current_level():
        raise RuntimeError(f"Failed to save Unreal level {TARGET_LEVEL}")

    EVIDENCE_ROOT.mkdir(parents=True, exist_ok=True)
    result = {
        "schema": "lingtu.sim.daxuerd-ue-build-result.v1",
        "world_package": recipe["world_package"],
        "target_level": TARGET_LEVEL,
        "env_glb": str(ENV_GLB_PATH),
        "env_glb_sha256": _sha256_file(ENV_GLB_PATH),
        "imported_objects": len(imported_objs),
        "mesh_actors_no_collision": mesh_actors,
        "preplaced_robot_bindings": PREPLACED_ROBOT_BINDINGS,
        "resolved_bindings": resolved_bindings,
        "screenshot_target": str(SCREENSHOT_PATH),
    }
    _write_json(SUCCESS_SENTINEL, result)
    unreal.log(f"LINGTU_DAXUERD_UE_BUILD_OK level={TARGET_LEVEL} actors={mesh_actors}")
    if UNATTENDED:
        unreal.SystemLibrary.quit_editor()
    return result


def main() -> None:
    try:
        build_level()
    except Exception as exc:
        _write_json(ERROR_SENTINEL, {"error": str(exc), "traceback": traceback.format_exc()})
        raise


if __name__ == "__main__" and unreal is not None:
    main()
