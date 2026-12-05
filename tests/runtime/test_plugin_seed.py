from __future__ import annotations

import importlib
import sys
from pathlib import Path

import pytest

pytestmark = [pytest.mark.sim]

from runtime.module import Module
from runtime.plugin_seed import registered_plugin_catalog_names, seed_registered_plugins
from runtime.registry import clear, get, list_plugins, register, restore, snapshot


def _restore_import_state(module_names: set[str], before: set[str]) -> None:
    """Remove seed-imported modules that were not loaded before this test."""
    for module_name in module_names:
        if module_name in before:
            continue
        sys.modules.pop(module_name, None)


def _seed_builtin(
    groups=None,
    *,
    reload_loaded: bool = False,
    strict: bool = False,
) -> dict[str, dict[str, list[str]]]:
    from lingtu.assembly.host.plugin_catalog import CATALOG_NAME

    return seed_registered_plugins(
        groups,
        catalog_names=(CATALOG_NAME,),
        reload_loaded=reload_loaded,
        strict=strict,
    )


def test_builtin_plugin_seed_restores_core_plugin_surfaces_after_clear():
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    assert "lingtu_builtin" in registered_plugin_catalog_names()

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    try:
        clear()

        report = _seed_builtin(
            groups=(
                "driver",
                "driver_sim",
                "navigation",
                "slam",
                "perception",
                "llm",
                "decision",
            ),
            reload_loaded=True,
        )

        assert set(BUILTIN_PLUGIN_MODULES) >= {
            "driver",
            "driver_sim",
            "navigation",
            "slam",
            "perception",
            "decision",
            "llm",
        }
        assert "lidar" not in BUILTIN_PLUGIN_MODULES
        assert "exploration" not in BUILTIN_PLUGIN_MODULES
        assert "reconstruction" not in BUILTIN_PLUGIN_MODULES
        assert "camera_sim" not in BUILTIN_PLUGIN_MODULES
        assert set(report) == {"loaded", "failed"}

        assert {
            "stub",
            "sim_mujoco",
        } <= set(list_plugins("driver"))
        assert "sim_endpoint" not in list_plugins("driver")
        assert list_plugins("lidar") == []
        assert list_plugins("slam") == []
        assert "cpp_slam_status" in list_plugins("localization_adapter")
        assert list_plugins("exploration") == []
        assert {"scene"} <= set(list_plugins("perception"))
        assert {"clip", "mobileclip"} <= set(list_plugins("encoder"))
        assert {"yoloe", "yolo_world", "yolo_trt", "bpu", "sim_scene"} <= set(list_plugins("detector"))
        assert {"default"} <= set(list_plugins("semantic_planner"))
        assert {"default"} <= set(list_plugins("visual_servo"))
        assert {"openai", "claude", "qwen", "moonshot", "mock"} <= set(list_plugins("llm_client"))
    finally:
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_builtin_driver_seed_excludes_retired_python_thunder_motion() -> None:
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    saved = snapshot()
    seed_modules = {
        module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules
    }
    modules_before = set(sys.modules)
    try:
        clear()

        report = _seed_builtin(
            groups=("driver", "driver_protocol"),
            reload_loaded=True,
            strict=True,
        )

        assert report["failed"] == {}
        assert "drivers.real.thunder.han_dog_module" not in {
            module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules
        }
        assert list_plugins("driver") == ["stub"]
        assert list_plugins("driver_protocol") == ["stub"]
    finally:
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_builtin_plugin_seed_can_seed_one_group_without_loading_unrelated_groups():
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    try:
        clear()

        report = _seed_builtin(groups=("navigation",), reload_loaded=True)

        assert "navigation" in report["loaded"]
        assert list_plugins("driver") == []
        assert list_plugins("detector") == []
    finally:
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_builtin_plugin_seed_preserves_preexisting_plugin_registrations():
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    try:
        clear()

        @register("driver", "preexisting")
        class FakeDriver(Module, layer=2):
            pass

        _seed_builtin(groups=("driver",), reload_loaded=True)

        assert get("driver", "preexisting") is FakeDriver
        assert set(list_plugins("driver")) == {"preexisting", "stub"}
    finally:
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_driver_plugin_seed_does_not_mutate_sys_path():
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    sys_path_before = list(sys.path)
    try:
        clear()

        _seed_builtin(groups=("driver",), reload_loaded=True)

        assert sys.path == sys_path_before
        assert list_plugins("driver") == ["stub"]
        assert "sim_mujoco" not in list_plugins("driver")
        assert "sim_ros2" not in list_plugins("driver")

        _seed_builtin(groups=("driver_sim",), reload_loaded=True)
        assert {"sim_mujoco"} <= set(list_plugins("driver"))
        assert "sim_endpoint" not in list_plugins("driver")

    finally:
        sys.path[:] = sys_path_before
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_slam_plugin_seed_stays_lightweight_for_registration_only():
    from lingtu.assembly.host.plugin_catalog import BUILTIN_PLUGIN_MODULES

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    cv2_before = sys.modules.get("cv2")
    had_cv2 = "cv2" in sys.modules
    try:
        clear()
        sys.modules.pop("cv2", None)

        _seed_builtin(groups=("slam",), reload_loaded=True)

        assert "cv2" not in sys.modules
        assert list_plugins("slam") == []
        assert list_plugins("localization_adapter") == ["cpp_slam_status"]
    finally:
        if had_cv2:
            sys.modules["cv2"] = cv2_before
        else:
            sys.modules.pop("cv2", None)
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_builtin_plugin_seed_default_groups_skip_optional_runtime_surfaces():
    from lingtu.assembly.host.plugin_catalog import (
        BUILTIN_PLUGIN_MODULES,
        DEFAULT_BUILTIN_PLUGIN_GROUPS,
    )

    saved = snapshot()
    seed_modules = {module for modules in BUILTIN_PLUGIN_MODULES.values() for module in modules}
    modules_before = set(sys.modules)
    try:
        clear()

        _seed_builtin(reload_loaded=True)

        assert "driver" in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "driver_sim" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "lidar" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "exploration" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "map" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert BUILTIN_PLUGIN_MODULES["camera"] == ("drivers.real.camera.dds_module",)
        assert not any(group.endswith("_ros2") for group in DEFAULT_BUILTIN_PLUGIN_GROUPS)
        assert "navigation_lcm" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "slam_lcm" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "gateway" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "visualization" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "webrtc" not in DEFAULT_BUILTIN_PLUGIN_GROUPS
        assert "stub" in list_plugins("driver")
        assert "thunder" not in list_plugins("driver")
        assert "sim_mujoco" not in list_plugins("driver")
        assert "sim_ros2" not in list_plugins("driver")
        assert "ros2_map_output" not in list_plugins("map")
        assert "ros2_nav_input" not in list_plugins("navigation")
        assert "ros2_nav_output" not in list_plugins("navigation")
        assert "lcm_nav_input" not in list_plugins("navigation")
        assert "lcm_nav_output" not in list_plugins("navigation")
        assert "ros2_slam_bridge" not in list_plugins("localization_adapter")
        assert "removed_endpoint" not in list_plugins("localization_adapter")
        assert list_plugins("semantic_planner") == ["default"]
        assert list_plugins("visual_servo") == ["default"]
        assert list_plugins("gateway") == []
        assert list_plugins("webrtc") == []
    finally:
        restore(saved)
        _restore_import_state(seed_modules, modules_before)


def test_legacy_ros2_environment_flags_do_not_restore_removed_plugins(monkeypatch):
    import lingtu.assembly.host.plugin_catalog as plugin_seed

    monkeypatch.delenv("LINGTU_ENABLE_ROS2_COMPAT", raising=False)
    monkeypatch.delenv("LINGTU_ENABLE_LEGACY_ROS2_SERVICES", raising=False)
    plugin_seed = importlib.reload(plugin_seed)
    assert "map_ros2" not in plugin_seed.BUILTIN_PLUGIN_MODULES
    assert "slam_ros2" not in plugin_seed.BUILTIN_PLUGIN_MODULES

    monkeypatch.setenv("LINGTU_ENABLE_ROS2_COMPAT", "1")
    plugin_seed = importlib.reload(plugin_seed)
    assert "map_ros2" not in plugin_seed.BUILTIN_PLUGIN_MODULES
    assert "navigation_ros2" not in plugin_seed.BUILTIN_PLUGIN_MODULES
    assert "slam_ros2" not in plugin_seed.BUILTIN_PLUGIN_MODULES

    monkeypatch.delenv("LINGTU_ENABLE_ROS2_COMPAT", raising=False)
    monkeypatch.delenv("LINGTU_ENABLE_LEGACY_ROS2_SERVICES", raising=False)
    importlib.reload(plugin_seed)


def test_core_plugin_seed_has_no_lingtu_product_catalog() -> None:
    import runtime.plugin_seed as plugin_seed

    source = Path(plugin_seed.__file__).read_text(encoding="utf-8-sig")

    assert "BUILTIN_PLUGIN_MODULES" not in source
    assert "lingtu" not in source
    assert "runtime.adapters.ros2" not in source
    assert "drivers.real.thunder" not in source
    assert "maps.modules.occupancy" not in source
    assert hasattr(plugin_seed, "seed_plugin_modules")
