"""LingTu built-in plugin catalog.

This file is the product-owned bridge between importable module files and the
generic runtime registry. Importing a module listed here runs its ``@register``
decorators, which makes the plugin visible to factories and services through
``runtime.registry``.

It is deliberately not a planner, Product, or module orchestrator:

- Products decide which capabilities a launch wants;
- ``runtime.plugin_seed`` owns the generic import/seed mechanics;
- this catalog owns LingTu's concrete built-in module list;
- transport adapters are native DDS or process-local implementations.
"""

from __future__ import annotations

from collections.abc import Mapping

from runtime.plugin_seed import register_plugin_module_catalog

CATALOG_NAME = "lingtu_builtin"
BASE_PLUGIN_MODULES: Mapping[str, tuple[str, ...]] = {
    "driver": ("drivers.sim.stub",),
    "driver_protocol": ("drivers.sim.stub",),
    "driver_sim": ("drivers.sim.mujoco.driver",),
    "teleop": ("drivers.real.camera_jpeg_relay",),
    "camera": ("drivers.real.camera.dds_module",),
    "navigation": (
        "nav.commands.module",
        "nav.inspection.service",
        "nav.skills.skills_module",
    ),
    "slam": (
        "localization.adapters.status",
        "localization.adapters.relocalization",
    ),
    "perception": (
        "perception.backends",
        "perception.module",
    ),
    "decision": (
        "decision.modules.semantic_planner",
        "decision.modules.visual_servo",
    ),
    "llm": (
        "decision.llm.client",
        "decision.modules.llm",
    ),
    "memory": (
        "memory.modules.semantic",
        "memory.modules.episodic",
        "memory.modules.locations",
        "memory.modules.vector",
        "memory.modules.temporal",
    ),
    "gateway": (
        "gateway.gateway_module",
        "gateway.mcp_server",
        "lingtu.mode_controller",
        "lingtu.assembly.graph.loader",
    ),
}


BUILTIN_PLUGIN_MODULES: Mapping[str, tuple[str, ...]] = BASE_PLUGIN_MODULES


DEFAULT_BUILTIN_PLUGIN_GROUPS: tuple[str, ...] = (
    "driver",
    "teleop",
    "camera",
    "navigation",
    "slam",
    "perception",
    "llm",
    "decision",
    "memory",
)


def install_builtin_plugin_catalog() -> None:
    """Register the LingTu product catalog with the runtime seed hook."""

    register_plugin_module_catalog(
        CATALOG_NAME,
        BUILTIN_PLUGIN_MODULES,
        default_groups=DEFAULT_BUILTIN_PLUGIN_GROUPS,
        replace=True,
    )


install_builtin_plugin_catalog()
