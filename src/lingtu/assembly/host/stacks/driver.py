"""Local and simulation Host driver stack.

Real robot motion is intentionally absent from this Module factory. Field
Products use ProductControl and the native ``lingtu-driver`` process.
"""

from __future__ import annotations

import platform
import sys
from importlib import import_module, reload

from runtime.config import get_config
from runtime.host import HostBuilder
from runtime.plugin_seed import seed_registered_plugins
from runtime.registry import auto_select, get

_SIM_DRIVER_KEYS = frozenset({"sim", "sim_mujoco", "mujoco_inproc", "sim_endpoint"})
_RETIRED_FIELD_DRIVER_KEYS = frozenset({"thunder", "thunder_remote", "grpc_brainstem"})
_DRIVER_KEY_ALIASES = {
    "sim": "sim_mujoco",
    "mujoco_inproc": "sim_mujoco",
}
_DRIVER_FALLBACK_MODULES: dict[str, tuple[str, ...]] = {
    "auto": ("drivers.sim.stub",),
    "stub": ("drivers.sim.stub",),
    "sim": ("drivers.sim.mujoco.driver",),
    "sim_mujoco": ("drivers.sim.mujoco.driver",),
    "mujoco_inproc": ("drivers.sim.mujoco.driver",),
    "sim_endpoint": ("drivers.sim.endpoint",),
}


def seed_driver_plugins_for_runtime(
    key: str | None = None,
    *,
    reload_loaded: bool = False,
) -> None:
    """Seed driver plugin groups needed by a runtime key or protocol."""
    groups = ["driver"]
    if key in _SIM_DRIVER_KEYS:
        groups.append("driver_sim")
    seed_registered_plugins(groups=tuple(groups), reload_loaded=reload_loaded)


def _registered_key(category: str, key: str) -> str | None:
    candidates = (key,)
    if category == "driver":
        alias = _DRIVER_KEY_ALIASES.get(key)
        if alias is not None and alias != key:
            candidates = (key, alias)
    for candidate in candidates:
        try:
            get(category, candidate)
            return candidate
        except KeyError:
            pass
    return None


def ensure_driver_runtime_registered(category: str, key: str) -> str:
    """Ensure a local or simulation driver registry key can be resolved."""
    normalized = str(key or "").strip()
    if (category == "driver" and normalized in _RETIRED_FIELD_DRIVER_KEYS) or (
        category == "driver_protocol" and normalized == "grpc_brainstem"
    ):
        raise RuntimeError(
            f"Python driver {normalized!r} was removed; start a real Product through "
            "ProductControl so the native lingtu-driver owns motion"
        )

    registered = _registered_key(category, normalized)
    if registered is not None:
        return registered

    for reload_loaded in (False, True):
        seed_driver_plugins_for_runtime(normalized, reload_loaded=reload_loaded)
        registered = _registered_key(category, normalized)
        if registered is not None:
            return registered

    for module_name in _DRIVER_FALLBACK_MODULES.get(normalized, ()):
        if module_name in sys.modules:
            reload(sys.modules[module_name])
        else:
            import_module(module_name)

    return _registered_key(category, normalized) or normalized


def _driver_module(name: str) -> type:
    if name == "auto":
        seed_driver_plugins_for_runtime()
        name = auto_select("driver", platform=platform.machine().lower()) or "stub"
    key = ensure_driver_runtime_registered("driver", name)
    return get("driver", key)


def driver(robot: str = "stub", **config) -> HostBuilder:
    """Driver connection stack.

    ``robot`` selects a registered ``driver`` name directly::

        driver("stub")
    """
    if "driver_backend" in config:
        raise TypeError(
            "driver_backend= was removed; pass a registered driver key as the "
            "first argument (stub, sim_mujoco, or sim_endpoint). Real Products "
            "must use ProductControl and the native lingtu-driver"
        )

    cfg = get_config()
    bp = HostBuilder()
    DriverCls = _driver_module(robot)
    driver_config = dict(config)

    driver_config.setdefault("dog_host", cfg.driver.dog_host)
    driver_config.setdefault("dog_port", cfg.driver.dog_port)
    driver_config.setdefault("auto_enable", cfg.driver.auto_enable)
    driver_config.setdefault("auto_standup", cfg.driver.auto_standup)
    bp.add(DriverCls, **driver_config)

    # Camera is owned by perception() and loaded only when needed.
    return bp


def driver_name(robot: str) -> str:
    """Resolve driver class name for wiring."""
    return _driver_module(robot).__name__
