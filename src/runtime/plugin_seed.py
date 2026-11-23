"""Generic registry plugin import seeding utilities.

Core owns the registry mechanics, not product plugin catalogs. Product packages
register their catalog via :func:`register_plugin_module_catalog` or pass it
directly into :func:`seed_plugin_modules`.
"""

from __future__ import annotations

import importlib
import logging
import sys
from collections.abc import Iterable, Mapping

from runtime.registry import restore_entries, snapshot

logger = logging.getLogger(__name__)


PluginModuleCatalog = Mapping[str, tuple[str, ...]]
_CatalogEntry = tuple[PluginModuleCatalog, tuple[str, ...]]

_REGISTERED_PLUGIN_CATALOGS: dict[str, _CatalogEntry] = {}


def register_plugin_module_catalog(
    name: str,
    plugin_modules: PluginModuleCatalog,
    *,
    default_groups: Iterable[str] = (),
    replace: bool = True,
) -> None:
    """Register a product/runtime plugin catalog with the core seed hook."""

    catalog_name = str(name or "").strip()
    if not catalog_name:
        raise ValueError("plugin catalog name must be non-empty")
    if not replace and catalog_name in _REGISTERED_PLUGIN_CATALOGS:
        raise ValueError(f"plugin catalog already registered: {catalog_name}")

    _REGISTERED_PLUGIN_CATALOGS[catalog_name] = (plugin_modules, tuple(default_groups))


def registered_plugin_catalog_names() -> tuple[str, ...]:
    """Return registered plugin catalog names."""

    return tuple(sorted(_REGISTERED_PLUGIN_CATALOGS))


def seed_registered_plugins(
    groups: Iterable[str] | None = None,
    *,
    catalog_names: Iterable[str] | None = None,
    reload_loaded: bool = False,
    strict: bool = False,
) -> dict[str, dict[str, list[str]]]:
    """Seed plugins from registered product/runtime catalogs."""

    selected = (
        tuple(catalog_names)
        if catalog_names is not None
        else tuple(_REGISTERED_PLUGIN_CATALOGS)
    )
    if not selected:
        return {"loaded": {}, "failed": {}}

    unknown = [name for name in selected if name not in _REGISTERED_PLUGIN_CATALOGS]
    if unknown:
        available = ", ".join(registered_plugin_catalog_names())
        raise ValueError(f"Unknown plugin catalog(s): {unknown}. Available: {available}")

    if len(selected) == 1:
        plugin_modules, default_groups = _REGISTERED_PLUGIN_CATALOGS[selected[0]]
    else:
        merged_modules: dict[str, tuple[str, ...]] = {}
        merged_defaults: list[str] = []
        for catalog_name in selected:
            catalog_modules, catalog_defaults = _REGISTERED_PLUGIN_CATALOGS[catalog_name]
            for group, modules in catalog_modules.items():
                merged_modules[group] = merged_modules.get(group, ()) + tuple(modules)
            merged_defaults.extend(g for g in catalog_defaults if g not in merged_defaults)
        plugin_modules, default_groups = merged_modules, tuple(merged_defaults)

    return seed_plugin_modules(
        plugin_modules,
        groups,
        default_groups=default_groups,
        reload_loaded=reload_loaded,
        strict=strict,
    )


def seed_plugin_modules(
    plugin_modules: PluginModuleCatalog,
    groups: Iterable[str] | None = None,
    *,
    default_groups: Iterable[str] = (),
    reload_loaded: bool = False,
    strict: bool = False,
) -> dict[str, dict[str, list[str]]]:
    """Import plugin modules so their ``@register`` decorators run.

    Returns ``{"loaded": {group: [module, ...]}, "failed": {group: ["mod: err"]}}``.
    """

    requested = tuple(groups) if groups is not None else tuple(default_groups)
    unknown = [group for group in requested if group not in plugin_modules]
    if unknown:
        available = ", ".join(sorted(plugin_modules))
        raise ValueError(f"Unknown plugin seed group(s): {unknown}. Available: {available}")

    preserved_entries = snapshot()
    report: dict[str, dict[str, list[str]]] = {"loaded": {}, "failed": {}}
    try:
        for group in requested:
            for module_name in plugin_modules[group]:
                try:
                    if reload_loaded and module_name in sys.modules:
                        importlib.reload(sys.modules[module_name])
                    else:
                        importlib.import_module(module_name)
                    report["loaded"].setdefault(group, []).append(module_name)
                except Exception as exc:
                    message = f"{module_name}: {exc.__class__.__name__}: {exc}"
                    report["failed"].setdefault(group, []).append(message)
                    if strict:
                        raise
                    logger.debug("Plugin seed failed for %s", module_name, exc_info=True)
    finally:
        restore_entries(preserved_entries)
    return report
