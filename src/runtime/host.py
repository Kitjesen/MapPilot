"""Declarative assembly for one LingTu Python application runtime.

HostBuilder is a runtime mechanism, not a product definition or native process
manager. It materializes one in-process Module graph from classes and wiring
rules.

Product declarations are compiled by :mod:`lingtu.assembly.compile_plan`
into a RunPlan; ProductControl and its internal SystemdRunner own their
lifecycle.

Typical usage::

    system = (
        HostBuilder()
        .add(PerceptionModule, camera_id=0)
        .add(PlannerModule)
        .auto_wire()
        .build()
    )
    system.start()
    system.stop()

autoconnect() merges multiple host_builders and enables auto_wire in one call::

    system = autoconnect(
        driver("stub"),
        slam("localizer"),
        perception("bpu"),
        navigation("astar"),
    ).build()
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from .host_lifecycle import SystemHandle, SystemStartupError
from .host_wiring import (
    ConnectionKey,
    ConnectionMetadata,
    _do_auto_wire,
    _do_wire,
    _find_cycle,
    _get_ns,
    _msg_types_compatible,
    _record_connection_metadata,
    _resolve_transport_cached,
    _topo_sort,
    _type_name,
)
from .module import Module
from .stream import In, Out
from .transport.local import LocalTransport, Transport
from .wiring import WireSpec as _WireSpec

logger = logging.getLogger(__name__)

if TYPE_CHECKING:
    from runtime.introspection.module_graph import ModuleGraph


@dataclass
class _ModuleEntry:
    """One module slot in a HostBuilder."""

    module_cls: type[Module]
    config: dict[str, Any]
    alias: str | None = None
    instance: Module | None = None  # pre-instantiated (e.g. NativeModule)

    @property
    def name(self) -> str:
        if self.alias:
            return self.alias
        if self.instance is not None:
            runtime_id = getattr(self.instance, "runtime_id", None)
            if runtime_id:
                return str(runtime_id)
            runtime_id = getattr(type(self.instance), "runtime_id", None)
            if runtime_id:
                return str(runtime_id)
            return type(self.instance).__name__
        runtime_id = getattr(self.module_cls, "runtime_id", None)
        if runtime_id:
            return str(runtime_id)
        return self.module_cls.__name__


class HostBuilder:
    """Build one application-owned Module graph.

    A HostBuilder does not install, launch, supervise, or stop native product
    services. Configuration methods return *self* to support method chaining.
    A HostBuilder should not be modified after :meth:`build` is called.
    """

    def __init__(self) -> None:
        self._entries: list[_ModuleEntry] = []
        self._wires: list[_WireSpec] = []
        self._auto_wired: bool = False
        self._route_name: str | None = None
        self._build_checks: list[Callable[[], None]] = []
        self._required_modules: list[str] = []

    @property
    def module_names(self) -> tuple[str, ...]:
        """Return declared Module aliases without instantiating the graph."""
        return tuple(entry.name for entry in self._entries)

    @property
    def required_module_names(self) -> tuple[str, ...]:
        """Return aliases that must participate in fail-closed startup."""
        return tuple(self._required_modules)

    def require_modules(self, *module_aliases: str) -> HostBuilder:
        """Declare Module aliases that are critical to product startup."""
        for alias in module_aliases:
            value = str(alias).strip()
            if not value:
                raise ValueError("required module alias must not be empty")
            if value not in self._required_modules:
                self._required_modules.append(value)
        return self

    def before_build(self, check: Callable[[], None]) -> HostBuilder:
        """Register a side-effecting startup check deferred until ``build()``."""
        if not callable(check):
            raise TypeError("HostBuilder before_build check must be callable")
        self._build_checks.append(check)
        return self

    def add(
        self,
        module_or_cls,
        alias: str | None = None,
        **config: Any,
    ) -> HostBuilder:
        """Register a Module class or a pre-instantiated Module."""
        if isinstance(module_or_cls, Module):
            entry = _ModuleEntry(
                module_cls=type(module_or_cls),
                config={},
                alias=alias,
                instance=module_or_cls,
            )
        else:
            entry = _ModuleEntry(module_cls=module_or_cls, config=config, alias=alias)

        existing = {e.name for e in self._entries}
        if entry.name in existing:
            raise ValueError(
                f"HostBuilder already contains '{entry.name}'. "
                "Use alias= to distinguish multiple instances of the same class."
            )
        self._entries.append(entry)
        return self

    def wire(
        self,
        out_module: str,
        out_port: str,
        in_module: str,
        in_port: str,
        delivery: Any = None,
        topic: str | None = None,
    ) -> HostBuilder:
        """Connect an Out port to an In port."""
        self._wires.append(
            _WireSpec(
                out_module,
                out_port,
                in_module,
                in_port,
                delivery=delivery,
                topic=topic,
            )
        )
        return self

    def route_contract(self, name: Any) -> HostBuilder:
        """Attach the external route contract for this HostBuilder."""
        value = str(getattr(name, "name", name)).strip()
        if not value:
            raise ValueError("route contract name must not be empty")
        self._route_name = value
        return self

    def auto_wire(self) -> HostBuilder:
        """Enable automatic port matching by (port_name, msg_type)."""
        self._auto_wired = True
        return self

    def export_graph(self, *, profile: str | None = None) -> ModuleGraph:
        """Return a serializable declaration graph without instantiating modules."""
        from runtime.introspection.module_graph import ModuleGraph

        return ModuleGraph.from_host_builder(self, profile=profile)

    def namespace(self, prefix: str) -> HostBuilder:
        """Prefix all module aliases and wire module names with ``prefix/``."""
        pfx = prefix.rstrip("/") + "/"
        for ent in self._entries:
            ent.alias = pfx + ent.name
        self._wires = [
            _WireSpec(
                pfx + w.out_module,
                w.out_port,
                pfx + w.in_module,
                w.in_port,
                delivery=w.delivery,
                topic=w.topic,
            )
            for w in self._wires
        ]
        self._required_modules = [pfx + name for name in self._required_modules]
        return self

    def merge(self, other: HostBuilder) -> HostBuilder:
        """Merge all modules and wires from another HostBuilder into this one."""
        existing = {e.name for e in self._entries}
        for entry in other._entries:
            if entry.name in existing:
                raise ValueError(f"Cannot merge: module '{entry.name}' exists in both host_builders.")
            self._entries.append(entry)
            existing.add(entry.name)
        self._wires.extend(other._wires)
        if other._auto_wired:
            self._auto_wired = True
        if other._route_name:
            if self._route_name and self._route_name != other._route_name:
                raise ValueError(
                    f"Cannot merge: route contract mismatch {self._route_name!r} != {other._route_name!r}"
                )
            self._route_name = other._route_name
        self._build_checks.extend(other._build_checks)
        for name in other._required_modules:
            if name not in self._required_modules:
                self._required_modules.append(name)
        return self

    def build(
        self,
        transport: Transport | None = None,
    ) -> SystemHandle:
        """Instantiate the Module graph and return its application handle."""
        missing_required = [name for name in self._required_modules if name not in self.module_names]
        if missing_required:
            raise ValueError(f"HostBuilder required modules are missing: {missing_required}")

        for check in self._build_checks:
            check()

        if transport is None:
            transport = LocalTransport()

        instances: dict[str, Module] = {}
        for entry in self._entries:
            inst = entry.instance if entry.instance is not None else entry.module_cls(**entry.config)
            instances[entry.name] = inst

        self._check_soft_depends(instances)

        out_ports: dict[str, dict[str, Out]] = {n: m.ports_out for n, m in instances.items()}
        in_ports: dict[str, dict[str, In]] = {n: m.ports_in for n, m in instances.items()}

        wired_in: set[tuple[str, str]] = set()
        connections: list[ConnectionKey] = []
        connection_metadata: ConnectionMetadata = {}
        transport_cache: dict[tuple[str, str], Transport] = {}
        for spec in self._wires:
            _do_wire(
                spec,
                instances,
                out_ports,
                in_ports,
                wired_in,
                connections,
                connection_metadata,
                transport_cache,
            )

        if self._auto_wired:
            _do_auto_wire(
                instances,
                out_ports,
                in_ports,
                wired_in,
                connections,
                connection_metadata,
            )

        for mod_name, mod in instances.items():
            for port_name, port in mod.ports_out.items():
                if port._transport is None:
                    port._bind_transport(transport, f"/{mod_name}/{port_name}")

        startup_order = _topo_sort(instances, connections)

        for mod in instances.values():
            mod.on_system_modules(dict(instances))

        handle = SystemHandle(
            modules=instances,
            transport=transport,
            connections=connections,
            connection_metadata=connection_metadata,
            startup_order=startup_order,
            critical_modules=tuple(self._required_modules),
        )
        for mod in instances.values():
            setter = getattr(mod, "set_system_handle", None)
            if callable(setter):
                setter(handle)

        return handle

    def _check_soft_depends(self, instances: dict[str, Module | type[Module]]) -> None:
        """Warn about missing soft dependencies declared by modules."""
        registered_names = set(instances.keys())
        for mod in instances.values():
            mod_cls = mod if isinstance(mod, type) else type(mod)
            soft_deps = getattr(mod_cls, "SOFT_DEPENDS", [])
            for dep in soft_deps:
                if dep not in registered_names:
                    logger.warning(
                        "[HostBuilder] %s declares SOFT_DEPENDS on '%s' which is not registered. "
                        "Related features will be degraded.",
                        mod_cls.__name__,
                        dep,
                    )

    def __repr__(self) -> str:
        modules = ", ".join(e.name for e in self._entries)
        return f"HostBuilder(modules=[{modules}], wires={len(self._wires)}, auto_wire={self._auto_wired})"


def autoconnect(*host_builders: HostBuilder) -> HostBuilder:
    """Merge multiple HostBuilders and enable auto_wire."""
    result = HostBuilder()
    for bp in host_builders:
        result.merge(bp)
    result.auto_wire()
    return result


__all__ = [
    "ConnectionKey",
    "ConnectionMetadata",
    "HostBuilder",
    "SystemHandle",
    "SystemStartupError",
    "_do_auto_wire",
    "_do_wire",
    "_find_cycle",
    "_get_ns",
    "_msg_types_compatible",
    "_record_connection_metadata",
    "_resolve_transport_cached",
    "_topo_sort",
    "_type_name",
    "autoconnect",
]
