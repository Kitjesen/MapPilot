"""Topology resolution and port wiring helpers for HostBuilder."""

from __future__ import annotations

import logging
from collections import defaultdict
from typing import Any, is_typeddict

from .stream import In, Out
from .transport.local import Transport
from .wiring import (
    WireSpec as _WireSpec,
    default_wire_topic,
    explicit_wire_topic,
    resolve_wire_delivery,
    wire_delivery_cache_key,
    wire_delivery_name,
)

logger = logging.getLogger(__name__)

ConnectionKey = tuple[str, str, str, str]
ConnectionMetadata = dict[ConnectionKey, dict[str, Any]]


def _resolve_transport_cached(
    spec: Any,
    cache: dict[tuple[str, str], Transport] | None,
) -> Transport | None:
    """Resolve a transport spec, reusing one backend per build/spec."""
    if spec is None:
        return None
    if cache is None:
        return resolve_wire_delivery(spec)
    key = wire_delivery_cache_key(spec)
    transport = cache.get(key)
    if transport is None:
        transport = resolve_wire_delivery(spec)
        if transport is not None:
            cache[key] = transport
    return transport


def _record_connection_metadata(
    metadata: ConnectionMetadata | None,
    key: ConnectionKey,
    *,
    delivery: str,
    transport: str,
    topic: str | None,
) -> None:
    if metadata is None:
        return
    metadata[key] = {
        "delivery": delivery,
        "transport": transport,
        "topic": topic,
    }


def _type_name(msg_type: Any) -> str:
    return getattr(msg_type, "__name__", str(msg_type))


def _msg_types_compatible(out_type: Any, in_type: Any) -> bool:
    if out_type is Any or in_type is Any or out_type == in_type:
        return True
    return (is_typeddict(out_type) and in_type is dict) or (out_type is dict and is_typeddict(in_type))


def _do_wire(
    spec: _WireSpec,
    instances: dict[str, Any],
    out_ports: dict[str, dict[str, Out]],
    in_ports: dict[str, dict[str, In]],
    wired_in: set[tuple[str, str]],
    connections: list[ConnectionKey],
    connection_metadata: ConnectionMetadata | None = None,
    transport_cache: dict[tuple[str, str], Transport] | None = None,
) -> None:
    """Apply one explicit wire specification."""
    if spec.out_module not in instances:
        raise ValueError(f"wire(): unknown output module '{spec.out_module}'")
    if spec.in_module not in instances:
        raise ValueError(f"wire(): unknown input module '{spec.in_module}'")

    out = out_ports.get(spec.out_module, {}).get(spec.out_port)
    inp = in_ports.get(spec.in_module, {}).get(spec.in_port)

    if out is None:
        raise ValueError(f"wire(): '{spec.out_module}' has no Out port '{spec.out_port}'")
    if inp is None:
        raise ValueError(f"wire(): '{spec.in_module}' has no In port '{spec.in_port}'")

    if not _msg_types_compatible(out.msg_type, inp.msg_type):
        raise TypeError(
            f"wire(): type mismatch "
            f"{spec.out_module}.{spec.out_port} ({_type_name(out.msg_type)}) ->"
            f"{spec.in_module}.{spec.in_port} ({_type_name(inp.msg_type)})"
        )

    key = (spec.out_module, spec.out_port, spec.in_module, spec.in_port)
    explicit_topic = explicit_wire_topic(spec)
    transport = _resolve_transport_cached(spec.delivery_spec, transport_cache)
    if transport is None:
        out._add_callback(inp._deliver)
        mode = "callback"
        _record_connection_metadata(
            connection_metadata,
            key,
            delivery="callback",
            transport="callback",
            topic=explicit_topic,
        )
    else:
        topic = explicit_topic or default_wire_topic(spec)
        out._bind_transport(transport, topic)
        transport.subscribe(topic, inp._deliver)
        transport_name = wire_delivery_name(transport)
        mode = f"transport({transport_name})"
        _record_connection_metadata(
            connection_metadata,
            key,
            delivery="transport",
            transport=transport_name,
            topic=topic,
        )

    wired_in.add((spec.in_module, spec.in_port))
    connections.append(key)
    logger.debug(
        "Wired %s.%s ->%s.%s [%s, %s]",
        spec.out_module,
        spec.out_port,
        spec.in_module,
        spec.in_port,
        _type_name(out.msg_type),
        mode,
    )


def _get_ns(mod_name: str) -> str:
    """Extract the leading namespace from a ``/``-separated module name."""
    idx = mod_name.find("/")
    return mod_name[:idx] if idx > 0 else ""


def _do_auto_wire(
    instances: dict[str, Any],
    out_ports: dict[str, dict[str, Out]],
    in_ports: dict[str, dict[str, In]],
    wired_in: set[tuple[str, str]],
    connections: list[ConnectionKey],
    connection_metadata: ConnectionMetadata | None = None,
) -> None:
    """Auto-match Out->In by (port_name, msg_type), preferring same-namespace candidates."""
    out_index: dict[str, list[tuple[str, Out]]] = defaultdict(list)
    for mod_name, ports in out_ports.items():
        for port_name, port in ports.items():
            out_index[port_name].append((mod_name, port))

    for in_mod, ports in in_ports.items():
        for in_port_name, in_port in ports.items():
            if (in_mod, in_port_name) in wired_in:
                continue

            candidates = [
                (mn, op)
                for mn, op in out_index.get(in_port_name, [])
                if mn != in_mod and _msg_types_compatible(op.msg_type, in_port.msg_type)
            ]
            exact_candidates = [(mn, op) for mn, op in candidates if op.msg_type == in_port.msg_type]
            if exact_candidates:
                candidates = exact_candidates

            in_ns = _get_ns(in_mod)
            if in_ns:
                same_ns = [(mn, op) for mn, op in candidates if _get_ns(mn) == in_ns]
                if same_ns:
                    candidates = same_ns

            if len(candidates) == 1:
                out_mod, out_port = candidates[0]
                out_port._add_callback(in_port._deliver)
                wired_in.add((in_mod, in_port_name))
                key = (out_mod, in_port_name, in_mod, in_port_name)
                connections.append(key)
                _record_connection_metadata(
                    connection_metadata,
                    key,
                    delivery="callback",
                    transport="callback",
                    topic=None,
                )
                logger.debug(
                    "Auto-wired %s.%s ->%s.%s [%s]",
                    out_mod,
                    in_port_name,
                    in_mod,
                    in_port_name,
                    _type_name(in_port.msg_type),
                )
            elif len(candidates) > 1:
                logger.warning(
                    "Auto-wire ambiguity for %s.%s [%s]: %d candidates -add an explicit wire() to resolve",
                    in_mod,
                    in_port_name,
                    _type_name(in_port.msg_type),
                    len(candidates),
                )


def _find_cycle(adj: dict[str, list[str]], nodes: list[str]) -> list[str]:
    """DFS-based cycle finder. Returns one cycle path, or empty list if none found."""
    visited: set[str] = set()
    stack: list[str] = []
    stack_set: set[str] = set()

    def dfs(node: str) -> list[str]:
        visited.add(node)
        stack.append(node)
        stack_set.add(node)
        for neighbor in adj.get(node, []):
            if neighbor not in visited:
                cycle = dfs(neighbor)
                if cycle:
                    return cycle
            elif neighbor in stack_set:
                idx = stack.index(neighbor)
                return stack[idx:]
        stack.pop()
        stack_set.discard(node)
        return []

    for n in nodes:
        if n not in visited:
            cycle = dfs(n)
            if cycle:
                return cycle
    return []


def _topo_sort(
    instances: dict[str, Any],
    connections: list[tuple[str, str, str, str]],
) -> list[str]:
    """Kahn's topological sort; falls back to layer order on cycles."""
    in_degree: dict[str, int] = {n: 0 for n in instances}
    adj: dict[str, list[str]] = defaultdict(list)
    for out_mod, _, in_mod, _ in connections:
        if out_mod != in_mod:
            adj[out_mod].append(in_mod)
            in_degree[in_mod] = in_degree.get(in_mod, 0) + 1

    result: list[str] = []
    ready = sorted(
        (n for n, d in in_degree.items() if d == 0),
        key=lambda n: instances[n].layer or 0,
    )

    while ready:
        node = ready.pop(0)
        result.append(node)
        newly_ready = []
        for neighbor in adj.get(node, []):
            in_degree[neighbor] -= 1
            if in_degree[neighbor] == 0:
                newly_ready.append(neighbor)
        newly_ready.sort(key=lambda n: instances[n].layer or 0)
        ready = sorted(ready + newly_ready, key=lambda n: instances[n].layer or 0)

    if len(result) < len(instances):
        remaining = [n for n in instances if n not in set(result)]
        cycle = _find_cycle(adj, remaining)
        cycle_str = " ->".join([*cycle, cycle[0]]) if cycle else str(remaining)
        logger.warning(
            "Wire cycle detected -startup order may be imprecise for: %s. "
            "Cycle: %s. Falling back to layer-sorted order. "
            "This is expected for control loops (e.g. odometry ->/ cmd_vel ->.",
            remaining,
            cycle_str,
        )
        remaining.sort(key=lambda n: instances[n].layer or 0, reverse=True)
        result.extend(remaining)

    return result
