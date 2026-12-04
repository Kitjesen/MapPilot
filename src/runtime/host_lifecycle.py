"""Lifecycle and health management for an assembled in-process Host graph."""

from __future__ import annotations

import logging
import threading as _threading
import time as _time
from typing import Any

from .host_wiring import ConnectionKey, ConnectionMetadata
from .module import Module
from .transport.local import Transport

logger = logging.getLogger(__name__)


class SystemStartupError(RuntimeError):
    """Raised when a critical Module cannot complete startup."""


class SystemHandle:
    """Runtime handle for a single-process module system.

    Manages the full lifecycle: setup -> start -> [running] -> stop.
    """

    def __init__(
        self,
        modules: dict[str, Module],
        transport: Transport,
        connections: list[ConnectionKey],
        connection_metadata: ConnectionMetadata | None,
        startup_order: list[str],
        critical_modules: tuple[str, ...] = (),
    ) -> None:
        self._modules = modules
        self._transport = transport
        self._connections = connections
        self._connection_metadata = connection_metadata or {}
        self._startup_order = startup_order
        self._started = False
        self._failed_modules: dict[str, str] = {}
        self._critical_modules = tuple(critical_modules)
        self._critical_failures: dict[str, str] = {}
        self._startup_state = "built"
        self._transport_closed = False

    def start(
        self,
        *,
        startup_timeout_s: float = 30.0,
        readiness_poll_interval_s: float = 0.05,
    ) -> None:
        """Start the graph, failing closed when a critical Module is not ready."""
        if self._startup_state == "ready":
            logger.warning("SystemHandle.start() called but system is already ready")
            return
        if self._startup_state != "built":
            raise SystemStartupError(
                f"cannot start SystemHandle from {self._startup_state} state"
            )
        if startup_timeout_s < 0:
            raise ValueError("startup_timeout_s must be non-negative")
        if readiness_poll_interval_s <= 0:
            raise ValueError("readiness_poll_interval_s must be positive")

        self._startup_state = "starting"
        failed: dict[str, str] = {}
        touched: set[str] = set()

        def _module_failure(name: str, phase: str, detail: object) -> None:
            message = f"{phase}: {detail}"
            failed[name] = message
            logger.error("Module %s %s FAILED: %s", name, phase, detail)
            if name in self._critical_modules:
                self._failed_modules = dict(failed)
                self._critical_failures[name] = message
                self._rollback_startup(touched)
                self._started = False
                self._startup_state = "failed"
                raise SystemStartupError(
                    f"critical module {name!r} failed during {phase}: {detail}"
                )
            self._stop_modules([name], timeout_per_module=5.0)
            touched.discard(name)

        for name in self._startup_order:
            if name in failed:
                continue
            touched.add(name)
            try:
                self._modules[name].setup()
            except Exception as exc:
                logger.exception("Module %s setup() raised", name)
                _module_failure(name, "setup", exc)

        for name in self._startup_order:
            if name in failed:
                continue
            try:
                self._modules[name].start()
            except Exception as exc:
                logger.exception("Module %s start() raised", name)
                _module_failure(name, "start", exc)

        deadline = _time.monotonic() + startup_timeout_s
        while self._critical_modules:
            pending: dict[str, str] = {}
            for name in self._critical_modules:
                try:
                    reason = self._modules[name].startup_readiness()
                except Exception as exc:
                    logger.exception("Module %s startup_readiness() raised", name)
                    _module_failure(name, "startup_readiness", exc)
                    continue
                if reason:
                    pending[name] = str(reason)

            if not pending:
                break
            if _time.monotonic() >= deadline:
                for name, reason in pending.items():
                    message = f"startup_readiness: timeout ({reason})"
                    failed[name] = message
                    self._critical_failures[name] = message
                self._failed_modules = dict(failed)
                self._rollback_startup(touched)
                self._started = False
                self._startup_state = "failed"
                detail = ", ".join(
                    f"{name}={reason}" for name, reason in pending.items()
                )
                raise SystemStartupError(
                    f"critical module startup readiness timed out: {detail}"
                )
            remaining = max(0.0, deadline - _time.monotonic())
            _time.sleep(min(readiness_poll_interval_s, remaining))

        self._failed_modules = dict(failed)
        self._critical_failures = {}
        self._started = True
        self._startup_state = "ready"
        if failed:
            logger.warning(
                "System started with %d/%d optional modules failed: %s",
                len(failed),
                len(self._modules),
                list(failed),
            )
        logger.info(
            "System ready: %d modules (%d optional failures), %d connections",
            len(self._modules),
            len(failed),
            len(self._connections),
        )

    def _rollback_startup(self, touched: set[str]) -> None:
        names = [name for name in reversed(self._startup_order) if name in touched]
        self._stop_modules(names, timeout_per_module=5.0)
        self._close_transport()

    def _stop_modules(
        self,
        names: list[str],
        *,
        timeout_per_module: float,
    ) -> list[str]:
        hung_modules: list[str] = []
        for name in names:
            module = self._modules.get(name)
            if module is None:
                continue

            def _safe_stop(mod_ref: Module = module, mod_name: str = name) -> None:
                try:
                    mod_ref.stop()
                except Exception:
                    logger.exception("Error stopping module %s", mod_name)

            thread = _threading.Thread(
                target=_safe_stop,
                daemon=True,
                name=f"stop-{name}",
            )
            thread.start()
            thread.join(timeout=timeout_per_module)
            if thread.is_alive():
                hung_modules.append(name)
                logger.warning(
                    "Module %s did not stop within %.1fs - skipping",
                    name,
                    timeout_per_module,
                )
        return hung_modules

    def _close_transport(self) -> None:
        if self._transport_closed:
            return
        self._transport_closed = True
        close = getattr(self._transport, "close", None)
        if callable(close):
            try:
                close()
            except Exception:
                logger.exception("Error closing transport")

    def stop(self, timeout_per_module: float = 5.0) -> None:
        """Stop Modules in reverse topology and permanently close this handle."""
        if timeout_per_module <= 0:
            raise ValueError("timeout_per_module must be positive")
        if self._startup_state in {"stopped", "stopping", "failed"}:
            return
        if self._startup_state == "starting":
            raise SystemStartupError("cannot stop SystemHandle while startup is in progress")

        self._startup_state = "stopping"
        hung_modules = self._stop_modules(
            list(reversed(self._startup_order)),
            timeout_per_module=timeout_per_module,
        )
        self._close_transport()
        if hung_modules:
            logger.warning("Hung modules during shutdown: %s", hung_modules)
        self._modules.clear()
        self._connections.clear()
        self._connection_metadata.clear()
        self._started = False
        self._startup_state = "stopped"
        logger.info("System stopped")

    def get_module(self, name: str) -> Module:
        """Get a module instance by name. Raises KeyError if not found."""
        if name not in self._modules:
            raise KeyError(f"Unknown module: '{name}'")
        return self._modules[name]

    @property
    def modules(self) -> dict[str, Module]:
        """Return a snapshot of all modules keyed by name."""
        return dict(self._modules)

    @property
    def connections(self) -> list[tuple[str, str, str, str]]:
        """Return a snapshot of all wire connections."""
        return list(self._connections)

    @property
    def connection_metadata(self) -> ConnectionMetadata:
        """Return delivery metadata keyed by connection tuple."""
        return {key: dict(value) for key, value in self._connection_metadata.items()}

    @property
    def started(self) -> bool:
        """True if the system has been started."""
        return self._started

    @property
    def startup_state(self) -> str:
        """Return the current startup lifecycle state."""
        return self._startup_state

    @property
    def failed_modules(self) -> dict[str, str]:
        """Return all optional and critical startup failures."""
        return dict(self._failed_modules)

    @property
    def critical_failures(self) -> dict[str, str]:
        """Return failures that tripped the critical startup barrier."""
        return dict(self._critical_failures)

    @property
    def critical_modules(self) -> tuple[str, ...]:
        """Return Module aliases governed by the startup barrier."""
        return self._critical_modules

    def health(self) -> dict[str, Any]:
        """Return a health summary dict."""
        total_in = sum(p.msg_count for m in self._modules.values() for p in m.ports_in.values())
        total_out = sum(p.msg_count for m in self._modules.values() for p in m.ports_out.values())
        return {
            "started": self._started,
            "startup_state": self._startup_state,
            "critical_modules": list(self._critical_modules),
            "critical_failures": dict(self._critical_failures),
            "module_count": len(self._modules),
            "connection_count": len(self._connections),
            "startup_order": self._startup_order,
            "failed_modules": dict(self._failed_modules),
            "layer_violations": [],
            "total_messages_in": total_in,
            "total_messages_out": total_out,
            "modules": {n: m.port_summary() for n, m in self._modules.items()},
        }

    def comm_health(self) -> dict[str, Any]:
        """Aggregate communication health across all modules."""
        links = []
        warnings = []
        total_drops = 0
        total_errors = 0

        for src_mod, src_port, dst_mod, dst_port in self._connections:
            key = (src_mod, src_port, dst_mod, dst_port)
            src_m = self._modules.get(src_mod)
            dst_m = self._modules.get(dst_mod)
            if not src_m or not dst_m:
                continue
            out_p = src_m.ports_out.get(src_port)
            in_p = dst_m.ports_in.get(dst_port)
            if not out_p or not in_p:
                continue

            drops = in_p.drop_count
            errors = in_p.callback_errors + out_p.publish_errors
            total_drops += drops
            total_errors += errors

            meta = self._connection_metadata.get(
                key,
                {"delivery": "unknown", "transport": "unknown", "topic": None},
            )
            link = {
                "src": f"{src_mod}.{src_port}",
                "dst": f"{dst_mod}.{dst_port}",
                "delivery": meta.get("delivery", "unknown"),
                "transport": meta.get("transport", "unknown"),
                "topic": meta.get("topic"),
                "out_rate_hz": round(out_p.rate_hz, 1),
                "in_rate_hz": round(in_p.rate_hz, 1),
                "out_count": out_p.msg_count,
                "in_count": in_p.msg_count,
                "drops": drops,
                "errors": errors,
                "avg_cb_ms": round(in_p.avg_callback_ms, 2),
                "max_cb_ms": round(in_p.max_callback_ms, 2),
                "stale_ms": round(in_p.stale_ms, 1),
            }
            links.append(link)

            if in_p.stale_ms > 5000 and in_p.msg_count > 0:
                warnings.append(f"{link['src']}->{link['dst']}: stale {in_p.stale_ms:.0f}ms")
            if errors > 0:
                warnings.append(f"{link['src']}->{link['dst']}: {errors} errors")
            if in_p.max_callback_ms > 500:
                warnings.append(f"{link['src']}->{link['dst']}: slow callback {in_p.max_callback_ms:.0f}ms")

        return {
            "link_count": len(links),
            "total_drops": total_drops,
            "total_errors": total_errors,
            "warnings": warnings,
            "links": links,
        }

    def __repr__(self) -> str:
        status = "running" if self._started else "stopped"
        return f"SystemHandle({status}, modules={len(self._modules)}, connections={len(self._connections)})"
