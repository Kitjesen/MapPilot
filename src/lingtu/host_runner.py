"""Shared stop-signal and SystemHandle run loop for real and simulation Host entry points."""

from __future__ import annotations

import logging
import signal
import sys
import threading
from collections.abc import Callable
from typing import Any

from lingtu.run_plan import RunPlan

logger = logging.getLogger(__name__)


def install_stop_signals(
    stop_event: threading.Event,
    *,
    include_sigbreak: bool = False,
    signal_module: Any = signal,
) -> None:
    """Register SIGINT/SIGTERM (and optional SIGBREAK on Windows) to set *stop_event*."""
    def _request_stop(_signum: int, _frame: object) -> None:
        stop_event.set()

    signals = [signal_module.SIGINT, signal_module.SIGTERM]
    if include_sigbreak and hasattr(signal_module, "SIGBREAK"):
        signals.append(signal_module.SIGBREAK)
    for signum in signals:
        signal_module.signal(signum, _request_stop)


def run_host_plan(
    plan: RunPlan,
    *,
    stop_event: threading.Event | None = None,
    before_start: Callable[[Any], None] | None = None,
    run_body: Callable[[Any, threading.Event], int] | None = None,
    on_cleanup: Callable[[], None] | None = None,
) -> int:
    """Build, start, run until stopped, and tear down a Host RunPlan cleanly."""
    event = stop_event if stop_event is not None else threading.Event()
    system: Any | None = None
    try:
        system = plan.build()
        if before_start is not None:
            before_start(system)
        system.start()
        if run_body is not None:
            return int(run_body(system, event))
        while not event.wait(0.1):
            pass
        return 0
    finally:
        failed = sys.exc_info()[0] is not None
        try:
            if system is not None:
                try:
                    system.stop()
                except Exception:
                    if not failed:
                        raise
                    logger.exception("Failed to stop Host after an earlier failure")
        finally:
            if on_cleanup is not None:
                on_cleanup()
