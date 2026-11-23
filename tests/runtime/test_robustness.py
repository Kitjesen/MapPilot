"""Tests for runtime.utils.robustness CUDA cache cleanup helper."""

from __future__ import annotations

import sys
from types import SimpleNamespace

from runtime.utils.robustness import _try_empty_cuda_cache


def test_try_empty_cuda_cache_skips_when_numpy_unsafe(monkeypatch) -> None:
    called = False

    def _empty_cache() -> None:
        nonlocal called
        called = True

    monkeypatch.setattr("runtime.msgs.numpy_compat.numpy_import_is_safe", lambda: False)
    monkeypatch.setitem(
        sys.modules,
        "torch",
        SimpleNamespace(cuda=SimpleNamespace(is_available=lambda: True, empty_cache=_empty_cache)),
    )

    _try_empty_cuda_cache()

    assert called is False


def test_try_empty_cuda_cache_clears_when_cuda_available(monkeypatch) -> None:
    called = False

    def _empty_cache() -> None:
        nonlocal called
        called = True

    monkeypatch.setattr("runtime.msgs.numpy_compat.numpy_import_is_safe", lambda: True)
    monkeypatch.setitem(
        sys.modules,
        "torch",
        SimpleNamespace(cuda=SimpleNamespace(is_available=lambda: True, empty_cache=_empty_cache)),
    )

    _try_empty_cuda_cache()

    assert called is True
