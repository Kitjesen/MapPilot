"""Zero-dependency loader for the compiled ``lingtu_vision_core`` PyO3 extension."""

from __future__ import annotations

import importlib
import importlib.machinery
import importlib.util
import os
import sys
from functools import lru_cache
from pathlib import Path
from types import ModuleType
from typing import TypeVar

_T = TypeVar("_T")
_MODULE_NAME = "lingtu_vision_core"


def is_vision_core_disabled() -> bool:
    """Return True when ``LINGTU_VISION_CORE_DISABLE`` forces pure-Python fallbacks."""
    raw = os.environ.get("LINGTU_VISION_CORE_DISABLE", "").strip().lower()
    return raw in ("1", "true", "yes", "on")


def _library_names() -> tuple[str, ...]:
    if sys.platform.startswith("win"):
        # Host, MuJoCo and FastVision can share a checkout with different CPython ABIs.
        return (
            *(_MODULE_NAME + suffix for suffix in importlib.machinery.EXTENSION_SUFFIXES),
            "lingtu_vision_core.dll",
        )
    if sys.platform == "darwin":
        return (
            "lingtu_vision_core.so",
            "liblingtu_vision_core.dylib",
            "lingtu_vision_core.dylib",
        )
    return ("lingtu_vision_core.so", "liblingtu_vision_core.so")


def _extension_candidates() -> list[Path]:
    env_path = os.environ.get("LINGTU_VISION_CORE_LIB", "").strip()
    candidates: list[Path] = [Path(env_path)] if env_path else []

    crate_dir = Path(__file__).resolve().parent
    repo_root = crate_dir.parents[3]
    roots = (
        repo_root / "lib",
        repo_root / "build" / "kernels",
        repo_root / "build" / "cargo-target" / "release",
        crate_dir / "target" / "release",
        crate_dir / "target" / "debug",
        repo_root / "target" / "release",
    )
    for root in roots:
        for name in _library_names():
            candidates.append(root / name)
    return candidates


def _load_extension_file(path: Path) -> ModuleType | None:
    try:
        loader = importlib.machinery.ExtensionFileLoader(_MODULE_NAME, str(path))
        spec = importlib.util.spec_from_file_location(_MODULE_NAME, str(path), loader=loader)
        if spec is None or spec.loader is None:
            return None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules.setdefault(_MODULE_NAME, module)
        return module
    except (ImportError, OSError):
        return None


@lru_cache(maxsize=1)
def _load_cached_module() -> ModuleType | None:
    for candidate in _extension_candidates():
        if candidate.is_file():
            loaded = _load_extension_file(candidate)
            if loaded is not None:
                return loaded
    try:
        return importlib.import_module(_MODULE_NAME)
    except ImportError:
        return None


def load_vision_core() -> ModuleType | None:
    """Return the native ``lingtu_vision_core`` module, or ``None`` if disabled or absent."""
    if is_vision_core_disabled():
        return None
    return _load_cached_module()


def vision_core_backend() -> str:
    """Return ``'rust'`` when ``lingtu_vision_core`` is active, else ``'python'``."""
    return "rust" if load_vision_core() is not None else "python"


def load_vision_fn(name: str, fallback: _T) -> _T:
    """Return the native PyO3 function ``name`` if available, otherwise ``fallback``."""
    mod = load_vision_core()
    if mod is None:
        return fallback
    fn = getattr(mod, name, None)
    return fn if fn is not None else fallback
