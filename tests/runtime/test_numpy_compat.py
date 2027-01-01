from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from runtime.msgs import numpy_compat

SRC_DIR = str(Path(__file__).resolve().parents[2] / "src")


def test_numpy_after_timeout():
    # Import order matters. The parent pytest process may have already cached NumPy.
    code = """
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

with patch.object(subprocess, "run", side_effect=subprocess.TimeoutExpired("numpy", 10)) as probe:
    from runtime.msgs import numpy_compat, sensor
    assert not probe.called
    numpy_compat.sys = SimpleNamespace(platform="win32", version_info=(3, 10), modules=sys.modules, executable=sys.executable)
    assert sensor.POINT_DTYPE is None
    assert not numpy_compat.numpy_import_is_safe()
    probe.assert_called_once()

import numpy
assert numpy_compat.numpy_import_is_safe()
assert numpy_compat.np.median([1, 2, 3]) == 2
frame = sensor.LivoxPointFrame([(1, 2, 3, 4, 5, 6, 7, 8)])
assert frame.points.dtype == sensor.POINT_DTYPE
assert frame.points.dtype.itemsize == 24 and frame.points["offset_time_ns"][0] == 5
"""
    env = os.environ.copy()
    env["PYTHONPATH"] = SRC_DIR + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    subprocess.run([sys.executable, "-c", code], check=True, env=env)


def test_lazy_numpy_caches_resolved_attributes(monkeypatch):
    marker = object()
    fake_numpy = SimpleNamespace(isfinite=marker)
    imports: list[str] = []

    monkeypatch.setattr(numpy_compat, "numpy_import_is_safe", lambda: True)

    def fake_import(name: str):
        imports.append(name)
        return fake_numpy

    monkeypatch.setattr(numpy_compat.importlib, "import_module", fake_import)
    lazy = numpy_compat.LazyNumpy()

    assert lazy.isfinite is marker
    assert lazy.isfinite is marker
    assert imports == ["numpy"]
