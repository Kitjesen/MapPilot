from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from drivers.sim.camera.impl.mujoco.camera import sample_from_camera
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import ImageFormat

_REPO_ROOT = Path(__file__).resolve().parents[2]


def _camera_data():
    return SimpleNamespace(
        rgb=np.zeros((4, 6, 3), dtype=np.uint8),
        depth=np.ones((4, 6), dtype=np.float32),
        intrinsics=(10.0, 11.0, 3.0, 2.0),
        timestamp=123.0,
    )


def test_mujoco_camera_source_returns_canonical_sample() -> None:
    sample = sample_from_camera(_camera_data())

    assert sample.color is not None
    assert sample.color.format is ImageFormat.RGB
    assert sample.depth is not None
    assert sample.depth.format is ImageFormat.DEPTH_F32
    assert sample.intrinsics is not None
    assert sample.intrinsics.width == 6
    assert sample.intrinsics.height == 4


# Retired in-process MujocoCameraModule stays removed; formal sim uses SHM DdsCameraModule.
def test_legacy_sim_camera_module_removed() -> None:
    sim_camera = _REPO_ROOT / "src" / "drivers" / "sim" / "camera"
    assert not (sim_camera / "module.py").exists()
    assert not (sim_camera / "__init__.py").exists()
    assert (sim_camera / "impl" / "mujoco" / "camera.py").is_file()
