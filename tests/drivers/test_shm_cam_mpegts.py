from __future__ import annotations

import importlib.util
from pathlib import Path

from runtime.transport.camera_shm import FrameSnapshot, StreamKind

_SCRIPT_PATH = Path(__file__).resolve().parents[2] / "scripts" / "deploy" / "thunder" / "shm_cam_mpegts.py"
_SPEC = importlib.util.spec_from_file_location("shm_cam_mpegts", _SCRIPT_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_MODULE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MODULE)


def test_shm_cam_mpegts_maps_pixel_formats_and_strips_stride_padding() -> None:
    assert _MODULE._pix_fmt_for_encoding("rgb8") == "rgb24"
    assert _MODULE._pix_fmt_for_encoding("bgr8") == "bgr24"

    frame = FrameSnapshot(
        schema_version=1,
        sequence=1,
        timestamp_ns=1_000_000_000,
        stream_kind=StreamKind.COLOR,
        width=2,
        height=2,
        stride=8,
        encoding="rgb8",
        frame_id="camera_link",
        payload=bytes([
            1, 2, 3, 4, 5, 6, 99, 99,
            7, 8, 9, 10, 11, 12, 88, 88,
        ]),
    )
    assert _MODULE._packed_rgb_bytes(frame) == bytes(range(1, 13))
    assert b"\r\n" not in _SCRIPT_PATH.read_bytes()
