from __future__ import annotations

import importlib
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import pytest

from drivers.real.camera_jpeg_relay import CameraJpegRelayModule


def test_camera_jpeg_relay_has_no_motion_control_surface() -> None:
    relay = CameraJpegRelayModule()

    assert set(relay.ports_in) == {"color_image", "scene_graph"}
    assert relay.ports_out == {}
    assert not hasattr(relay, "velocity_input")
    assert not hasattr(relay, "cmd_vel")
    assert not hasattr(relay, "teleop_active")
    assert not hasattr(relay, "force_release")


def test_camera_jpeg_relay_registers_only_as_gateway_media_provider() -> None:
    relay = CameraJpegRelayModule()
    gateway = SimpleNamespace(_camera_module=None)

    relay.on_system_modules({"GatewayModule": gateway})

    assert gateway._camera_module is relay
    assert not hasattr(gateway, "_teleop_module")


def test_camera_preview_reports_missing_encoder_at_setup(monkeypatch) -> None:
    original = importlib.import_module

    def unavailable(name: str):
        if name == "cv2":
            raise ModuleNotFoundError("No module named 'cv2'")
        return original(name)

    monkeypatch.setattr("drivers.real.camera_jpeg_relay.importlib.import_module", unavailable)
    with pytest.raises(RuntimeError, match="declared vision dependency"):
        CameraJpegRelayModule().setup()


def test_concurrent_viewers_preserve_counts_and_encoder_wake() -> None:
    relay = CameraJpegRelayModule()
    relay._latest_raw = object()
    connected = threading.Barrier(17)
    release = threading.Event()

    def viewer(index: int) -> None:
        connect = relay.on_client_connect if index % 2 else relay.on_camera_client_connect
        disconnect = relay.on_client_disconnect if index % 2 else relay.on_camera_client_disconnect
        connect()
        connected.wait(timeout=3)
        assert release.wait(timeout=3)
        disconnect()

    with ThreadPoolExecutor(max_workers=16) as pool:
        futures = [pool.submit(viewer, index) for index in range(16)]
        try:
            connected.wait(timeout=3)
            status = relay.health()
            assert (status["teleop_clients"], status["camera_clients"], status["stream_clients"]) == (8, 8, 16)
            assert relay._new_frame.is_set()
        finally:
            release.set()
        for future in futures:
            future.result(timeout=3)

    status = relay.health()
    assert (status["teleop_clients"], status["camera_clients"], status["stream_clients"]) == (0, 0, 0)
    relay.on_client_disconnect()
    relay.on_camera_client_disconnect()
    assert relay.health()["stream_clients"] == 0


def test_camera_images_wake_encoder_only_with_a_viewer() -> None:
    relay = CameraJpegRelayModule()
    relay._gateway = object()
    called = []
    image = SimpleNamespace(
        to_bgr=lambda: called.append(1) or SimpleNamespace(data=b"frame"),
        upright=True,
    )
    relay._on_image(image)
    assert not relay._new_frame.is_set()
    assert called == []
    relay.on_camera_client_connect()
    relay._new_frame.clear()
    relay._on_image(image)
    assert relay._new_frame.is_set()


def test_upright_nv12_skips_duplicate_relay_rotation() -> None:
    import numpy as np

    from runtime.msgs.sensor import Image, ImageFormat

    relay = CameraJpegRelayModule()
    relay._cam_rotate = 180
    nv12 = np.zeros((6, 4), dtype=np.uint8)
    nv12[0, 0] = 200
    image = Image(data=nv12, format=ImageFormat.NV12, upright=True)
    relay._latest_image = image
    data = relay.snapshot_jpeg()
    assert data is not None
    raw, apply_rot = relay._extract_bgr_for_encode()
    assert raw.shape == (4, 4, 3)
    assert apply_rot is False


def test_encode_loop_throttles_frames_to_stream_fps(monkeypatch) -> None:
    import time

    import numpy as np

    encodes: list[float] = []

    class FakeGateway:
        def push_jpeg(self, data: bytes) -> None:
            encodes.append(len(data))

    relay = CameraJpegRelayModule(stream_fps=10.0)
    relay.on_system_modules({"GatewayModule": FakeGateway()})
    relay.on_camera_client_connect()
    monkeypatch.setattr(relay, "_encode", lambda _raw, _cv2, *, apply_rotation=True: b"jpg")
    frame = np.zeros((4, 4, 3), dtype=np.uint8)

    relay.start()
    try:
        for _ in range(12):
            with relay._raw_lock:
                relay._latest_raw = frame
                relay._latest_image = None
            relay._new_frame.set()
            time.sleep(0.02)
    finally:
        relay.stop()

    assert 1 <= len(encodes) <= 4
