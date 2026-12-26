from __future__ import annotations

import ast
import platform
import subprocess
from pathlib import Path

import localization.slam_control as slam_control
from localization.adapters.relocalization import NativeSlamRelocalizationService

ROOT = Path(__file__).resolve().parents[2]


def _function_defs(tree: ast.AST, name: str) -> list[ast.FunctionDef | ast.AsyncFunctionDef]:
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == name
    ]


def _contains_subprocess_call(tree: ast.AST) -> bool:
    return any(
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr in {"run", "Popen", "check_output"}
        and isinstance(node.func.value, ast.Name)
        and node.func.value.id == "subprocess"
        for node in ast.walk(tree)
    )


def test_gateway_relocalization_routes_do_not_spawn_processes() -> None:
    tree = ast.parse(
        (ROOT / "src" / "gateway" / "routes" / "operations.py").read_text(encoding="utf-8-sig"),
        filename="operations.py",
    )

    matches = _function_defs(tree, "relocalize")
    assert len(matches) == 1
    assert not _contains_subprocess_call(tree)


def test_removed_ros_relocalization_shell_does_not_return() -> None:
    assert not (ROOT / "src" / "localization" / "relocalization.py").exists()
    assert not (ROOT / "src" / "localization" / "adapters" / "ros2" / "slam_bridge.py").exists()


def _capture_native_call(monkeypatch, result: str):
    calls = []

    def fake_run(args, **kwargs):
        calls.append((args, kwargs))
        return subprocess.CompletedProcess(args, 0, stdout=result, stderr="")

    monkeypatch.delenv("LINGTU_NAV_CLIENT_LIB", raising=False)
    monkeypatch.setattr(
        "localization.adapters.relocalization.subprocess.run",
        fake_run,
    )
    return calls


def test_slam_control_discovery_selects_native_windows_binary(monkeypatch, tmp_path) -> None:
    module_path = tmp_path / "src" / "localization" / "slam_control.py"
    module_path.parent.mkdir(parents=True)
    linux_binary = tmp_path / "build" / "slam_core" / "slamctl"
    windows_binary = tmp_path / "build" / "slam-core-windows-x64" / "stage" / "bin" / "slamctl.exe"
    linux_binary.parent.mkdir(parents=True)
    windows_binary.parent.mkdir(parents=True)
    linux_binary.write_bytes(b"ELF")
    windows_binary.write_bytes(b"MZ")
    monkeypatch.delenv("LINGTU_SLAM_CONTROL", raising=False)
    monkeypatch.setattr(slam_control, "__file__", str(module_path))
    monkeypatch.setattr(platform, "system", lambda: "Windows")
    monkeypatch.setattr(slam_control.shutil, "which", lambda _name: None)

    assert Path(slam_control.slam_control_binary()) == windows_binary


def test_native_seeded_relocalization_uses_control_binary(monkeypatch, tmp_path) -> None:
    binary = str(tmp_path / "slamctl")
    monkeypatch.setenv("LINGTU_SLAM_CONTROL", binary)
    monkeypatch.setenv("LINGTU_DDS_DOMAIN_ID", "7")
    calls = _capture_native_call(
        monkeypatch,
        '{"success":true,"message":"relocalized","relocalization_quality":0.123}\n',
    )

    result = NativeSlamRelocalizationService().relocalize_saved_map("factory", 1.0, 2.0, 0.3, z=0.45, timeout_s=12.0)

    assert result.success is True
    assert result.quality == 0.123
    args, kwargs = calls[0]
    assert args == [
        binary,
        "relocalize",
        "--x",
        "1",
        "--y",
        "2",
        "--z",
        "0.45",
        "--yaw",
        "0.3",
        "--domain-id",
        "7",
        "--timeout-s",
        "12",
    ]
    assert kwargs["timeout"] == 17.0
    assert kwargs["check"] is False


def test_native_global_relocalization_uses_control_binary(monkeypatch, tmp_path) -> None:
    binary = str(tmp_path / "slamctl")
    monkeypatch.setenv("LINGTU_SLAM_CONTROL", binary)
    monkeypatch.setenv("LINGTU_DDS_DOMAIN_ID", "7")
    calls = _capture_native_call(
        monkeypatch,
        '{"success":true,"message":"relocalized",'
        '"last_relocalization_message":"native_global_relocalized","quality":0.05}\n',
    )

    result = NativeSlamRelocalizationService().trigger_global_relocalize(timeout_s=9.0)

    assert result.success is True
    assert result.message == "native_global_relocalized"
    assert result.quality == 0.05
    args, kwargs = calls[0]
    assert args == [
        binary,
        "global-relocalize",
        "--domain-id",
        "7",
        "--timeout-s",
        "9",
    ]
    assert kwargs["timeout"] == 14.0


def test_native_global_status_uses_typed_control_binary(monkeypatch, tmp_path) -> None:
    binary = str(tmp_path / "slamctl")
    monkeypatch.setenv("LINGTU_SLAM_CONTROL", binary)
    monkeypatch.setenv("LINGTU_DDS_DOMAIN_ID", "7")
    calls = _capture_native_call(
        monkeypatch,
        '{"success":true,"message":"status","relocalization_quality":0.91,"relocalization_state":"TRACKING"}\n',
    )

    result = NativeSlamRelocalizationService().query_global_relocalize_status(timeout_s=4.0)

    assert result.success is True
    assert result.quality == 0.91
    args, kwargs = calls[0]
    assert args == [
        binary,
        "status",
        "--domain-id",
        "7",
        "--timeout-s",
        "4",
    ]
    assert kwargs["timeout"] == 9.0


def test_dds_deadline_reports_unknown_outcome_not_algorithm_rejection(monkeypatch, tmp_path):
    monkeypatch.delenv("LINGTU_NAV_CLIENT_LIB", raising=False)
    monkeypatch.setenv("LINGTU_SLAM_CONTROL", str(tmp_path / "slamctl"))
    monkeypatch.setattr(
        "localization.adapters.relocalization.subprocess.run",
        lambda args, **kwargs: subprocess.CompletedProcess(args, 4, "", "timeout waiting for SLAM relocalization response"),
    )
    result = NativeSlamRelocalizationService().trigger_global_relocalize()
    assert not result.success
    assert result.timed_out
    assert "结果尚未确认" in result.message


def test_native_track_against_map_uses_current_tracking_state(monkeypatch, tmp_path) -> None:
    binary = str(tmp_path / "slamctl")
    monkeypatch.setenv("LINGTU_SLAM_CONTROL", binary)
    monkeypatch.setenv("LINGTU_DDS_DOMAIN_ID", "7")
    calls = _capture_native_call(
        monkeypatch,
        '{"success":true,"message":"track_against_map_started","track_against_map_enabled":true}\n',
    )

    result = NativeSlamRelocalizationService().track_against_map(timeout_s=6.0)

    assert result.success is True
    assert result.message == "track_against_map_started"
    args, kwargs = calls[0]
    assert args == [
        binary,
        "track-against-map",
        "--domain-id",
        "7",
        "--timeout-s",
        "6",
    ]
    assert kwargs["timeout"] == 11.0


# Native nav_client handles all four relocalization commands with zero subprocesses.
def test_native_client_dispatch(monkeypatch) -> None:
    calls: list[tuple[str, tuple[float, ...] | None, int]] = []

    class FakeClient:
        def slam_command(
            self,
            action: str,
            *,
            map_path: str = "",
            initial_pose: tuple[float, ...] | None = None,
            timeout_ms: int = 20000,
            request_id: str = "",
        ) -> dict[str, object]:
            calls.append((action, initial_pose, timeout_ms))
            return {
                "success": True,
                "map_loaded": True,
                "action": action,
                "message": f"ok:{action}",
                "quality": 0.85,
            }

    def forbid_subprocess(*_args, **_kwargs):
        raise AssertionError("subprocess.run must not be invoked when nav_client is available")

    monkeypatch.setenv("LINGTU_SLAM_CONTROL", "/should/not/run/slamctl")
    monkeypatch.setattr("localization.adapters.relocalization.subprocess.run", forbid_subprocess)
    service = NativeSlamRelocalizationService(nav_client=FakeClient())

    assert service.available() is True
    seeded = service.relocalize_saved_map("factory", 1.0, 2.0, 0.3, z=0.45, timeout_s=12.0)
    global_res = service.trigger_global_relocalize(timeout_s=9.0)
    status_res = service.query_global_relocalize_status(timeout_s=4.0)
    track_res = service.track_against_map(timeout_s=6.0)

    assert seeded.success and seeded.quality == 0.85 and seeded.message == "ok:relocalize"
    assert global_res.success and global_res.message == "ok:global_relocalize"
    assert status_res.success and status_res.message == "ok:query_status"
    assert track_res.success and track_res.message == "ok:track_against_map"
    assert calls == [
        ("relocalize", (1.0, 2.0, 0.45, 0.3), 12000),
        ("global_relocalize", None, 9000),
        ("query_status", None, 4000),
        ("track_against_map", None, 6000),
    ]


# Native client timeout error maps to timed_out=True without marking algorithm failure.
def test_native_client_timeout(monkeypatch) -> None:
    from nav.adapters.native.abi import NativeCommandClientError

    class TimeoutClient:
        def slam_command(self, *_args, **_kwargs):
            raise NativeCommandClientError("slam command timed out (request_id=slam-1)")

    monkeypatch.setattr(
        "localization.adapters.relocalization._native_slam_client",
        lambda _client=None: TimeoutClient(),
    )
    result = NativeSlamRelocalizationService().trigger_global_relocalize(timeout_s=5.0)

    assert result.success is False
    assert result.timed_out is True
    assert "结果尚未确认" in result.message


# Without nav_client or explicit LINGTU_SLAM_CONTROL, availability stays False without PATH scan.
def test_no_implicit_slamctl_fallback(monkeypatch) -> None:
    monkeypatch.delenv("LINGTU_NAV_CLIENT_LIB", raising=False)
    monkeypatch.delenv("LINGTU_SLAM_CONTROL", raising=False)
    monkeypatch.setattr(
        "localization.slam_control.slam_control_binary",
        lambda: "/usr/bin/slamctl",
    )

    service = NativeSlamRelocalizationService()
    assert service.available() is False
    result = service.trigger_global_relocalize()
    assert result.success is False
    assert "LINGTU_NAV_CLIENT_LIB" in result.message


# NativeSlamRelocalizationService dispatches through NativeCommandSession's C ABI symbol.
def test_native_abi_dispatch(monkeypatch) -> None:
    import ctypes
    from types import SimpleNamespace

    from nav.adapters.native.abi import (
        NATIVE_COMMAND_ABI_VERSION,
        NativeCommandSession,
        _NativeSlamCommandResponse,
    )

    recorded: list[tuple[bytes, int, float, float, float, float, int]] = []

    def abi_version() -> int:
        return NATIVE_COMMAND_ABI_VERSION

    def create(_domain_id: int) -> int:
        return 101

    def destroy(_handle: int) -> None:
        return None

    def last_error(_handle: int) -> bytes:
        return b""

    def slam_command(
        _handle: int,
        action: bytes,
        _map_path: bytes,
        has_pose: int,
        x: float,
        y: float,
        z: float,
        yaw: float,
        timeout_ms: int,
        _request_id: bytes,
        response_ptr: object,
    ) -> int:
        recorded.append((action, has_pose, x, y, z, yaw, timeout_ms))
        resp = ctypes.cast(response_ptr, ctypes.POINTER(_NativeSlamCommandResponse)).contents
        resp.success = 1
        resp.map_loaded = 1
        resp.action = action
        resp.message = b"aligned"
        resp.quality = 0.92
        return 0

    fake_library = SimpleNamespace(
        lingtu_nav_client_abi_version=abi_version,
        lingtu_nav_client_create=create,
        lingtu_nav_client_destroy=destroy,
        lingtu_nav_client_last_error=last_error,
        lingtu_nav_client_slam_command=slam_command,
    )
    session = NativeCommandSession("fake_nav_client.so", library=fake_library)
    try:
        monkeypatch.setattr(
            "localization.adapters.relocalization._native_slam_client",
            lambda _client=None: session,
        )
        result = NativeSlamRelocalizationService().relocalize_saved_map(
            "factory", 1.5, -2.0, 0.75, z=0.25, timeout_s=8.0
        )
    finally:
        session.close()

    assert result.success is True
    assert result.message == "aligned"
    assert result.quality == 0.92
    assert recorded == [(b"relocalize", 1, 1.5, -2.0, 0.25, 0.75, 8000)]


# Transient seeded-ICP rejection must not abort hold-release watcher before BBS3D fallback finishes.
def test_reloc_watch_survives_seed_reject(tmp_path, monkeypatch) -> None:
    import json
    import time

    import lingtu.mode_controller as mc

    monkeypatch.setattr(mc, "_RELOC_HOLD_TIMEOUT_S", 2.0)
    monkeypatch.setattr(mc, "_RELOC_POLL_INTERVAL_S", 0.02)
    monkeypatch.setattr(mc, "_RELOC_SETTLE_DELAY_S", 0.02)

    slam_status = tmp_path / "slam_status.json"
    nav_status = tmp_path / "nav_status.json"
    slam_status.write_text(
        json.dumps({"mode": "odometry", "map_loaded": False, "relocalization_state": "idle"}),
        encoding="utf-8",
    )
    resumed: list[str] = []

    class _NavStub:
        def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
            nav_status.write_text(
                json.dumps({
                    "stamp_s": time.time(),
                    "motion_stop_evidence": {"request_id": request_id, "state": "CONFIRMED"},
                }),
                encoding="utf-8",
            )
            return True

        def slam_command(self, action: str, **_kwargs):
            return {"success": True, "action": action, "message": "ok"}

        def configure_mode(self, **_kwargs):
            return {"accepted": True, "reason": "ok"}

        def resume_autonomy_with_receipt(self, reason: str = "resume"):
            resumed.append(reason)
            return {"accepted": True, "reason": "ok"}

    def _map_activator(op: str, operand: str | None, _timeout: float):
        map_id = operand or ""
        ident = {
            "present": bool(map_id),
            "map_id": map_id,
            "content_epoch": 1,
            "frame_id": "map",
            "artifacts": [
                {"type": "POINTCLOUD", "uri": f"file://{tmp_path.as_posix()}/{map_id}/map.pcd"}
            ] if map_id else [],
        }
        return {
            "schema_version": mc.MAP_ACTIVATION_TOKEN_SCHEMA,
            "operation": op,
            "accepted": True,
            "target": ident,
            "active": ident,
        }

    controller = mc.RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_NavStub(),
        map_activator=_map_activator,
        environment={
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_SLAM_STATUS_FILE": str(slam_status),
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
        },
    )
    controller.switch_mode("nav", map_name="office")
    assert controller.current_mode().relocalization_pending is True

    # Emit transient seed rejections while BBS3D global fallback is still pending.
    for transient_msg, stamp in (("seed_quality_rejected", 10.0), ("seed_outside_search_window", 11.0)):
        slam_status.write_text(
            json.dumps({
                "mode": "localization",
                "map_loaded": True,
                "global_relocalization_supported": True,
                "relocalization_state": "failed",
                "last_relocalization_message": transient_msg,
                "stamp_s": stamp,
            }),
            encoding="utf-8",
        )
        time.sleep(0.08)
        assert controller.current_mode().last_error is None

    # Emit BBS3D success -> watcher must still be alive and release navd hold.
    slam_status.write_text(
        json.dumps({
            "mode": "localization",
            "map_loaded": True,
            "global_relocalization_supported": True,
            "relocalization_state": "localized",
            "last_relocalization_message": "bbs3d_ok",
            "stamp_s": 12.0,
        }),
        encoding="utf-8",
    )
    deadline = time.monotonic() + 1.5
    while controller.current_mode().relocalization_pending and time.monotonic() < deadline:
        time.sleep(0.02)
    assert controller.current_mode().relocalization_pending is False
    assert controller.current_mode().last_error is None
    assert len(resumed) == 2
