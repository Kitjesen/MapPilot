from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def _read_all(paths: list[Path]) -> str:
    return "\n".join(path.read_text(encoding="utf-8") for path in paths)


def test_go2rtc_is_not_a_product_or_readiness_service() -> None:
    """go2rtc stays outside Product/RunPlan resolution and field readiness."""

    runtime_files = sorted(
        path
        for root in ("config/system/products", "config/system/envs")
        for path in (ROOT / root).rglob("*")
        if path.is_file()
    )
    scanned = {
        "runtime_config": _read_all(runtime_files),
        "real_catalog": _read("src/lingtu/real/service_catalog.py"),
        "robot_cli": _read("scripts/lingtu"),
    }

    violations = [name for name, text in scanned.items() if "go2rtc" in text.lower()]

    assert violations == []


def test_retired_go2rtc_sidecar_files_are_absent() -> None:
    for rel_path in (
        "config/go2rtc.yaml",
        "config/go2rtc.sunrise.yaml",
        "config/video-gateway.env.example",
        "scripts/deploy/thunder/go2rtc-lingtu.service",
        "scripts/deploy/thunder/install_go2rtc.sh",
        "scripts/deploy/thunder/lt-video-gateway.service",
        "scripts/deploy/thunder/cam_stream.py",
        "scripts/deploy/thunder/run_camera_video_mpegts.sh",
        "scripts/deploy/thunder/shm_cam_mpegts.py",
    ):
        assert not (ROOT / rel_path).exists()


def test_camera_transport_adr_locks_whep_and_jpeg_fallback_contract() -> None:
    adr = _read("docs/architecture.md")
    contract = " ".join(adr.split())

    assert "go2rtc WHEP" in contract
    assert "Gateway JPEG-over-WebSocket as the fallback" in contract
    assert "optional machine-level external media sidecar" in contract
    assert "outside ProductControl" in contract
    assert "not part of any Product, RunPlan, or Product readiness gate" in contract
    assert "falls directly back to JPEG" in contract
