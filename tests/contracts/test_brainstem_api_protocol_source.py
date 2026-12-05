"""Contracts for the Brainstem Client SDK seam used by the native driver."""



from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LEGACY_NATIVE = ROOT / "src" / "drivers" / "real" / "motion"
MOTION_CORE = ROOT / "src" / "kernels" / "drivers" / "motion_core"
PROTOCOL = MOTION_CORE / "proto" / "brainstem_api"

EXPECTED_SOURCE = {
    "url": "https://github.com/Kitjesen/brainstem_api.git",
    "commit": "v0.0.1",
    "version": "0.0.1",
    "files": {
        "brainstem_api/cms.proto": (
            "bb4ebbb2ee85884e81aac946327d65770b38e202d0637c4e4c2641f6253766f9"
        ),
        "brainstem_api/common.proto": (
            "b4b0616642bbe41111995b2d8efa2585889e609d9e11cb5acf9281cecfdd6efc"
        ),
        "brainstem_api/external.proto": (
            "ff94c1a456d3ac1e5411fd77af3c682ba7d194e863535ba53491a9e1d1e7473b"
        ),
        "brainstem_api/recovery.proto": (
            "cf012363d498dafd57b581f67a4cae2d9d950a07221c10f4c9047929851f5afa"
        ),
    },
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def test_native_driver_uses_one_pinned_brainstem_api_snapshot() -> None:
    assert not LEGACY_NATIVE.exists()
    assert not (ROOT / "tests" / "drivers" / "real" / "motion").exists()
    assert (PROTOCOL / "VERSION").read_text(encoding="utf-8").strip() == "0.0.1"

    source = json.loads((PROTOCOL / "SOURCE.json").read_text(encoding="utf-8"))
    assert source == EXPECTED_SOURCE
    for relative_path, expected_hash in source["files"].items():
        assert _sha256(PROTOCOL / relative_path) == expected_hash


def test_doso_uses_the_brainstem_client_sdk() -> None:
    cargo = (MOTION_CORE / "Cargo.toml").read_text(encoding="utf-8")
    proto = (MOTION_CORE / "src" / "runtime" / "proto.rs").read_text(encoding="utf-8")
    doso = (MOTION_CORE / "src" / "runtime" / "doso.rs").read_text(encoding="utf-8")
    tests_rs = (MOTION_CORE / "src" / "runtime" / "tests.rs").read_text(encoding="utf-8")

    assert not LEGACY_NATIVE.exists()
    assert not (MOTION_CORE / "src" / "ffi").exists()
    assert not (MOTION_CORE / "include").exists()
    assert 'name = "lingtu_driver"' in cargo
    assert 'tonic = ' in cargo
    assert 'prost = ' in cargo
    assert "brainstem.api.v1.RobotControl" in proto
    assert "brainstem.api.v1.RobotExternalControl" in proto
    assert "DosoBody" in doso
    assert "RobotControlClient" in doso
    assert "ExternalControlClient" in doso
    assert "DosoBody" in tests_rs
