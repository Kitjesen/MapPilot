from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_CLIENT_RS = ROOT / "src" / "kernels" / "nav" / "nav_client" / "src" / "nav_client_c_api.rs"
NAV_CLIENT_DEMUX_RS = ROOT / "src" / "kernels" / "nav" / "nav_client" / "src" / "nav_client_c_api" / "demux.rs"
NAVD_LIB_RS = ROOT / "src" / "kernels" / "nav" / "nav_rt" / "src" / "navd.rs"


def _read(path: Path) -> str:
    assert path.is_file(), f"expected file to exist: {path.relative_to(ROOT)}"
    return path.read_text(encoding="utf-8")


def test_rust_operator_motion_client_declares_typed_topics_and_c_abi() -> None:
    assert not (ROOT / "src" / "nav" / "cpp" / "client").exists()
    source = _read(NAV_CLIENT_RS)

    for token in (
        "$t.wire_key",
        "topics::OPERATOR_MOTION_CONTROL",
        "topics::OPERATOR_MOTION_SAMPLE",
        "topics::OPERATOR_MOTION_ACK",
        "topics::OPERATOR_MOTION_STATUS",
        "lingtu_nav_client_operator_motion_claim(",
        "pub unsafe extern \"C\" fn lingtu_nav_client_operator_motion_sample(",
        "lingtu_nav_client_operator_motion_hold",
        "lingtu_nav_client_operator_motion_release",
        "pub unsafe extern \"C\" fn lingtu_nav_client_read_operator_motion_status(",
    ):
        assert token in source

    sample_fn = source.split("fn lingtu_nav_client_operator_motion_sample(", 1)[1].split(
        "pub unsafe extern \"C\" fn lingtu_nav_client_external_status(", 1
    )[0]
    assert "freshness_budget_ms," in sample_fn
    assert "source_stamp_ns: now_unix_ns()," in sample_fn
    assert "c.op_sample_pub.publish(&msg::OperatorMotionSample" in sample_fn


def test_rust_operator_motion_control_waits_for_matching_request_ack() -> None:
    source = _read(NAV_CLIENT_RS)
    demux = _read(NAV_CLIENT_DEMUX_RS)

    assert "op_rpc: rpc!(topics::OPERATOR_MOTION_CONTROL, topics::OPERATOR_MOTION_ACK," in source
    assert "msg::OperatorMotionAck," in demux
    assert "pub(super) fn exchange<" in demux
    assert "publish()?;" in demux
    assert "wait_take(slice)?" in demux
    assert "rid == req_id" in demux


def test_rust_operator_motion_authority_enforces_lease_freshness_and_deadman() -> None:
    source = _read(NAVD_LIB_RS)
    authority = source.split("pub struct OperatorAuthority", 1)[1].split(
        "pub struct ObstacleScene3D", 1
    )[0]

    for token in (
        "empty_source_id",
        "autonomy_takeover_disabled",
        "authority_held_by:",
        "enums::OperatorMotionAction::CLAIM",
        "enums::OperatorMotionAction::HOLD",
        "enums::OperatorMotionAction::RELEASE",
        "sample.source_sequence < self.last_sample_seq",
        "sample.freshness_budget_ms > 0",
        "lease_expired",
        "waiting_sample",
        "sample_stale",
        "deadman_released",
    ):
        assert token in authority
