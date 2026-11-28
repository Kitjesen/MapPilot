"""Live Zenoh 1.x bindings tests: Pub/Sub, TRANSIENT_LOCAL, Liveliness, SHM RPC."""

from __future__ import annotations

import time

import pytest

from transport.zenoh_client import (
    QosProfile,
    ZenohBusUnavailableError,
    ZenohSession,
    load_zenoh_bus_lib,
)

_ZENOH_UNAVAILABLE_REASON: str | None = None
try:
    load_zenoh_bus_lib()
except ZenohBusUnavailableError as exc:
    _ZENOH_UNAVAILABLE_REASON = str(exc)

pytestmark = pytest.mark.skipif(
    _ZENOH_UNAVAILABLE_REASON is not None,
    reason=_ZENOH_UNAVAILABLE_REASON or "",
)


def test_pubsub_transient_local() -> None:
    """Late-joining subscriber receives cached state under SYSTEM_STATUS QoS."""
    domain = 191
    with ZenohSession(domain_id=domain) as pub_sess:
        with pub_sess.declare_publisher("doso/test/state", QosProfile.SYSTEM_STATUS) as pub:
            pub.publish_json({"mode": "nav", "ready": True}, source_ts_ns=123456789)
            time.sleep(0.08)
            with ZenohSession(domain_id=domain) as sub_sess:
                with sub_sess.declare_subscriber("doso/test/state", QosProfile.SYSTEM_STATUS) as sub:
                    sample = sub.wait_take(timeout_ms=2000)
                    assert sample is not None
                    assert b'"mode":"nav"' in sample.payload
                    assert sample.source_ns == 123456789


def test_service_liveliness() -> None:
    """Service liveliness token appears while active and vanishes after close."""
    domain = 192
    with ZenohSession(domain_id=domain) as srv, ZenohSession(domain_id=domain) as cli:
        time.sleep(0.1)
        tok = srv.declare_liveliness("doso/svc/test_node")
        found = False
        for _ in range(15):
            if "doso/svc/test_node" in cli.liveliness_keys("doso/svc/*", timeout_ms=200):
                found = True
                break
            time.sleep(0.05)
        assert found

        tok.close()
        gone = False
        for _ in range(15):
            if "doso/svc/test_node" not in cli.liveliness_keys("doso/svc/*", timeout_ms=200):
                gone = True
                break
            time.sleep(0.05)
        assert gone


def test_queryable_json_and_shm() -> None:
    """Queryable JSON RPC and >=4KB binary payload roundtrip cleanly."""
    domain = 193
    large_blob = b"\xff\xd8" + (b"Z" * 12288) + b"\xff\xd9"
    with ZenohSession(domain_id=domain) as srv, ZenohSession(domain_id=domain) as cli:
        with (
            srv.declare_queryable_json("doso/test/rpc", lambda _k, req: {"ok": True, "echo": req.get("v")}),
            srv.declare_queryable("doso/test/blob", lambda _k, _raw: large_blob),
        ):
            time.sleep(0.1)
            resp = cli.get_json("doso/test/rpc", {"v": "zenoh"}, timeout_ms=2000)
            assert resp == {"ok": True, "echo": "zenoh"}
            blob = cli.get_bytes("doso/test/blob", timeout_ms=2000)
            assert blob == large_blob
