"""Live Zenoh 1.x bindings tests: Pub/Sub, TRANSIENT_LOCAL, Liveliness, SHM RPC."""

from __future__ import annotations

import time

import pytest

from transport.zenoh_client import (
    QosProfile,
    ZenohBusUnavailableError,
    ZenohSession,
    load_zenoh_bus_lib,
    shared_querier,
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


def test_zero_copy_sample_view_and_in_place_shm() -> None:
    """publish_in_place and wait_take_view transfer >=4 KiB via SHM with safe view release."""
    domain = 194
    payload_len = 64 * 1024
    expected = bytes(((i * 5) & 0xFF) for i in range(payload_len))
    with ZenohSession(domain_id=domain) as srv, ZenohSession(domain_id=domain) as cli:
        with (
            srv.declare_publisher("doso/test/zc_shm", QosProfile.LIDAR_POINTCLOUD) as pub,
            cli.declare_subscriber("doso/test/zc_shm", QosProfile.LIDAR_POINTCLOUD) as sub,
        ):
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and (
                pub.matched_subscribers < 1 or sub.matched_publishers < 1
            ):
                time.sleep(0.02)
            assert pub.matched_subscribers >= 1
            time.sleep(0.04)

            def _fill(mv: memoryview) -> None:
                mv[:] = expected

            used_shm = pub.publish_in_place(payload_len, _fill, source_ts_ns=987654321)
            if srv.shm_enabled:
                assert used_shm is True

            with sub.wait_take_view(timeout_ms=3000) as sample:
                assert sample is not None
                assert sample.nbytes == payload_len
                assert sample.source_ns == 987654321
                if cli.shm_enabled:
                    assert sample.is_shm is True
                assert bytes(sample.view) == expected
                escaped = sample.view

            with pytest.raises(ValueError):
                _ = escaped[0]

            pstats = pub.stats()
            sstats = sub.stats()
            assert pstats.published >= 1
            if srv.shm_enabled:
                assert pstats.shm_published >= 1
                assert sstats.shm_received >= 1


def test_subscriber_drop_stats() -> None:
    """Ring buffer overflow increments dropped counter while preserving latest sample."""
    domain = 195
    with ZenohSession(domain_id=domain) as srv, ZenohSession(domain_id=domain) as cli:
        with (
            srv.declare_publisher("doso/test/drop", QosProfile.CONTROL_COMMAND) as pub,
            cli.declare_subscriber("doso/test/drop", QosProfile.CONTROL_COMMAND) as sub,
        ):
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and (
                pub.matched_subscribers < 1 or sub.matched_publishers < 1
            ):
                time.sleep(0.02)
            assert pub.matched_subscribers >= 1
            time.sleep(0.04)

            for idx in range(5):
                pub.publish_bytes(f"frame-{idx}".encode("ascii"))

            wait_dl = time.monotonic() + 2.0
            while time.monotonic() < wait_dl and sub.stats().received < 5:
                time.sleep(0.01)

            stats = sub.stats()
            assert stats.received >= 5
            assert stats.dropped >= 4
            assert sub.pending == 1
            sample = sub.take()
            assert sample is not None
            assert sample.payload == b"frame-4"


def test_persistent_querier_and_matching_listener() -> None:
    """Persistent ZenohQuerier and Publisher matching status track endpoints cleanly."""
    domain = 196
    with ZenohSession(domain_id=domain) as srv, ZenohSession(domain_id=domain) as cli:
        with cli.declare_querier("doso/test/q_rpc", timeout_ms=2000) as q:
            assert q.has_matching_queryables is False
            with srv.declare_queryable_json(
                "doso/test/q_rpc",
                lambda _k, req: {"ok": True, "mul": int(req.get("n", 0)) * 2},
            ):
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline and not q.has_matching_queryables:
                    time.sleep(0.02)
                assert q.has_matching_queryables is True
                assert q.get_json({"n": 21}) == {"ok": True, "mul": 42}

                cached_a = shared_querier(domain, "doso/test/q_rpc", timeout_ms=2000)
                cached_b = shared_querier(domain, "doso/test/q_rpc", timeout_ms=2000)
                assert cached_a is cached_b
                assert cached_a.get_json({"n": 9}) == {"ok": True, "mul": 18}

        with srv.declare_publisher("doso/test/match_py", QosProfile.FINAL_VELOCITY_COMMAND) as pub:
            assert pub.matched_subscribers == 0
            with cli.declare_subscriber("doso/test/match_py", QosProfile.FINAL_VELOCITY_COMMAND):
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline and pub.matched_subscribers == 0:
                    time.sleep(0.02)
                assert pub.matched_subscribers == 1
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and pub.matched_subscribers != 0:
                time.sleep(0.02)
            assert pub.matched_subscribers == 0
