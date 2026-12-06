"""Cold-boot import laziness regression tests for GatewayModule."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _run_probe(code: str) -> dict:
    env = {**os.environ, "PYTHONPATH": str(REPO_ROOT / "src")}
    result = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(code)],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return json.loads(result.stdout)


def test_import_gateway_module_keeps_fastapi_schemas_and_services_lazy() -> None:
    payload = _run_probe(
        """
        import json
        import sys
        import gateway.gateway_module as gm

        forbidden = [
            "fastapi",
            "pydantic",
            "gateway.schemas",
            "lingtu.products",
            "gateway.services.exploration.exploration",
            "gateway.services.host.init_state",
            "gateway.services.host.lifecycle",
            "gateway.navigation.status",
            "grpc",
            "httpx",
            "cv2",
            "PIL",
        ]
        print(json.dumps({
            "loaded": [name for name in forbidden if name in sys.modules],
            "has_ports": gm.GatewayModule._port_declarations is not None,
            "port_count": len(gm.GatewayModule._port_declarations or ()),
        }))
        """
    )
    assert payload["loaded"] == []
    assert payload["has_ports"] is True
    assert payload["port_count"] >= 26


def test_gateway_init_and_setup_keep_optional_heavy_stacks_lazy() -> None:
    payload = _run_probe(
        """
        import json
        import sys
        from gateway.gateway_module import GatewayModule

        gw = GatewayModule(port=0, grpc_port=0)
        init_forbidden = [
            "fastapi",
            "gateway.schemas",
            "lingtu.products",
            "grpc",
            "httpx",
            "cv2",
            "PIL",
        ]
        loaded_after_init = [name for name in init_forbidden if name in sys.modules]

        gw.setup()
        setup_forbidden = [
            "grpc",
            "httpx",
            "tarfile",
            "sqlite3",
            "cv2",
            "PIL",
            "diagnostics.field.gates",
            "diagnostics.runtime_contract",
            "gateway.services.agent.conversation_tools",
            "gateway.services.agent.agent_workspace",
            "gateway.services.exploration.explore_runs",
            "gateway.services.recording.recording_media",
            "gateway.services.recording.recording_files",
            "lingtu.real.service_catalog",
            "lingtu.mode_controller",
            "lingtu.assembly.graph.loader",
        ]
        loaded_after_setup = [name for name in setup_forbidden if name in sys.modules]
        print(json.dumps({
            "loaded_after_init": loaded_after_init,
            "loaded_after_setup": loaded_after_setup,
            "ports_in": len(gw.ports_in),
            "ports_out": len(gw.ports_out),
            "routes": len(gw._app.routes),
        }))
        """
    )
    assert payload["loaded_after_init"] == []
    assert payload["loaded_after_setup"] == []
    assert payload["ports_in"] >= 23
    assert payload["ports_out"] == 3
    assert payload["routes"] >= 100


def test_import_products_and_schemas_do_not_call_load_runtime_graph() -> None:
    fresh = _run_probe(
        """
        import json
        import sys
        import gateway.schemas
        import lingtu.products

        print(json.dumps({
            "loader_loaded": "lingtu.assembly.graph.loader" in sys.modules,
            "has_product_name": hasattr(lingtu.products, "ProductName"),
        }))
        """
    )
    assert fresh["loader_loaded"] is False
    assert fresh["has_product_name"] is True

    patched = _run_probe(
        """
        import json
        import lingtu.assembly.graph.loader as graph_loader

        calls = 0
        original = graph_loader.load_runtime_graph

        def _spy(*args, **kwargs):
            global calls
            calls += 1
            return original(*args, **kwargs)

        graph_loader.load_runtime_graph = _spy

        import gateway.schemas
        import lingtu.products as products

        calls_after_import = calls
        lifecycle = products.product_lifecycle("nav")
        narrowed = products.product_name("nav")
        print(json.dumps({
            "calls_after_import": calls_after_import,
            "calls_after_lazy_access": calls,
            "lifecycle_product": lifecycle.product,
            "narrowed": narrowed,
        }))
        """
    )
    assert patched["calls_after_import"] == 0
    assert patched["calls_after_lazy_access"] == 1
    assert patched["lifecycle_product"] == "nav"
    assert patched["narrowed"] == "nav"


def test_static_product_name_matches_product_yaml_contracts() -> None:
    from typing import get_args

    import yaml

    from lingtu.assembly.graph.loader import load_runtime_graph
    from lingtu.products import ProductName

    products_dir = REPO_ROOT / "config" / "system" / "products"
    yaml_names: set[str] = set()
    for path in sorted(products_dir.glob("*.yaml")):
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        yaml_names.add(str(data.get("name") or path.stem))

    assert get_args(ProductName) == tuple(sorted(yaml_names))
    assert set(get_args(ProductName)) == set(load_runtime_graph().products)


def test_start_background_threads_starts_http_before_grpc(monkeypatch) -> None:
    from gateway.gateway_module import GatewayModule
    from gateway.rpc import server as rpc_server
    from gateway.services.host.lifecycle import start_background_threads, stop_background_threads

    class _FakeStopEvent:
        def wait(self, timeout: float | None = None) -> None:
            return None

    class _FakeGrpcServer:
        def stop(self, grace: float) -> _FakeStopEvent:
            return _FakeStopEvent()

    observed: dict[str, object] = {}
    fake_grpc = _FakeGrpcServer()

    def _fake_grpc_start(gateway, address: str):
        thread = gateway._server_thread
        observed["http_started_before_grpc"] = thread is not None and thread.ident is not None
        observed["address"] = address
        return fake_grpc

    monkeypatch.setattr(rpc_server, "start", _fake_grpc_start)

    gw = GatewayModule(host="127.0.0.1", grpc_port=0)
    gw._drift_watchdog_enabled = False
    gw._run_server = lambda stopped: stopped.wait(3)
    start_background_threads(gw)
    try:
        assert observed["http_started_before_grpc"] is True
        assert gw._grpc_server is fake_grpc
        assert gw._server_thread is not None
    finally:
        stop_background_threads(gw)
    assert gw._grpc_server is None
    assert gw._server_thread is None
