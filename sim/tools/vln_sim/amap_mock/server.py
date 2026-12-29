"""Local HTTP server mirroring real Amap Web Service v5/v3 endpoints 1:1.

Serves:
  - ``GET /v5/place/text``
  - ``GET /v5/direction/walking``
  - ``GET /v3/geocode/regeo``
  - ``GET /health``
"""

from __future__ import annotations

import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlparse

from sim.tools.vln_sim.amap_mock.daxuerd_graph import DaxueRdRoadGraph, build_daxuerd_graph

from decision.semantic_navigation.route_provider import parse_lnglat


def _first(qs: dict[str, list[str]], key: str, default: str = "") -> str:
    vals = qs.get(key)
    return vals[0] if vals else default


def create_amap_mock_server(
    host: str = "127.0.0.1",
    port: int = 8090,
    graph: DaxueRdRoadGraph | None = None,
) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer implementing Amap v5/v3 REST endpoints."""
    road_graph = graph or build_daxuerd_graph()

    class AmapHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, status_code: int, payload: dict[str, Any]) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status_code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            qs = parse_qs(parsed.query)

            if parsed.path == "/health":
                self._send_json(200, {"status": "ok", "pois": len(road_graph.pois), "nodes": len(road_graph.nodes)})
                return

            try:
                if parsed.path in {"/v3/place/text", "/v5/place/text"}:
                    keywords = _first(qs, "keywords", "")
                    page_size = int(
                        _first(qs, "offset") or _first(qs, "page_size", "10") or "10"
                    )
                    self._send_json(200, road_graph.search_pois_response(keywords, page_size=page_size))
                    return

                if parsed.path in {"/v3/direction/walking", "/v5/direction/walking"}:
                    origin_ll = parse_lnglat(_first(qs, "origin"))
                    dest_ll = parse_lnglat(_first(qs, "destination"))
                    dest_id = _first(qs, "destination_id") or None
                    alt = int(_first(qs, "alternative_route", "1") or "1")
                    raw_fields = _first(qs, "show_fields", "")
                    if raw_fields:
                        show_fields = {tok.strip() for tok in raw_fields.split(",") if tok.strip()}
                    elif parsed.path.startswith("/v3/"):
                        show_fields = {"cost", "navi", "polyline"}
                    else:
                        show_fields = set()
                    body = road_graph.walking_response(
                        origin_ll,
                        dest_ll,
                        destination_id=dest_id,
                        alternative_route=alt,
                        show_fields=show_fields,
                    )
                    self._send_json(200, body)
                    return

                if parsed.path == "/v3/geocode/regeo":
                    loc = parse_lnglat(_first(qs, "location"))
                    ext = _first(qs, "extensions", "base") or "base"
                    self._send_json(200, road_graph.regeo_response(loc, extensions=ext))
                    return
            except ValueError as exc:
                self._send_json(
                    200,
                    {"status": "0", "info": f"INVALID_PARAMS: {exc}", "infocode": "20000"},
                )
                return

            self._send_json(
                404,
                {"status": "0", "info": "UNKNOWN_ENDPOINT", "infocode": "20003"},
            )

    return ThreadingHTTPServer((host, int(port)), AmapHandler)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="1:1 Amap Web Service v5/v3 mock for Daxue Rd")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args(argv)
    server = create_amap_mock_server(args.host, args.port)
    print(f"Amap mock server listening on http://{args.host}:{args.port} (/v5/place/text, /v5/direction/walking, /v3/geocode/regeo)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
