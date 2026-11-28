"""Static asset routes for the Gateway dashboard."""

from __future__ import annotations

import logging
import mimetypes
import os
import re
from pathlib import Path
from urllib.parse import unquote

from fastapi.responses import FileResponse, JSONResponse

logger = logging.getLogger(__name__)

_IMMUTABLE_EXTS = frozenset({".woff2", ".woff", ".glb", ".gltf"})
_HASHED_ASSET_RE = re.compile(r"-[A-Za-z0-9_-]{8,}\.[A-Za-z0-9]+$")
_IMMUTABLE_CACHE_CONTROL = "public, max-age=31536000, immutable"
_HTML_NO_CACHE_CONTROL = "no-cache, no-store, must-revalidate"
_MEDIA_TYPE_OVERRIDES = {
    ".js": "application/javascript",
    ".mjs": "application/javascript",
    ".css": "text/css",
    ".svg": "image/svg+xml",
    ".woff2": "font/woff2",
    ".woff": "font/woff",
    ".glb": "model/gltf-binary",
    ".gltf": "model/gltf+json",
    ".wasm": "application/wasm",
}


def _is_immutable_asset(req_path: str) -> bool:
    """Return True for content-hashed build bundles, fonts, and GLB assets under /assets/."""
    if not req_path.startswith("/assets/"):
        return False
    name = req_path.rsplit("/", 1)[-1]
    ext = os.path.splitext(name)[1].lower()
    return ext in _IMMUTABLE_EXTS or bool(_HASHED_ASSET_RE.search(name))


def _negotiate_encodings(accept_encoding: str) -> tuple[str, ...]:
    """Return supported pre-compressed encodings in br > gzip priority order."""
    if not accept_encoding:
        return ()
    accepted: dict[str, float] = {}
    for raw_part in accept_encoding.split(","):
        part = raw_part.strip()
        if not part:
            continue
        tokens = [token.strip() for token in part.split(";")]
        encoding = tokens[0].lower()
        q = 1.0
        for param in tokens[1:]:
            if param.lower().startswith("q="):
                try:
                    q = float(param[2:].strip())
                except ValueError:
                    q = 0.0
        if encoding in ("br", "gzip"):
            accepted[encoding] = max(accepted.get(encoding, 0.0), q)
    # Respect explicit quality weights while keeping br > gzip tie-break priority.
    ranked = [enc for enc in ("br", "gzip") if accepted.get(enc, 0.0) > 0.0]
    ranked.sort(key=lambda enc: (-accepted[enc], 0 if enc == "br" else 1))
    return tuple(ranked)


def _guess_media_type(path: Path) -> str:
    override = _MEDIA_TYPE_OVERRIDES.get(path.suffix.lower())
    if override:
        return override
    guessed, _ = mimetypes.guess_type(path.name)
    return guessed or "application/octet-stream"


def _resolve_asset_file(web_dist_resolved: Path, req_path: str) -> Path | None:
    """Safely resolve a /assets/* request path inside web_dist without traversal."""
    if not req_path.startswith("/assets/"):
        return None
    rel_path = unquote(req_path).lstrip("/")
    if not rel_path or rel_path.endswith((".br", ".gz")):
        return None
    try:
        candidate = (web_dist_resolved / rel_path).resolve()
    except OSError:
        return None
    if not candidate.is_relative_to(web_dist_resolved) or not candidate.is_file():
        return None
    return candidate


def _has_sidecar(asset_path: Path) -> bool:
    return (
        asset_path.with_name(asset_path.name + ".br").is_file()
        or asset_path.with_name(asset_path.name + ".gz").is_file()
    )


def robot_mesh_path(filename: str) -> Path | None:
    """Resolve one robot mesh from the configured or bundled Thunder V4 assets."""

    safe_name = os.path.basename(filename)
    configured = os.environ.get("DOG_MESH_DIR")
    repo_root = Path(__file__).resolve().parents[3]
    candidates = [
        Path(configured).expanduser() if configured else None,
        repo_root / "sim" / "packages" / "robots" / "doso" / "thunder_v4" / "meshes",
    ]
    for mesh_dir in candidates:
        if mesh_dir is not None and (mesh_dir / safe_name).is_file():
            return mesh_dir / safe_name
    return None


def register_asset_routes(app) -> None:
    """Register robot visual asset routes before mounting the dashboard."""

    @app.get("/robot/meshes/{filename}", summary="Serve robot STL mesh files")
    async def serve_robot_mesh(filename: str):
        safe_name = os.path.basename(filename)
        path = robot_mesh_path(safe_name)
        if path is None:
            return JSONResponse(
                status_code=404,
                content={"error": "mesh not found", "name": safe_name},
            )
        return FileResponse(
            str(path),
            media_type="application/octet-stream",
            headers={
                "Access-Control-Allow-Origin": "*",
                "Cache-Control": "public, max-age=3600",
            },
        )


def mount_dashboard_assets(app) -> None:
    """Serve an explicit Web release, or the local build when available."""
    configured = os.environ.get("LINGTU_WEB_DIST")
    if configured is not None and not configured.strip():
        logger.error("LINGTU_WEB_DIST must name a Web distribution directory; dashboard not mounted")
        return
    web_dist = (
        Path(configured).expanduser()
        if configured is not None
        else Path(__file__).resolve().parents[3] / "web" / "dist"
    )
    if not web_dist.is_dir():
        if configured is not None:
            logger.error("LINGTU_WEB_DIST is not a directory: %s; dashboard not mounted", web_dist)
        return
    if configured is not None and not (web_dist / "index.html").is_file():
        logger.error("LINGTU_WEB_DIST is missing index.html: %s; dashboard not mounted", web_dist)
        return

    from starlette.staticfiles import StaticFiles
    from starlette.types import Receive, Scope, Send

    web_dist_resolved = web_dist.resolve()
    inner_app = StaticFiles(directory=web_dist, html=True)

    async def dashboard_asgi(scope: Scope, receive: Receive, send: Send) -> None:
        if scope.get("type") != "http":
            await inner_app(scope, receive, send)
            return

        req_path = scope.get("path", "")
        method = scope.get("method", "GET").upper()
        orig_asset = (
            _resolve_asset_file(web_dist_resolved, req_path)
            if method in ("GET", "HEAD")
            else None
        )

        if orig_asset is not None:
            accept_encoding = ""
            for key, value in scope.get("headers", ()):
                if key.lower() == b"accept-encoding":
                    accept_encoding = value.decode("latin-1")
                    break
            for enc in _negotiate_encodings(accept_encoding):
                ext = ".br" if enc == "br" else ".gz"
                sidecar = orig_asset.with_name(orig_asset.name + ext)
                if sidecar.is_file():
                    headers = {
                        "Content-Encoding": enc,
                        "Vary": "Accept-Encoding",
                    }
                    if _is_immutable_asset(req_path):
                        headers["Cache-Control"] = _IMMUTABLE_CACHE_CONTROL
                    response = FileResponse(
                        str(sidecar),
                        media_type=_guess_media_type(orig_asset),
                        headers=headers,
                    )
                    await response(scope, receive, send)
                    return

        has_compressed_variant = orig_asset is not None and _has_sidecar(orig_asset)
        immutable = _is_immutable_asset(req_path)

        async def send_with_headers(message: dict) -> None:
            if message.get("type") == "http.response.start":
                raw = list(message.get("headers", []))
                existing_keys = {k.lower() for k, _ in raw}
                if not req_path.startswith("/assets/"):
                    raw.append((b"cache-control", _HTML_NO_CACHE_CONTROL.encode("ascii")))
                elif immutable and b"cache-control" not in existing_keys:
                    raw.append((b"cache-control", _IMMUTABLE_CACHE_CONTROL.encode("ascii")))
                if has_compressed_variant and b"vary" not in existing_keys:
                    raw.append((b"vary", b"Accept-Encoding"))
                message = {**message, "headers": raw}
            await send(message)

        await inner_app(scope, receive, send_with_headers)

    app.mount("/", dashboard_asgi, name="dashboard")
    logger.info("Dashboard served from %s", web_dist)
