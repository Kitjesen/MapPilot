"""HTTP server for the LingTu Visual Asset Hub & 3D Inspector."""
from __future__ import annotations

import argparse
import base64
import io
import json
import mimetypes
import os
import posixpath
import re
import socket
import subprocess
import sys
import threading
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[3]
TOOLS_DIR = Path(__file__).resolve().parent
WEB_DIR = TOOLS_DIR / "web"
THREE_DIR = (REPO_ROOT / "web" / "node_modules" / "three").resolve()
HUB_DIR = (REPO_ROOT / "sim" / "library" / "asset_hub").resolve()
CATALOG_PATH = HUB_DIR / "catalog.json"
THUMBS_DIR = HUB_DIR / "thumbnails"

CATALOG_LOCK = threading.Lock()
REINDEX_LOCK = threading.Lock()

SAFE_ID_RE = re.compile(r"^[A-Za-z0-9._-]{1,180}$")
DATA_URL_RE = re.compile(
    r"^data:(image/(?:jpeg|jpg|png|webp));base64,([A-Za-z0-9+/=\s]+)$",
    re.IGNORECASE,
)
MAX_THUMB_BODY_BYTES = 12 * 1024 * 1024

MIME_MAP = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".mjs": "application/javascript; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".wasm": "application/wasm",
    ".glb": "model/gltf-binary",
    ".gltf": "model/gltf+json",
    ".bin": "application/octet-stream",
    ".obj": "text/plain; charset=utf-8",
    ".mtl": "text/plain; charset=utf-8",
    ".dae": "model/vnd.collada+xml",
    ".stl": "model/stl",
    ".fbx": "application/octet-stream",
    ".exr": "image/x-exr",
    ".hdr": "image/vnd.radiance",
    ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg",
    ".png": "image/png",
    ".webp": "image/webp",
    ".svg": "image/svg+xml",
    ".tga": "image/x-tga",
    ".dds": "image/vnd-ms.dds",
    ".ktx2": "image/ktx2",
    ".bmp": "image/bmp",
    ".vdb": "application/octet-stream",
}

FALLBACK_SEARCH_EXTS = {
    ".png",
    ".jpg",
    ".jpeg",
    ".webp",
    ".tga",
    ".bmp",
    ".dds",
    ".ktx2",
    ".exr",
    ".hdr",
    ".mtl",
    ".bin",
}


def guess_mime(path: Path) -> str:
    ext = path.suffix.lower()
    if ext in MIME_MAP:
        return MIME_MAP[ext]
    mime, _ = mimetypes.guess_type(str(path))
    return mime or "application/octet-stream"


def is_within(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
        return True
    except ValueError:
        return False


def normalize_rel_path(rel_url_path: str) -> str | None:
    decoded = urllib.parse.unquote(rel_url_path).replace("\\", "/")
    if not decoded or "\x00" in decoded or decoded.startswith("/"):
        return None
    norm = posixpath.normpath(decoded)
    if not norm or norm in (".", "..") or norm.startswith("../"):
        return None
    if ":" in norm.split("/", 1)[0]:
        return None
    return norm


def safe_join(root: Path, rel_url_path: str) -> Path | None:
    norm = normalize_rel_path(rel_url_path)
    if norm is None:
        return None
    root_resolved = root.resolve()
    candidate = (root_resolved / norm).resolve()
    if not is_within(candidate, root_resolved):
        return None
    return candidate


def load_catalog() -> dict[str, Any]:
    with CATALOG_LOCK:
        if not CATALOG_PATH.is_file():
            return {"summary": {}, "assets": []}
        try:
            data = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {"summary": {}, "assets": []}
    if not isinstance(data, dict):
        return {"summary": {}, "assets": []}
    data.setdefault("summary", {})
    data.setdefault("assets", [])
    return data


def save_catalog_atomic(data: dict[str, Any]) -> None:
    CATALOG_PATH.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = CATALOG_PATH.with_suffix(".json.tmp")
    tmp_path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(tmp_path, CATALOG_PATH)


def find_asset(catalog: dict[str, Any], asset_id: str) -> dict[str, Any] | None:
    for item in catalog.get("assets", []):
        if not isinstance(item, dict):
            continue
        if item.get("id") == asset_id or item.get("asset_id") == asset_id:
            return item
    return None


def resolve_repo_path(raw: str) -> Path | None:
    if not raw:
        return None
    candidate = Path(raw)
    if not candidate.is_absolute():
        candidate = REPO_ROOT / candidate
    resolved = candidate.resolve()
    if not is_within(resolved, REPO_ROOT):
        return None
    return resolved


def resolve_asset_root(asset: dict[str, Any]) -> Path | None:
    raw_root = asset.get("root_dir") or asset.get("dir") or ""
    if raw_root:
        root = resolve_repo_path(str(raw_root))
        if root is not None:
            return root.parent if root.is_file() else root

    primary = asset.get("primary_path") or asset.get("primary_file") or asset.get("file") or ""
    if primary:
        p = resolve_repo_path(str(primary))
        if p is not None:
            return p.parent if p.is_file() else p
    return None


def resolve_asset_primary(asset: dict[str, Any]) -> Path | None:
    root = resolve_asset_root(asset)
    primary = str(asset.get("primary_path") or asset.get("primary_file") or asset.get("file") or "").strip()
    if not primary:
        return root

    direct = resolve_repo_path(primary)
    if direct is not None and direct.exists():
        return direct

    if root is not None:
        nested = resolve_asset_file(asset, primary)
        if nested is not None and nested.exists():
            return nested
    return root


def _fallback_find_in_root(asset_root: Path, filename: str) -> Path | None:
    """Locate a referenced texture or material inside asset_root when MTL paths omit subdirs."""
    target_lower = filename.lower()
    checked = 0
    for dirpath, _, filenames in os.walk(asset_root):
        for fn in filenames:
            checked += 1
            if checked > 400:
                return None
            if fn.lower() == target_lower:
                found = (Path(dirpath) / fn).resolve()
                if is_within(found, REPO_ROOT) and is_within(found, asset_root):
                    return found
    return None


def resolve_asset_file(asset: dict[str, Any], rel_url_path: str) -> Path | None:
    asset_root = resolve_asset_root(asset)
    if asset_root is None or not asset_root.is_dir():
        return None

    norm = normalize_rel_path(rel_url_path)
    if norm is None:
        return None

    # Allow lexical containment under asset_root while enforcing REPO_ROOT on resolved symlinks.
    lexical = Path(os.path.normpath(str(asset_root / norm)))
    if not is_within(lexical, asset_root):
        return None

    target = lexical.resolve()
    if not is_within(target, REPO_ROOT):
        return None
    if not is_within(target, asset_root) and not lexical.is_symlink():
        return None
    if target.is_file():
        return target

    # Fallback for OBJ/MTL/DAE assets whose relative texture path omits a textures/ folder.
    leaf = Path(norm).name
    if leaf and Path(leaf).suffix.lower() in FALLBACK_SEARCH_EXTS:
        return _fallback_find_in_root(asset_root, leaf)
    return None


def list_asset_files(asset: dict[str, Any], limit: int = 200) -> list[str]:
    asset_root = resolve_asset_root(asset)
    if asset_root is None or not asset_root.is_dir():
        return []
    files: list[str] = []
    for dirpath, _, filenames in os.walk(asset_root):
        for fn in sorted(filenames):
            full = Path(dirpath) / fn
            try:
                rel = full.relative_to(asset_root).as_posix()
            except ValueError:
                continue
            files.append(rel)
            if len(files) >= limit:
                return files
    return files


def detect_thumb_prefix(catalog: dict[str, Any]) -> str:
    for item in catalog.get("assets", []):
        if not isinstance(item, dict):
            continue
        thumb = item.get("thumbnail")
        if isinstance(thumb, str) and thumb.strip():
            norm = thumb.strip().replace("\\", "/")
            if "/" not in norm:
                return ""
            return norm.rsplit("/", 1)[0] + "/"
    return ""


def decode_thumb_image(data_url: str) -> tuple[bytes, str]:
    match = DATA_URL_RE.match(data_url.strip())
    if not match:
        raise ValueError("Invalid image data URL")
    mime = match.group(1).lower()
    raw = base64.b64decode(match.group(2), validate=True)
    if not raw or len(raw) > MAX_THUMB_BODY_BYTES:
        raise ValueError("Image payload out of bounds")

    if mime in ("image/jpeg", "image/jpg"):
        return raw, ".jpg"

    # Convert PNG/WebP to JPEG when Pillow is available so filenames stay uniform (.jpg).
    try:
        from PIL import Image  # type: ignore

        with Image.open(io.BytesIO(raw)) as img:
            rgb = img.convert("RGB")
            buf = io.BytesIO()
            rgb.save(buf, format="JPEG", quality=88, optimize=True)
            return buf.getvalue(), ".jpg"
    except Exception:
        ext = ".png" if mime == "image/png" else ".webp"
        return raw, ext


def save_asset_thumbnail(asset_id: str, data_url: str) -> dict[str, Any]:
    if not SAFE_ID_RE.match(asset_id):
        raise ValueError("Invalid asset id")
    img_bytes, ext = decode_thumb_image(data_url)
    THUMBS_DIR.mkdir(parents=True, exist_ok=True)
    filename = f"{asset_id}{ext}"
    dest = (THUMBS_DIR / filename).resolve()
    if not is_within(dest, THUMBS_DIR.resolve()):
        raise ValueError("Invalid thumbnail destination")

    tmp_img = dest.with_suffix(dest.suffix + ".tmp")
    tmp_img.write_bytes(img_bytes)
    os.replace(tmp_img, dest)

    with CATALOG_LOCK:
        catalog: dict[str, Any] = {"summary": {}, "assets": []}
        if CATALOG_PATH.is_file():
            try:
                loaded = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    catalog = loaded
            except (OSError, json.JSONDecodeError):
                pass
        prefix = detect_thumb_prefix(catalog)
        thumb_value = f"{prefix}{filename}"
        asset = find_asset(catalog, asset_id)
        updated = False
        if asset is not None:
            asset["thumbnail"] = thumb_value
            asset["thumb_source"] = "studio_capture"
            summary = catalog.get("summary")
            if isinstance(summary, dict):
                summary["thumbnails_ready"] = sum(
                    1 for a in catalog.get("assets", []) if isinstance(a, dict) and a.get("thumbnail")
                )
            save_catalog_atomic(catalog)
            updated = True

    return {
        "ok": True,
        "asset_id": asset_id,
        "filename": filename,
        "thumbnail": thumb_value,
        "url": f"/api/thumb/{urllib.parse.quote(filename)}",
        "catalog_updated": updated,
    }


def run_reindex() -> dict[str, Any]:
    with REINDEX_LOCK:
        indexer_py = TOOLS_DIR / "indexer.py"
        thumbs_py = TOOLS_DIR / "thumbnails.py"
        if not indexer_py.is_file():
            raise FileNotFoundError("indexer.py not found")

        for mod_name, script_path in (
            ("sim.tools.asset_hub.indexer", indexer_py),
            ("sim.tools.asset_hub.thumbnails", thumbs_py),
        ):
            if not script_path.is_file():
                continue
            proc = subprocess.run(
                [sys.executable, "-m", mod_name],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                timeout=300,
                check=False,
            )
            if proc.returncode != 0:
                detail = (proc.stderr or proc.stdout or "").strip()
                raise RuntimeError(f"{mod_name} failed ({proc.returncode}): {detail[:400]}")

    return load_catalog()


def open_in_explorer(target: Path) -> None:
    norm = os.path.normpath(str(target))
    if sys.platform == "win32":
        if target.is_file():
            subprocess.Popen(["explorer.exe", "/select,", norm])
        else:
            subprocess.Popen(["explorer.exe", norm])
    elif sys.platform == "darwin":
        args = ["open", "-R", norm] if target.is_file() else ["open", norm]
        subprocess.Popen(args)
    else:
        folder = str(target.parent if target.is_file() else target)
        subprocess.Popen(["xdg-open", folder])


class AssetHubHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        pass

    def _add_cors(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, HEAD, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(
        self,
        payload: Any,
        status: HTTPStatus = HTTPStatus.OK,
        head_only: bool = False,
    ) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self._add_cors()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        if not head_only:
            self.wfile.write(body)

    def _send_file(
        self,
        path: Path,
        head_only: bool = False,
        cache_control: str = "no-cache",
        cors: bool = False,
    ) -> None:
        if not path.is_file():
            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND, head_only)
            return
        size = path.stat().st_size
        self.send_response(HTTPStatus.OK)
        if cors:
            self._add_cors()
        self.send_header("Content-Type", guess_mime(path))
        self.send_header("Content-Length", str(size))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Cache-Control", cache_control)
        self.end_headers()
        if head_only:
            return
        with path.open("rb") as fh:
            while chunk := fh.read(512 * 1024):
                try:
                    self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    break

    def _read_json_body(self, max_bytes: int = MAX_THUMB_BODY_BYTES) -> dict[str, Any]:
        raw_len = self.headers.get("Content-Length", "0")
        try:
            length = int(raw_len)
        except ValueError as exc:
            raise ValueError("Invalid Content-Length") from exc
        if length < 0 or length > max_bytes:
            raise ValueError("Request body too large")
        if length == 0:
            return {}
        raw = self.rfile.read(length)
        parsed = json.loads(raw.decode("utf-8"))
        if not isinstance(parsed, dict):
            raise ValueError("JSON object required")
        return parsed

    def do_OPTIONS(self) -> None:
        self.send_response(HTTPStatus.NO_CONTENT)
        self._add_cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_HEAD(self) -> None:
        self._handle_get(head_only=True)

    def do_GET(self) -> None:
        self._handle_get(head_only=False)

    def _handle_get(self, head_only: bool) -> None:
        req = urllib.parse.urlsplit(self.path).path

        if req in ("/", "/index.html"):
            self._send_file(WEB_DIR / "index.html", head_only)
            return

        if req == "/api/catalog":
            self._send_json(load_catalog(), HTTPStatus.OK, head_only)
            return

        if req.startswith("/api/thumb/"):
            raw_name = urllib.parse.unquote(req[len("/api/thumb/") :])
            if "/" in raw_name or "\\" in raw_name or not raw_name:
                self._send_json({"error": "Invalid filename"}, HTTPStatus.BAD_REQUEST, head_only)
                return
            target = safe_join(THUMBS_DIR, raw_name)
            if target is None:
                self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND, head_only)
                return
            self._send_file(target, head_only, cache_control="no-cache", cors=True)
            return

        if req.startswith("/api/asset-files/"):
            asset_id = urllib.parse.unquote(req[len("/api/asset-files/") :]).strip("/")
            catalog = load_catalog()
            asset = find_asset(catalog, asset_id)
            if asset is None:
                self._send_json({"error": "Asset not found"}, HTTPStatus.NOT_FOUND, head_only)
                return
            self._send_json({"files": list_asset_files(asset)}, HTTPStatus.OK, head_only)
            return

        if req.startswith("/api/asset-file/"):
            rest = req[len("/api/asset-file/") :]
            if "/" not in rest:
                self._send_json({"error": "Missing file path"}, HTTPStatus.BAD_REQUEST, head_only)
                return
            raw_id, rel_path = rest.split("/", 1)
            asset_id = urllib.parse.unquote(raw_id)
            catalog = load_catalog()
            asset = find_asset(catalog, asset_id)
            if asset is None:
                self._send_json({"error": "Asset not found"}, HTTPStatus.NOT_FOUND, head_only)
                return
            target = resolve_asset_file(asset, rel_path)
            if target is None:
                self._send_json({"error": "File not found"}, HTTPStatus.NOT_FOUND, head_only)
                return
            self._send_file(target, head_only, cache_control="no-cache", cors=True)
            return

        if req.startswith("/vendor/three/"):
            target = safe_join(THREE_DIR, req[len("/vendor/three/") :])
            if target is None:
                self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND, head_only)
                return
            self._send_file(target, head_only, cache_control="public, max-age=3600", cors=True)
            return

        target = safe_join(WEB_DIR, req.lstrip("/"))
        if target is not None and target.is_file():
            self._send_file(target, head_only)
            return

        self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND, head_only)

    def do_POST(self) -> None:
        req = urllib.parse.urlsplit(self.path).path

        if req == "/api/reindex":
            try:
                catalog = run_reindex()
            except FileNotFoundError as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.NOT_FOUND)
                return
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                return
            self._send_json(catalog, HTTPStatus.OK)
            return

        if req.startswith("/api/thumb/"):
            asset_id = urllib.parse.unquote(req[len("/api/thumb/") :]).strip("/")
            try:
                body = self._read_json_body()
                data_url = str(body.get("data_url", ""))
                result = save_asset_thumbnail(asset_id, data_url)
            except ValueError as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                return
            self._send_json(result, HTTPStatus.OK)
            return

        if req.startswith("/api/open-folder/"):
            asset_id = urllib.parse.unquote(req[len("/api/open-folder/") :]).strip("/")
            catalog = load_catalog()
            asset = find_asset(catalog, asset_id)
            if asset is None:
                self._send_json({"error": "Asset not found"}, HTTPStatus.NOT_FOUND)
                return
            target = resolve_asset_primary(asset)
            if target is None or not target.exists():
                self._send_json({"error": "Path not found"}, HTTPStatus.NOT_FOUND)
                return
            try:
                open_in_explorer(target)
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                return
            self._send_json({"ok": True, "path": str(target)}, HTTPStatus.OK)
            return

        self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)


def create_server(host: str = "127.0.0.1", port: int = 18788) -> ThreadingHTTPServer:
    class ReusableThreadingServer(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    return ReusableThreadingServer((host, port), AssetHubHandler)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="LingTu Visual Asset Hub Server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host")
    parser.add_argument("--port", type=int, default=18788, help="Bind port")
    args = parser.parse_args(argv)

    server = create_server(args.host, args.port)
    actual_port = server.server_address[1]
    print(f"ASSET_HUB_URL=http://{args.host}:{actual_port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
