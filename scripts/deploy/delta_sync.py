#!/usr/bin/env python3
"""Incremental SHA1 delta sync for LingTu source and Web builds over SSH."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import shlex
import subprocess
import sys
import tarfile
import time
from pathlib import Path

SOURCE_EXCLUDE_PREFIXES = (
    "sim/",
    "result/",
    "paper/",
    "web/",
    "designs/",
    "research/",
    "datasets/",
    "tests/",
    "third_party/",
    "tools/robot/",
    "tools/calibration/",
    "tools/simstudio/",
    "tools/bench/",
    "tools/datasets/",
    "build/",
    "artifacts/",
    ".git/",
    "docs/assets/",
)
SOURCE_KEEP_PREFIXES = (
    "sim/__init__.py",
    "sim/runtime/qualification/",
)
SOURCE_EXCLUDE_EXACT = {".git", "build", "artifacts", "result", "paper", "web", "tests", "third_party"}
REMOTE_SKIP_DIRS = {
    ".git",
    "build",
    "install",
    "dist",
    "target",
    "artifacts",
    "paper",
    "result",
    "designs",
    "research",
    "datasets",
    "tests",
    "third_party",
    "web",
    "node_modules",
    "__pycache__",
    ".pytest_cache",
    ".mypy_cache",
    ".ruff_cache",
}


def _sha1_file(path: Path) -> str:
    h = hashlib.sha1()
    with path.open("rb") as fh:
        while chunk := fh.read(65536):
            h.update(chunk)
    return h.hexdigest()


def _is_source_excluded(rel: str, target_vendor: str | None) -> bool:
    if rel in SOURCE_KEEP_PREFIXES or any(rel.startswith(p) for p in SOURCE_KEEP_PREFIXES if p.endswith("/")):
        return False
    if rel in SOURCE_EXCLUDE_EXACT or any(rel.startswith(p) for p in SOURCE_EXCLUDE_PREFIXES):
        return True
    if target_vendor and rel.startswith("config/robots/"):
        parts = rel.split("/")
        # Exclude only other vendors' 3D mesh trees; keep all robot.yaml/calibration files.
        if len(parts) >= 6 and parts[2] != target_vendor and parts[4] == "description" and parts[5] == "meshes":
            return True
    return False


def _collect_source_files(repo: Path, target_vendor: str | None) -> tuple[dict[str, Path], set[str]]:
    listed = subprocess.run(
        ["git", "-C", str(repo), "ls-files", "-co", "--exclude-standard", "-z"],
        capture_output=True,
        check=True,
    ).stdout
    deleted_raw = subprocess.run(
        ["git", "-C", str(repo), "ls-files", "-d", "-z"],
        capture_output=True,
        check=True,
    ).stdout
    deleted = {p.decode("utf-8").replace("\\", "/") for p in deleted_raw.split(b"\x00") if p}
    files: dict[str, Path] = {}
    for raw in listed.split(b"\x00"):
        if not raw:
            continue
        rel = raw.decode("utf-8").replace("\\", "/")
        if rel in deleted or _is_source_excluded(rel, target_vendor):
            continue
        full = repo / rel
        if full.is_file():
            files[rel] = full
    return files, deleted


def _collect_dir_files(root: Path) -> dict[str, Path]:
    return {
        p.relative_to(root).as_posix(): p
        for p in sorted(root.rglob("*"))
        if p.is_file()
    }


def _build_ssh_base(args: argparse.Namespace) -> list[str]:
    cmd = [
        "ssh",
        "-o", "BatchMode=yes",
        "-o", "StrictHostKeyChecking=accept-new",
        "-o", "IdentitiesOnly=yes",
        "-o", "ConnectTimeout=10",
        "-o", "ServerAliveInterval=10",
        "-o", "ServerAliveCountMax=3",
    ]
    if args.identity:
        cmd.extend(["-i", args.identity])
    if args.host_key_alias:
        cmd.extend(["-o", f"HostKeyAlias={args.host_key_alias}"])
    for opt in args.ssh_opt:
        cmd.extend(shlex.split(opt))
    cmd.append(args.host)
    return cmd


def _query_remote_manifest(ssh_base: list[str], remote_dir: str, skip_repo_dirs: bool) -> dict[str, list]:
    script = (
        "import hashlib, json, os, pathlib, sys; "
        "root = pathlib.Path(sys.argv[1]); "
        "skip = set(json.loads(sys.argv[2])); "
        "skip_repo = bool(int(sys.argv[3])); "
        "out = {}; "
        "\nif root.is_dir():\n"
        "  for dp, dns, fns in os.walk(root):\n"
        "    rel_dir = pathlib.Path(dp).relative_to(root).as_posix()\n"
        "    if skip_repo and rel_dir == '.':\n"
        "      dns[:] = [d for d in dns if d not in skip]\n"
        "    elif skip_repo and rel_dir == 'sim':\n"
        "      dns[:] = [d for d in dns if d == 'runtime']\n"
        "    elif skip_repo and rel_dir == 'sim/runtime':\n"
        "      dns[:] = [d for d in dns if d == 'qualification']\n"
        "    elif skip_repo and rel_dir == 'tools':\n"
        "      dns[:] = [d for d in dns if d not in {'robot', 'calibration', 'simstudio', 'bench', 'datasets'}]\n"
        "    else:\n"
        "      dns[:] = [d for d in dns if d not in {'__pycache__', '.pytest_cache', '.mypy_cache', '.ruff_cache', 'node_modules', 'target'}]\n"
        "    for fn in fns:\n"
        "      p = pathlib.Path(dp) / fn\n"
        "      if not p.is_file(): continue\n"
        "      h = hashlib.sha1()\n"
        "      with p.open('rb') as fh:\n"
        "        for c in iter(lambda: fh.read(65536), b''): h.update(c)\n"
        "      out[p.relative_to(root).as_posix()] = [p.stat().st_size, h.hexdigest()]\n"
        "print(json.dumps(out))"
    )
    skip = sorted(REMOTE_SKIP_DIRS) if skip_repo_dirs else []
    remote_cmd = f"python3 -c {shlex.quote(script)} {shlex.quote(remote_dir)} {shlex.quote(json.dumps(skip))} {1 if skip_repo_dirs else 0}"
    res = subprocess.run([*ssh_base, remote_cmd], capture_output=True, text=True, check=True)
    return json.loads(res.stdout or "{}")


def _stream_delta_tar(
    ssh_base: list[str],
    remote_dir: str,
    changed: list[tuple[str, Path]],
    executable_mode_fn,
) -> float:
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz", compresslevel=3) as tf:
        for rel, full in changed:
            ti = tf.gettarinfo(str(full), arcname=rel)
            ti.mode = executable_mode_fn(rel)
            with full.open("rb") as fh:
                tf.addfile(ti, fh)
    payload = buf.getvalue()
    remote_cmd = f"mkdir -p {shlex.quote(remote_dir)} && tar -xzf - -C {shlex.quote(remote_dir)}"
    subprocess.run([*ssh_base, remote_cmd], input=payload, check=True)
    return len(payload) / 1024.0


def _delete_remote_files(ssh_base: list[str], remote_dir: str, rels: list[str]) -> None:
    if not rels:
        return
    script = (
        "import json, pathlib, sys; "
        "root = pathlib.Path(sys.argv[1]); "
        "rels = json.loads(sys.stdin.read() or '[]'); "
        "[ (root / r).unlink(missing_ok=True) for r in rels ]"
    )
    remote_cmd = f"python3 -c {shlex.quote(script)} {shlex.quote(remote_dir)}"
    subprocess.run([*ssh_base, remote_cmd], input=json.dumps(rels), text=True, check=True)


def _sync_tree(
    ssh_base: list[str],
    local_files: dict[str, Path],
    remote_dir: str,
    candidate_deletes: set[str],
    delete_extraneous: bool,
    mode_fn,
    skip_repo_dirs: bool,
    label: str,
    prune_prefixes: tuple[str, ...] = (),
) -> tuple[int, float]:
    t0 = time.monotonic()
    remote_manifest = _query_remote_manifest(ssh_base, remote_dir, skip_repo_dirs)
    changed: list[tuple[str, Path]] = []
    for rel, full in sorted(local_files.items()):
        meta = remote_manifest.get(rel)
        if meta is None or meta[0] != full.stat().st_size or meta[1] != _sha1_file(full):
            changed.append((rel, full))

    if delete_extraneous:
        to_delete = sorted(set(remote_manifest.keys()) - set(local_files.keys()))
    else:
        stale_in_prefixes = {
            rel
            for rel in remote_manifest
            if rel not in local_files and any(rel.startswith(prefix) for prefix in prune_prefixes)
        }
        to_delete = sorted((candidate_deletes & set(remote_manifest.keys())) | stale_in_prefixes)

    delta_kb = 0.0
    if changed:
        delta_kb = _stream_delta_tar(ssh_base, remote_dir, changed, mode_fn)
    if to_delete:
        _delete_remote_files(ssh_base, remote_dir, to_delete)
    elapsed = time.monotonic() - t0
    print(
        f"MODE={label} CHANGED_FILES={len(changed)} TOTAL_FILES={len(local_files)} "
        f"DELETED_FILES={len(to_delete)} DELTA_KB={delta_kb:.1f} ELAPSED_S={elapsed:.2f}"
    )
    return len(changed), elapsed


def _repack_remote_web_tar(ssh_base: list[str], remote_web_dir: str, remote_web_tar: str) -> float:
    t0 = time.monotonic()
    q_dir = shlex.quote(remote_web_dir)
    q_tar = shlex.quote(remote_web_tar)
    q_parent = shlex.quote(str(Path(remote_web_tar).parent.as_posix()))
    remote_cmd = (
        f"mkdir -p {q_parent} && "
        f"if command -v pigz >/dev/null 2>&1; then "
        f"  tar -C {q_dir} -cf - . | pigz -n -1 > {q_tar}; "
        f"else "
        f"  tar -C {q_dir} -czf {q_tar} .; "
        f"fi && ls -lh {q_tar}"
    )
    subprocess.run([*ssh_base, remote_cmd], check=True)
    return time.monotonic() - t0


def main() -> int:
    parser = argparse.ArgumentParser(description="Incremental SHA1 delta sync to robot over SSH")
    parser.add_argument("--host", required=True, help="SSH target (<user>@<host>)")
    parser.add_argument("--identity", default="", help="SSH private key path")
    parser.add_argument("--host-key-alias", default="", help="SSH HostKeyAlias option")
    parser.add_argument("--ssh-opt", action="append", default=[], help="Extra SSH flags")
    parser.add_argument("--source", type=Path, help="Local repository path")
    parser.add_argument("--remote-dir", default="/home/unitree/lingtu-work", help="Remote repo dir")
    parser.add_argument("--robot", default="", help="Target robot <vendor>/<model> for mesh filter")
    parser.add_argument(
        "--prune-prefixes",
        default="src/,config/,scripts/",
        help="Comma-separated remote prefixes under --remote-dir to prune stale files not in local source (empty disables)",
    )
    parser.add_argument("--web-dist", type=Path, help="Local web/dist path")
    parser.add_argument("--remote-web-dir", default="/home/unitree/lingtu-deploy-web/dist", help="Remote Web staging dir")
    parser.add_argument("--remote-web-tar", default="", help="Optional remote tarball rebuilt with pigz/gzip")
    args = parser.parse_args()

    if not args.source and not args.web_dist:
        parser.error("specify --source and/or --web-dist")

    ssh_base = _build_ssh_base(args)
    target_vendor = args.robot.split("/", 1)[0] if args.robot else None
    prune_prefixes = tuple(p.strip() for p in args.prune_prefixes.split(",") if p.strip())

    if args.source:
        src_files, deleted = _collect_source_files(args.source.resolve(), target_vendor)
        _sync_tree(
            ssh_base,
            src_files,
            args.remote_dir,
            deleted,
            delete_extraneous=False,
            prune_prefixes=prune_prefixes,
            mode_fn=lambda r: 0o755 if (r.endswith(".sh") or r.endswith(".py") or r.startswith("scripts/")) else 0o644,
            skip_repo_dirs=True,
            label="source",
        )

    if args.web_dist:
        web_files = _collect_dir_files(args.web_dist.resolve())
        changed, _ = _sync_tree(
            ssh_base,
            web_files,
            args.remote_web_dir,
            set(),
            delete_extraneous=True,
            prune_prefixes=(),
            mode_fn=lambda _r: 0o644,
            skip_repo_dirs=False,
            label="web",
        )
        if args.remote_web_tar and (changed > 0 or True):
            dt = _repack_remote_web_tar(ssh_base, args.remote_web_dir, args.remote_web_tar)
            print(f"WEB_TAR_REPACK_S={dt:.2f} PATH={args.remote_web_tar}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
