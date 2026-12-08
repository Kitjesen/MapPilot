"""Unit tests for scripts/deploy/delta_sync.py."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
MODULE_PATH = ROOT / "scripts" / "deploy" / "delta_sync.py"


def _load_delta_sync():
    spec = importlib.util.spec_from_file_location("lingtu_delta_sync", MODULE_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_source_exclusions_and_vendor_mesh_filter() -> None:
    ds = _load_delta_sync()
    assert ds._is_source_excluded("sim/worlds/demo.xml", "doso")
    assert not ds._is_source_excluded("sim/__init__.py", "doso")
    assert not ds._is_source_excluded("sim/runtime/qualification/visual_acceptance.py", "doso")
    assert ds._is_source_excluded("config/robots/unitree/go2/description/meshes/leg.stl", "doso")
    assert not ds._is_source_excluded("config/robots/unitree/go2/robot.yaml", "doso")
    assert not ds._is_source_excluded("config/robots/doso/thunder_v4/description/meshes/body.stl", "doso")


def test_shell_path_expands_tilde() -> None:
    ds = _load_delta_sync()
    assert ds._shell_path("~") == '"$HOME"'
    assert ds._shell_path("~/data/inovxio/lingtu") == '"$HOME/"data/inovxio/lingtu'
    assert ds._shell_path("~/dir with spaces/a") == '"$HOME/"\'dir with spaces/a\''
    assert ds._shell_path("/opt/lingtu/web") == "/opt/lingtu/web"


def test_hash_local_files_and_compute_delta(tmp_path: Path) -> None:
    ds = _load_delta_sync()
    kept = tmp_path / "src" / "keep.py"
    changed = tmp_path / "src" / "changed.py"
    added = tmp_path / "config" / "new.yaml"
    kept.parent.mkdir(parents=True)
    added.parent.mkdir(parents=True)
    kept.write_text("same\n", encoding="utf-8")
    changed.write_text("new content\n", encoding="utf-8")
    added.write_text("x: 1\n", encoding="utf-8")

    local_files = {
        "src/keep.py": kept,
        "src/changed.py": changed,
        "config/new.yaml": added,
    }
    local_manifest = ds._hash_local_files(local_files)
    assert set(local_manifest.keys()) == set(local_files.keys())

    remote_manifest = {
        "src/keep.py": list(local_manifest["src/keep.py"]),
        "src/changed.py": [3, "deadbeef"],
        "src/stale.py": [10, "0000"],
        "docs/unpruned.md": [10, "1111"],
        "deleted_tracked.txt": [5, "2222"],
    }
    changed_rels, to_delete = ds._compute_delta(
        local_manifest,
        remote_manifest,
        candidate_deletes={"deleted_tracked.txt", "never_existed.txt"},
        delete_extraneous=False,
        prune_prefixes=("src/", "config/"),
    )
    assert changed_rels == ["config/new.yaml", "src/changed.py"]
    assert to_delete == ["deleted_tracked.txt", "src/stale.py"]


def test_sync_tree_fuses_small_deletes_into_tar_call(tmp_path: Path, monkeypatch) -> None:
    ds = _load_delta_sync()
    f = tmp_path / "src" / "a.py"
    f.parent.mkdir(parents=True)
    f.write_text("print(1)\n", encoding="utf-8")

    monkeypatch.setattr(
        ds,
        "_query_remote_manifest",
        lambda *_args, **_kwargs: {"src/old.py": [4, "abcd"]},
    )
    calls: list[tuple[str, object]] = []

    def fake_stream(_ssh_base, _remote_dir, changed, _mode_fn, inline_deletes=None, dirty_marker=None):
        calls.append(("stream", ([rel for rel, _ in changed], inline_deletes, dirty_marker)))
        return 1.5

    def fake_delete(_ssh_base, _remote_dir, rels, dirty_marker=None):
        calls.append(("delete", (rels, dirty_marker)))

    monkeypatch.setattr(ds, "_stream_delta_tar", fake_stream)
    monkeypatch.setattr(ds, "_delete_remote_files", fake_delete)

    changed_count, deleted_count, _ = ds._sync_tree(
        ["ssh", "bot"],
        {"src/a.py": f},
        "/remote",
        set(),
        delete_extraneous=False,
        mode_fn=lambda _r: 0o644,
        skip_repo_dirs=True,
        label="source",
        prune_prefixes=("src/",),
    )
    assert changed_count == 1
    assert deleted_count == 1
    assert calls == [("stream", (["src/a.py"], ["src/old.py"], None))]


def test_sync_tree_falls_back_to_stdin_delete_for_long_non_ascii_cmd(tmp_path: Path, monkeypatch) -> None:
    ds = _load_delta_sync()
    f = tmp_path / "src" / "a.py"
    f.parent.mkdir(parents=True)
    f.write_text("print(1)\n", encoding="utf-8")

    # Raw char count is well under 8192, but json.dumps \uXXXX escaping pushes the
    # serialized remote command well past MAX_INLINE_REMOTE_CMD_BYTES.
    long_deletes = {f"src/中文路径_{i:02d}_" + ("测试" * 16) + ".py": [1, "aa"] for i in range(40)}
    monkeypatch.setattr(ds, "_query_remote_manifest", lambda *_args, **_kwargs: long_deletes)

    calls: list[tuple[str, object]] = []

    def fake_stream(_ssh_base, _remote_dir, changed, _mode_fn, inline_deletes=None, dirty_marker=None):
        calls.append(("stream", inline_deletes))
        return 1.0

    def fake_delete(_ssh_base, _remote_dir, rels, dirty_marker=None):
        calls.append(("delete", len(rels)))

    monkeypatch.setattr(ds, "_stream_delta_tar", fake_stream)
    monkeypatch.setattr(ds, "_delete_remote_files", fake_delete)

    changed_count, deleted_count, _ = ds._sync_tree(
        ["ssh", "bot"],
        {"src/a.py": f},
        "/remote",
        set(),
        delete_extraneous=False,
        mode_fn=lambda _r: 0o644,
        skip_repo_dirs=True,
        label="source",
        prune_prefixes=("src/",),
    )
    assert changed_count == 1
    assert deleted_count == 40
    assert calls == [("stream", None), ("delete", 40)]


def test_web_delete_only_reports_deleted_count_and_sets_dirty_marker(tmp_path: Path, monkeypatch) -> None:
    ds = _load_delta_sync()
    keep = tmp_path / "index.html"
    keep.write_text("<h1>ok</h1>\n", encoding="utf-8")
    keep_sha = ds._sha1_file(keep)

    monkeypatch.setattr(
        ds,
        "_query_remote_manifest",
        lambda *_args, **_kwargs: {
            "index.html": [keep.stat().st_size, keep_sha],
            "old.js": [12, "deadbeef"],
        },
    )
    deleted_calls: list[tuple[list[str], str | None]] = []

    def fake_delete(_ssh_base, _remote_dir, rels, dirty_marker=None):
        deleted_calls.append((rels, dirty_marker))

    monkeypatch.setattr(ds, "_delete_remote_files", fake_delete)

    changed_count, deleted_count, _ = ds._sync_tree(
        ["ssh", "bot"],
        {"index.html": keep},
        "/remote/web/dist",
        set(),
        delete_extraneous=True,
        mode_fn=lambda _r: 0o644,
        skip_repo_dirs=False,
        label="web",
        dirty_marker="/remote/web/web.tar.gz.dirty",
    )
    assert changed_count == 0
    assert deleted_count == 1
    assert deleted_calls == [(["old.js"], "/remote/web/web.tar.gz.dirty")]


def test_repack_remote_web_tar_checks_marker_and_writes_atomically(monkeypatch) -> None:
    ds = _load_delta_sync()
    captured: list[tuple[list[str], str]] = []

    def fake_run(cmd, **kwargs):
        captured.append((cmd, kwargs.get("input", "")))
        return SimpleNamespace(stdout="SKIPPED\n")

    monkeypatch.setattr(ds.subprocess, "run", fake_run)
    repacked, _ = ds._repack_remote_web_tar(
        ["ssh", "bot"],
        "~/web/dist",
        "~/web/web.tar.gz",
        force=False,
    )
    assert repacked is False
    cmd, script = captured[0]
    assert 'bash -s -- "$HOME/"web/dist "$HOME/"web/web.tar.gz "$HOME/"web/web.tar.gz.dirty 0' == cmd[-1]
    assert "set -euo pipefail" in script
    assert '[ ! -e "$marker" ]' in script
    assert 'mv -f -- "$tmp" "$web_tar"' in script
    assert 'rm -f -- "$marker"' in script
