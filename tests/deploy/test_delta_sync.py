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

    def fake_stream(_ssh_base, _remote_dir, changed, _mode_fn, inline_deletes=None):
        calls.append(("stream", ([rel for rel, _ in changed], inline_deletes)))
        return 1.5

    def fake_delete(_ssh_base, _remote_dir, rels):
        calls.append(("delete", rels))

    monkeypatch.setattr(ds, "_stream_delta_tar", fake_stream)
    monkeypatch.setattr(ds, "_delete_remote_files", fake_delete)

    changed_count, _ = ds._sync_tree(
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
    assert calls == [("stream", (["src/a.py"], ["src/old.py"]))]


def test_repack_remote_web_tar_skips_when_unchanged(monkeypatch) -> None:
    ds = _load_delta_sync()
    captured: list[list[str]] = []

    def fake_run(cmd, **_kwargs):
        captured.append(cmd)
        return SimpleNamespace(stdout="SKIPPED\n")

    monkeypatch.setattr(ds.subprocess, "run", fake_run)
    repacked, _ = ds._repack_remote_web_tar(
        ["ssh", "bot"],
        "/remote/dist",
        "/remote/web.tar.gz",
        force=False,
    )
    assert repacked is False
    assert "if [ -s /remote/web.tar.gz ]; then echo SKIPPED; exit 0; fi;" in captured[0][-1]
