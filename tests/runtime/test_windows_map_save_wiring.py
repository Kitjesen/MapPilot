"""Offline map-save process wiring; no Product or map identity is fabricated."""

from pathlib import Path

from lingtu.assembly.graph import load_runtime_graph, resolve_processes
from lingtu.assembly.graph.processes import ProcessArtifact

ROOT = Path(__file__).resolve().parents[2]


def test_windows_mapd_exposes_existing_query_endpoint():
    graph = load_runtime_graph()
    windows = graph.envs["sim"]["backends"]["mujoco"]["processes"]["map_runtime"]["platforms"]["windows"]
    assert "--disable-query" not in windows["argv"]
    assert windows["argv"][0] == "build/maps-windows/Release/mapd.exe"


def test_resolved_map_command_keeps_query_without_inheriting_shell_pgo(monkeypatch):
    monkeypatch.setattr("lingtu.assembly.graph.processes._host_process_platform", lambda: "windows")
    monkeypatch.setattr(ProcessArtifact, "from_repository_path", classmethod(lambda cls, root, path: cls(str(path))))
    monkeypatch.setenv("LINGTU_PGO_BIN", "unrelated-shell-pgo.exe")
    selected, _, _, _ = resolve_processes("map", "sim", env_config={"backend": "mujoco"})
    command = next(p.command for p in selected if p.name == "map_runtime")
    assert "LINGTU_PGO_BIN" not in dict(command.env)
    assert "--disable-query" not in command.argv


def test_windows_map_save_uses_in_process_optimizer(monkeypatch):
    monkeypatch.setattr("lingtu.assembly.graph.processes._host_process_platform", lambda: "windows")
    monkeypatch.setattr(ProcessArtifact, "from_repository_path", classmethod(lambda cls, root, path: cls(str(path))))
    selected, _, _, _ = resolve_processes("map", "sim", env_config={"backend": "mujoco"})
    command = next(p.command for p in selected if p.name == "map_runtime")
    env = dict(command.env)
    assert env == {"LINGTU_DDS_DOMAIN_ID": "17"}
    assert command.dependencies == ()
    assert "PATH" not in env

    maps_rt_cargo = (ROOT / "src/kernels/maps/maps_rt/Cargo.toml").read_text(encoding="utf-8")
    save_coord = (ROOT / "src/kernels/maps/maps_rt/src/save_coord.rs").read_text(encoding="utf-8")
    assert "lingtu_map_opt_core" in maps_rt_cargo
    assert "lingtu_map_opt_core::pipeline" in save_coord
    assert "LINGTU_PGO_BIN" not in save_coord


def test_linux_map_command_is_unchanged():
    linux = load_runtime_graph().envs["sim"]["backends"]["mujoco"]["processes"]["map_runtime"]["platforms"]["linux"]
    assert linux["argv"] == ["build/maps/mapd", "--domain-id", "231"]
    assert linux["env"] == {"LINGTU_DDS_DOMAIN_ID": "231"}
    assert "dependencies" not in linux
