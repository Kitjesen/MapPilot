"""Repository-wide pytest setup."""

from __future__ import annotations

import asyncio
import itertools
import os
import shutil
import sys
import tempfile
import uuid
import warnings
import zlib
from pathlib import Path

import pytest

_REPO = Path(__file__).resolve().parents[1]
_SIM_DIR = _REPO / "tests" / "sim"
_WINDOWS_BASETEMP_ROOT = "ltp"

for _path in (_REPO, _REPO / "src"):
    value = str(_path)
    if value not in sys.path:
        sys.path.insert(0, value)


class _CompatEventLoopPolicy(asyncio.DefaultEventLoopPolicy):
    """Keep legacy get_event_loop() tests working on newer Python versions."""

    def get_event_loop(self):
        try:
            with warnings.catch_warnings():
                warnings.filterwarnings(
                    "ignore",
                    message="There is no current event loop",
                    category=DeprecationWarning,
                )
                return super().get_event_loop()
        except RuntimeError:
            loop = self.new_event_loop()
            self.set_event_loop(loop)
            return loop


asyncio.set_event_loop_policy(_CompatEventLoopPolicy())


_CREDS_SEQ = itertools.count()


@pytest.fixture(scope="session")
def _session_creds_dir(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return tmp_path_factory.mktemp("lingtu_creds")


@pytest.fixture(autouse=True)
def _isolate_operator_model_connections(
    _session_creds_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Keep host ~/.lingtu/model_connections.json from leaking keys/defaults into tests."""
    if "LINGTU_MODEL_CONNECTIONS_PATH" not in os.environ:
        isolated = _session_creds_dir / f"t{next(_CREDS_SEQ)}" / "model_connections.json"
        monkeypatch.setenv("LINGTU_MODEL_CONNECTIONS_PATH", str(isolated))
    creds = sys.modules.get("decision.llm.provider_credentials")
    if creds is not None:
        creds._ORIGINAL_ENV.clear()


@pytest.fixture
def allow_unbuilt_process_artifacts(monkeypatch: pytest.MonkeyPatch) -> None:
    """Let contract tests compile RunPlans without native build outputs."""

    from lingtu.assembly.graph.processes import ProcessArtifact

    monkeypatch.setattr(
        ProcessArtifact,
        "from_repository_path",
        classmethod(lambda cls, root, path: cls(str(path))),
    )


@pytest.fixture
def mock_nav_stop_confirmation(monkeypatch: pytest.MonkeyPatch):
    """Supply driver confirmation for tests with a fake native nav command client."""
    from lingtu.mode_controller import RuntimeModeController

    wait = RuntimeModeController._wait_for_stop
    monkeypatch.setattr(RuntimeModeController, "_wait_for_stop", lambda self, request_id: None)
    return wait


def _make_windows_basetemp(
    *,
    parent: Path | None = None,
    pid: int | None = None,
    token: str | None = None,
) -> Path:
    """Return a process-unique basetemp that bypasses pytest numbered dirs."""
    root = Path(parent or os.environ.get("PYTEST_DEBUG_TEMPROOT") or tempfile.gettempdir()).joinpath(
        _WINDOWS_BASETEMP_ROOT
    )
    root.mkdir(parents=True, exist_ok=True)
    process_id = pid if pid is not None else os.getpid()
    unique = token or uuid.uuid4().hex
    return root / f"{process_id}-{unique[:12]}"


def _should_assign_windows_basetemp(
    config: pytest.Config,
    *,
    platform: str | None = None,
) -> bool:
    return (
        (platform or sys.platform) == "win32"
        and getattr(config.option, "basetemp", None) is None
        and not hasattr(config, "workerinput")
    )


@pytest.hookimpl(tryfirst=True)
def pytest_configure(config: pytest.Config) -> None:
    """Set a Windows basetemp and prefer Git Bash over WSL stub bash.exe."""
    if sys.platform == "win32":
        git_exe = shutil.which("git")
        if git_exe:
            git_bin = Path(git_exe).resolve().parents[1] / "bin"
            if (git_bin / "bash.exe").exists():
                path_entries = os.environ.get("PATH", "").split(os.pathsep)
                if str(git_bin) not in path_entries[:2]:
                    os.environ["PATH"] = f"{git_bin}{os.pathsep}{os.environ.get('PATH', '')}"
    if _should_assign_windows_basetemp(config):
        config.option.basetemp = _make_windows_basetemp()


def pytest_ignore_collect(collection_path: Path, config: pytest.Config) -> bool | None:
    """Skip collecting tests/sim under `not sim` and skip non-matching CI shard files."""
    if collection_path == _SIM_DIR:
        expr = f" {(getattr(config.option, 'markexpr', '') or '').strip().lower()} "
        if " or " not in expr and " not sim " in expr:
            return True
    count = int(os.environ.get("LINGTU_TEST_SHARD_COUNT", "1"))
    if (
        count > 1
        and collection_path.suffix == ".py"
        and collection_path.name != "conftest.py"
    ):
        index = int(os.environ["LINGTU_TEST_SHARD_INDEX"])
        try:
            rel = collection_path.relative_to(config.rootpath).as_posix()
        except ValueError:
            return None
        if zlib.crc32(rel.encode()) % count != index:
            return True
    return None


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    """Auto-mark tests/sim/* as `sim` and apply optional CI file sharding."""
    for item in items:
        rel_path = item.nodeid.split("::", 1)[0].replace("\\", "/")
        if rel_path.startswith("tests/sim/"):
            item.add_marker(pytest.mark.sim)

    count = int(os.environ.get("LINGTU_TEST_SHARD_COUNT", "1"))
    if count <= 1:
        return
    index = int(os.environ["LINGTU_TEST_SHARD_INDEX"])
    kept: list[pytest.Item] = []
    dropped: list[pytest.Item] = []
    for item in items:
        path = item.nodeid.split("::", 1)[0]
        (kept if zlib.crc32(path.encode()) % count == index else dropped).append(item)
    items[:] = kept
    if dropped:
        config.hook.pytest_deselected(items=dropped)
