"""Regression tests for rgbd_visual_explore_worker teardown order and report persistence."""

from __future__ import annotations

import json
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import sim.scripts.mujoco.rgbd_visual_explore_worker as worker_mod

pytestmark = [pytest.mark.sim]


def test_finalize_teardown_writes_report_before_engine_and_video_close(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    events: list[str] = []
    monkeypatch.setattr(
        worker_mod,
        "render_semantic_topdown",
        lambda *_a, **_kw: (np.zeros((16, 16, 3), dtype=np.uint8), {}),
    )

    class _FakeMem:
        nodes = {"n1": object()}

        def __init__(self) -> None:
            self.stopped = False

        def list_snapshots(self, limit: int = 200) -> list[object]:
            return [object()]

        def memory_diagnostics(self) -> dict[str, object]:
            events.append("memory_diagnostics")
            return {"visited_room_count": 0 if self.stopped else 4, "ecrom_observations": 565}

    class _FakeCritic:
        def stats(self) -> dict[str, int]:
            return {"alerts": 1}

    class _FakePlanner:
        def __init__(self) -> None:
            self.world_memory = _FakeMem()
            self._execution_critic = _FakeCritic()
            self._route_review_count = 2

        def get_explore_diagnostics(self) -> dict[str, object]:
            events.append("explore_diagnostics")
            return {"phase": "COMPLETED", "cleared": self.world_memory.stopped}

    planner = _FakePlanner()

    class _FakePool:
        def shutdown(self, wait: bool = False, cancel_futures: bool = True) -> None:
            events.append("fv_pool_shutdown")

    class _FakeReader:
        def close(self) -> None:
            events.append("reader_close")

    class _FakeSystem:
        def stop(self) -> None:
            planner.world_memory.stopped = True
            events.append("system_stop")

    class _FakeEngine:
        def close(self) -> None:
            assert (tmp_path / "rgbd-explore-report.json").is_file()
            assert (tmp_path / "final_world_topdown.png").is_file()
            events.append("engine_close")
            raise RuntimeError("simulated slow close")

    class _FakeVideo:
        def release(self) -> None:
            events.append("video_release")

    class _FakeTrace:
        def close(self) -> None:
            events.append("trace_close")

    state: dict[str, object] = {
        "samples": 2,
        "vlm_calls": 1,
        "frontiers_extracted_total": 4,
        "accepted_goals": 1,
        "found_verified": True,
        "model": "clip-vit-b-32",
        "phase": "COMPLETED",
        "target_3d": [14.05, 21.41, 0.29],
        "verification": None,
        "visual_search": None,
        "steps": [{"candidates": [{"semantic_value": 0.85}]}],
        "explore_timeline": [],
        "discovered_targets": [],
        "depth_stats_sum": {
            "valid_fraction": 1.5,
            "hole_fraction": 0.5,
            "edge_fraction": 0.2,
            "glass_fraction": 0.4,
        },
        "depth_stats_glass_n": 2,
    }
    io_state = {"closed": False}

    def _mark_closed() -> None:
        io_state["closed"] = True

    with pytest.raises(RuntimeError, match="simulated slow close"):
        worker_mod._finalize_worker_teardown(
            root=tmp_path,
            report_lock=threading.Lock(),
            io_lock=threading.Lock(),
            state=state,
            planner=planner,
            agent=None,
            agent_run=None,
            latest_pose_xyyaw=(14.0, 20.0, 1.5),
            completed_checkpoints=[],
            fv_pool=_FakePool(),
            reader=_FakeReader(),
            system=_FakeSystem(),
            engine=_FakeEngine(),
            video=_FakeVideo(),
            trace_log=_FakeTrace(),
            mark_io_closed=_mark_closed,
            instruction="find traffic cone",
            agent_mode=False,
            vlm_backend="fast_vision",
            depth_noise="orbbec_355",
            visual_fx=False,
            error=None,
        )

    assert io_state["closed"] is True
    assert events.index("explore_diagnostics") < events.index("system_stop")
    assert events.index("memory_diagnostics") < events.index("system_stop")
    assert events.index("system_stop") < events.index("engine_close")
    assert events.index("engine_close") < events.index("video_release")
    assert events.index("video_release") < events.index("trace_close")

    report = json.loads((tmp_path / "rgbd-explore-report.json").read_text(encoding="utf-8"))
    assert report["found_verified"] is True
    assert report["explore_diagnostics"] == {"phase": "COMPLETED", "cleared": False}
    assert report["memory_diagnostics"]["visited_room_count"] == 4
    assert report["depth_stats"]["glass_fraction"] == 0.2
    assert report["semantic_value_stats"]["max"] == 0.85
    assert isinstance(SimpleNamespace(**report).steps, list)
