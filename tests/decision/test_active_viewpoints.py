"""Unit tests for P2 advisory occlusion-escape viewpoints and memory-guided frontier scoring."""

from __future__ import annotations

import math

import numpy as np
import pytest

from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    estimate_mark_normal,
    propose_inspection_views,
    score_frontiers_with_memory,
)


def _wrap_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


# Plane normal from 3D mark points always orients toward the observing camera.
def test_mark_normal_estimation():
    _yy, xx = np.mgrid[-0.05:0.05:5j, 0.10:0.20:5j]
    zz = np.full_like(xx, 0.82)
    pts = np.column_stack([xx.ravel(), np.full(xx.size, 0.05), zz.ravel()])
    pts[:, 0] = np.linspace(-0.04, 0.04, pts.shape[0])
    pts[:, 2] = 0.78 + np.repeat(np.linspace(0.0, 0.04, 5), 5)

    n_back = estimate_mark_normal(pts, np.array([0.0, 0.90, 0.80]))
    n_front = estimate_mark_normal(pts, np.array([0.0, -0.90, 0.80]))
    assert n_back is not None and n_back[1] > 0.95
    assert n_front is not None and n_front[1] < -0.95


# Rust and Python NBV proposal paths reject wall occlusion, avoid blocked rays, and spread viewpoints.
def test_nbv_rust_py_parity_wall(monkeypatch: pytest.MonkeyPatch):
    rows, cols = 48, 48
    res = 0.25
    origin = -6.0
    grid = np.ones((rows, cols), dtype=np.uint8)
    wy = int(math.floor((-0.625 - origin) / res))
    grid[wy, 16:33] = 2  # wall south of target at (0, 0)

    hint = MemorySiteHint(
        site="s_cup",
        label="cup",
        position=(0.0, 0.0, 0.8),
        state="blocked",
        age_s=30.0,
        blocked_observer_poses=((0.0, -2.0),),
        mark_normal_xy=(0.0, 1.0),
    )

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_cands = propose_inspection_views(grid, origin, res, hint, (-1.0, 1.5), radii=(1.5,), n_angles=16, max_views=4)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_cands = propose_inspection_views(grid, origin, res, hint, (-1.0, 1.5), radii=(1.5,), n_angles=16, max_views=4)

    assert len(rs_cands) == len(py_cands) >= 3
    for rc, pc in zip(rs_cands, py_cands):
        assert rc.x == pc.x and rc.y == pc.y
        assert abs(rc.score - pc.score) < 1e-6
        assert rc.y >= -0.75
        assert rc.requires_authorization is True
    assert rs_cands[0].y > 0.5 and rs_cands[0].occlusion_escape > 0.9 and rs_cands[0].mark_vis > 0.8

    azs = [math.atan2(c.y, c.x) for c in rs_cands]
    for i in range(len(azs)):
        for j in range(i + 1, len(azs)):
            assert _wrap_diff(azs[i], azs[j]) >= math.radians(29.0)


# Frontier reranking suppresses refuted clear sites, rewards relocation halos near support, and prioritizes blocked sites.
def test_frontier_memory_ranking():
    frontiers = [
        {"id": "f_old", "x": 1.0, "y": 1.0, "score": 0.60},
        {"id": "f_reloc", "x": 2.8, "y": 1.1, "score": 0.55},
        {"id": "f_blocked", "x": 6.0, "y": 6.0, "score": 0.50},
    ]
    hints = [
        MemorySiteHint("s_clear", "cup", (1.1, 1.0, 0.8), "clear", 10.0),
        MemorySiteHint("s_blk", "cup", (6.2, 6.0, 0.8), "blocked", 40.0),
    ]
    ranked = score_frontiers_with_memory(
        frontiers,
        hints,
        "cup",
        support_positions=((3.0, 1.2),),
    )
    assert frontiers[0]["score"] == 0.60
    ids = [r["id"] for r in ranked]
    assert ids[0] == "f_reloc"
    assert ids[-1] == "f_old"
    assert "relocation_near_support" in ranked[0]["memory_reason"]
    assert "refuted_clear_site" in ranked[-1]["memory_reason"]
    assert any("uncertain_blocked_site" in r.get("memory_reason", "") for r in ranked)

    corridor_vs_desk = [
        {"id": "f_hall", "x": 1.0, "y": 1.15, "score": 0.78},
        {"id": "f_desk", "x": 2.2, "y": 0.0, "score": 0.65},
    ]
    prioritized = score_frontiers_with_memory(
        corridor_vs_desk,
        [MemorySiteHint("s_clear", "cup", (0.0, 0.0, 0.8), "clear", 10.0)],
        "cup",
        support_positions=((2.3, 0.1),),
    )
    assert prioritized[0]["id"] == "f_desk"
    assert "relocation_near_support" in prioritized[0]["memory_reason"]


# Frontiers aligned with an earlier blocked ray are suppressed in favor of opposite escape rays.
def test_frontier_blocked_ray_suppression_and_escape():
    ranked = score_frontiers_with_memory(
        [
            {"id": "f_south_blocked", "x": 0.0, "y": -1.2, "score": 0.80},
            {"id": "f_north_escape", "x": 0.0, "y": 1.2, "score": 0.65},
        ],
        [
            MemorySiteHint(
                "s_blk",
                "cup",
                (0.0, 0.0, 0.8),
                "blocked",
                20.0,
                blocked_observer_poses=((0.0, -1.5),),
            )
        ],
        "cup",
    )
    assert [r["id"] for r in ranked] == ["f_north_escape", "f_south_blocked"]
    assert "occlusion_escape_frontier" in ranked[0]["memory_reason"]
    assert "blocked_view_direction" in ranked[1]["memory_reason"]
    assert ranked[0]["memory_delta"] > 0.0 and ranked[1]["memory_delta"] < 0.0
