"""Semantic planner docs should not drift back to ROS2-owned runtime wording."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_semantic_planner_readme_describes_pure_module_orchestration() -> None:
    readme = (ROOT / "src" / "decision" / "README.md").read_text(encoding="utf-8")

    assert "Python semantic decision layer" in readme
    assert "The Host assembly creates these Modules" in readme
    assert "Native navigation remains the authority for geometry and motion" in readme
