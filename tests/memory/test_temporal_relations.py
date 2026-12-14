"""Unit tests for P1 temporal scene relational memory and point-in-time queries."""

from __future__ import annotations

import math

from memory.spatial.relations import (
    LocatedEntity,
    TemporalRelationGraph,
    extract_frame_relations,
)


# Support extraction emits cup on desk and stool under desk without spurious inverse edges.
def test_support_on_and_under():
    desk = LocatedEntity("s_desk", "desk", (2.0, 0.0, 0.725), (1.2, 0.8, 0.05))
    cup = LocatedEntity("s_cup", "cup", (2.1, 0.1, 0.815), (0.09, 0.09, 0.13))
    stool = LocatedEntity("s_stool", "stool", (2.0, -0.2, 0.225), (0.35, 0.35, 0.45))

    rels = extract_frame_relations([desk, cup, stool], "snap_1", 100.0)
    triples = {(r.subject_label, r.predicate, r.object_label) for r in rels}
    assert ("cup", "on", "desk") in triples
    assert ("stool", "under", "desk") in triples
    assert ("desk", "under", "cup") not in triples


# Lateral relations carry viewpoint yaw and flip cleanly under 180-degree camera turnaround.
def test_next_to_and_viewpoint_flip():
    cup = LocatedEntity("s_cup", "cup", (2.0, 0.25, 0.82), (0.09, 0.09, 0.13))
    laptop = LocatedEntity("s_laptop", "laptop", (2.0, -0.20, 0.82), (0.32, 0.22, 0.04))

    front = extract_frame_relations([cup, laptop], "snap_f", 10.0, observer_yaw=0.0)
    back = extract_frame_relations([cup, laptop], "snap_b", 20.0, observer_yaw=math.pi)

    f_preds = {r.predicate: r for r in front if r.subject_site == "s_cup" or r.predicate == "next_to"}
    b_preds = {r.predicate: r for r in back if r.subject_site == "s_cup" or r.predicate == "next_to"}
    assert f_preds["next_to"].viewpoint_yaw is None
    assert "left_of" in f_preds and f_preds["left_of"].viewpoint_yaw == 0.0
    assert "right_of" in b_preds and abs(b_preds["right_of"].viewpoint_yaw - math.pi) < 1e-3


# Cascade retraction ends active edges while keeping point-in-time historical queries intact.
def test_retract_and_as_of_history():
    graph = TemporalRelationGraph()
    desk = LocatedEntity("s_desk", "desk", (2.0, 0.0, 0.375), (1.2, 0.8, 0.75))
    cup = LocatedEntity("s_cup", "cup", (2.1, 0.25, 0.815), (0.09, 0.09, 0.13))
    monitor = LocatedEntity("s_mon", "monitor", (2.1, -0.15, 0.90), (0.50, 0.18, 0.30))

    graph.observe_frame([desk, cup, monitor], "snap_1", 100.0, observer_yaw=0.0)
    ended = graph.retract_site("s_cup", ended_ts=200.0, snapshot_id="snap_2", reason="site_clear")
    assert ended == 3

    # Current active edges for cup are empty, while full history retains end metadata.
    assert graph.query(label="cup", active_only=True) == []
    full = graph.query(label="cup")
    assert len(full) == 3 and all(r.status == "ended" and r.ended_by_snapshot == "snap_2" for r in full)

    # Yesterday's as_of query still sees all three relations active.
    hist = graph.query(label="cup", as_of=150.0, active_only=True)
    assert len(hist) == 3 and all(r.status == "active" and r.ended_ts is None for r in hist)

    restored = TemporalRelationGraph.from_dict(graph.to_dict())
    assert len(restored.query(label="cup")) == 3
