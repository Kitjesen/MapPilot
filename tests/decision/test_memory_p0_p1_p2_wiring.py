"""Integration tests for P0/P1/P2 wired directly into OnlineSceneMemory."""

from __future__ import annotations

import math

import numpy as np

from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
from tests.decision.test_region_recall import attach as attach_encoder
from tests.decision.test_region_recall import blue, record, red
from tests.decision.test_scene_changes import reopen


def _solid_frame(colour: tuple[int, int, int] = (40, 40, 180)) -> np.ndarray:
    return np.full((240, 320, 3), colour, dtype=np.uint8)


def _obj(
    site: str,
    label: str,
    pos: tuple[float, float, float],
    *,
    colour: str = "",
    box: tuple[int, int, int, int] = (40, 40, 100, 120),
) -> FrameObject:
    return FrameObject(ObjectTarget("", label, pos), 0.95, box=box, colour=colour, site=site)


# P1 live relations capture support/direction by viewpoint, retract on clear, and survive SQLite restart.
def test_p1_relations_lifecycle_and_restart(tmp_path):
    planner, writer = reopen(tmp_path, "rel-session")
    try:
        mem = planner.world_memory
        desk = _obj("site_desk", "desk", (0.0, 0.0, 0.71), box=(10, 120, 300, 220))
        cup_l = _obj("site_cup_l", "cup", (-0.14, 0.02, 0.81), colour="red", box=(60, 80, 110, 130))
        cup_r = _obj("site_cup_r", "cup", (0.24, 0.02, 0.81), colour="red", box=(190, 80, 240, 130))

        mem.record_snapshot(
            _solid_frame(),
            0.0,
            -1.0,
            1.1,
            math.pi / 2.0,
            labels=("desk", "cup"),
            ts=100.0,
            sequence=1,
            objects=(desk.target, cup_l.target, cup_r.target),
            regions=(desk, cup_l, cup_r),
            changed=True,
        )
        mem.record_snapshot(
            _solid_frame(),
            0.0,
            1.0,
            1.1,
            -math.pi / 2.0,
            labels=("desk", "cup"),
            ts=110.0,
            sequence=2,
            objects=(desk.target, cup_l.target, cup_r.target),
            regions=(desk, cup_l, cup_r),
            changed=True,
        )

        on_now = mem.query_relations(site="site_cup_l", predicate="on", active_only=True)
        assert any(r["object_site"] == "site_desk" for r in on_now)
        front = [
            r["predicate"]
            for r in mem.query_relations(site="site_cup_l")
            if r["object_site"] == "site_cup_r" and (r["viewpoint_yaw"] or 0.0) > 0
        ]
        back = [
            r["predicate"]
            for r in mem.query_relations(site="site_cup_l")
            if r["object_site"] == "site_cup_r" and (r["viewpoint_yaw"] or 0.0) < 0
        ]
        assert front == ["left_of"]
        assert back == ["right_of"]

        clear_review = (
            {
                "label": "cup",
                "object_position": list(cup_l.target.position),
                "observed_ts": 110.0,
                "observed_sequence": 2,
                "state": "clear",
                "samples": {"through": 25},
                "site": "site_cup_l",
                "colour": "red",
                "box": [60, 80, 110, 130],
            },
        )
        mem.record_snapshot(
            _solid_frame((90, 90, 90)),
            0.0,
            -1.0,
            1.1,
            math.pi / 2.0,
            labels=(),
            ts=150.0,
            sequence=3,
            reviews=clear_review,
            changed=True,
        )
        assert mem.query_relations(site="site_cup_l", active_only=True) == []
        assert len(mem.query_relations(site="site_cup_l", as_of=120.0, active_only=True)) >= 3
        for i in range(4, 54):
            mem.record_snapshot(_solid_frame(), float(i), 3, 1, 0, ts=150.0 + i, sequence=i, changed=True)
    finally:
        planner.stop()
        writer.stop()

    reopened, writer = reopen(tmp_path, "rel-reopen")
    try:
        mem = reopened.world_memory
        assert mem.query_relations(site="site_cup_l", active_only=True) == []
        hist = mem.query_relations(site="site_cup_l", as_of=120.0, active_only=True)
        assert any(r["predicate"] == "on" and r["object_site"] == "site_desk" for r in hist)
        first = mem.query_relations(site="site_cup_l", predicate="on", as_of=105.0)
        assert first[0]["support_snapshots"] == ["snap_01"] and first[0]["last_ts"] == 100.0
        verdict = mem.assess_sites("site_cup_l", "site_cup_r")
        assert verdict["disambiguation"]["co_visible_snapshot_id"] == "snap_01"
        assert not mem.nodes
    finally:
        reopened.stop()
        writer.stop()


def test_before_excludes_future():
    mem = OnlineSceneMemory()
    attach_encoder(mem)
    record(mem, 1, ("shelf", red), ts=100.0)
    record(mem, 2, ("desk", red), ts=110.0)
    record(mem, 3, ("desk", red), ("shelf", red), ts=120.0)
    result = mem.recall("cup", similar_to="snap_02", site="desk", relative="before")
    assert result["views"][0]["identity"]["state"] == "uncertain_lookalike"
    assert mem.assess_sites("desk", "shelf")["state"] == "distinct_co_visible"


# P0 assess_sites enforces epistemic non-overclaiming and _region_recall attaches identity summary.
def test_p0_assess_sites_and_region_identity():
    mem = OnlineSceneMemory()
    attach_encoder(mem)
    record(mem, 1, ("co_l", red), ("co_r", red), ts=100.0)
    record(mem, 2, ("old_r", red), ts=110.0)
    record(mem, 3, ("new_b", blue), ts=120.0)
    record(mem, 4, ("new_r", red), ts=130.0)

    covis = mem.assess_sites("co_l", "co_r")
    assert covis["state"] == "distinct_co_visible"
    assert covis["disambiguation"]["action"] == "show_co_visible_frame"
    assert covis["disambiguation"]["requires_authorization"] is False

    replaced = mem.assess_sites("old_r", "new_b")
    assert replaced["state"] == "distinct_appearance"
    assert not replaced["is_proven"] and replaced["needs_disambiguation"]
    assert replaced["disambiguation"]["action"] == "compare_observations"

    # Record a blocked review on old_r so lookalike comparison recommends an authorized alternate view.
    mem.record_snapshot(
        _solid_frame((80, 80, 80)),
        0.0,
        -1.0,
        1.1,
        math.pi / 2.0,
        labels=(),
        ts=125.0,
        sequence=5,
        reviews=(
            {
                "label": "cup",
                "object_position": [0.0, 0.0, 1.0],
                "observed_ts": 110.0,
                "observed_sequence": 2,
                "state": "blocked",
                "samples": {"blocked": 25},
                "site": "old_r",
                "colour": "red",
                "box": [30, 110, 86, 182],
            },
        ),
        changed=True,
    )
    uncertain = mem.assess_sites("old_r", "new_r")
    assert uncertain["state"] == "uncertain_lookalike"
    assert uncertain["disambiguation"]["action"] == "inspect_alternate_view"
    assert uncertain["disambiguation"]["requires_authorization"] is True
    assert "snap_05" in uncertain["disambiguation"]["blocked_snapshots"]

    page = mem.recall("cup", similar_to="snap_02", site="old_r", relative="after")
    by_site = {v["match"]["site"]: v["identity"] for v in page["views"]}
    assert by_site["new_b"]["state"] == "distinct_appearance"
    assert by_site["new_r"]["state"] == "uncertain_lookalike"


# P2 viewpoints escape blocked history and frontier ranking leverages P1 support relations.
def test_p2_viewpoints_and_frontier_ranking():
    mem = OnlineSceneMemory()
    desk_a = _obj("site_desk_a", "desk", (0.0, 0.0, 0.71))
    cup = _obj("site_cup", "cup", (0.0, 0.0, 0.81), colour="red")
    desk_b = _obj("site_desk_b", "desk", (2.2, 0.0, 0.71))

    mem.record_snapshot(
        _solid_frame(),
        0.0,
        -2.0,
        1.1,
        math.pi / 2.0,
        labels=("desk", "cup"),
        ts=10.0,
        sequence=1,
        objects=(desk_a.target, cup.target),
        regions=(desk_a, cup),
        changed=True,
    )
    mem.record_snapshot(
        _solid_frame(),
        0.0,
        -2.0,
        1.1,
        math.pi / 2.0,
        labels=(),
        ts=20.0,
        sequence=2,
        reviews=(
            {
                "label": "cup",
                "object_position": [0.0, 0.0, 0.81],
                "observed_ts": 10.0,
                "observed_sequence": 1,
                "state": "blocked",
                "samples": {"blocked": 25},
                "site": "site_cup",
                "colour": "red",
                "box": [40, 40, 100, 120],
            },
        ),
        changed=True,
    )

    grid = np.ones((48, 48), dtype=np.uint8)
    wy = int(math.floor((-0.625 - (-6.0)) / 0.25))
    grid[wy, 16:33] = 2
    views = mem.propose_memory_views(
        "site_cup",
        grid,
        -6.0,
        0.25,
        robot_xy=(-1.0, 1.5),
        mark_points_3d=np.array([[-0.03, 0.05, 0.78], [0.03, 0.05, 0.78], [-0.03, 0.05, 0.84], [0.03, 0.05, 0.84]]),
        mark_observer_xyz=np.array([0.0, 0.9, 0.8]),
        radii=(1.5,),
        n_angles=16,
        max_views=3,
    )
    assert len(views) >= 1
    assert views[0]["y"] > 0.5
    assert views[0]["occlusion_escape"] > 0.9
    assert all(v["requires_authorization"] is True for v in views)

    # Clear cup on desk_a and observe desk_b nearby as an active support surface.
    mem.observe_landmark("desk", (2.2, 0.0, 0.71), conf=0.9)
    mem.record_snapshot(
        _solid_frame(),
        0.0,
        -2.0,
        1.1,
        math.pi / 2.0,
        labels=("desk",),
        ts=30.0,
        sequence=3,
        objects=(desk_b.target,),
        regions=(desk_b,),
        reviews=(
            {
                "label": "cup",
                "object_position": [0.0, 0.0, 0.81],
                "observed_ts": 10.0,
                "observed_sequence": 1,
                "state": "clear",
                "samples": {"through": 25},
                "site": "site_cup",
                "colour": "red",
                "box": [40, 40, 100, 120],
            },
        ),
        changed=True,
    )
    ranked = mem.rank_frontiers_with_memory(
        [
            {"id": "f_old", "x": 0.1, "y": 0.1, "score": 0.80},
            {"id": "f_hall", "x": 1.0, "y": 1.15, "score": 0.78},
            {"id": "f_desk_b", "x": 2.2, "y": 0.05, "score": 0.65},
        ],
        "cup",
    )
    assert ranked[0]["id"] == "f_desk_b"
    assert ranked[-1]["id"] == "f_old"
    assert "relocation_near_support" in ranked[0]["memory_reason"]
    assert "refuted_clear_site" in ranked[-1]["memory_reason"]


def _textured_cup_crop(*, badge: bool, shift: int = 0) -> object:
    import cv2
    import numpy as np

    crop = np.full((64, 48, 3), (25, 35, 195), dtype=np.uint8)
    for x in range(0, 48, 8):
        shade = 175 if (x // 8) % 2 == 0 else 210
        crop[:, x : x + 8, 2] = shade
    cv2.ellipse(crop, (24, 10), (16, 4), 0, 0, 360, (20, 20, 30), -1)
    if badge:
        x0 = max(4, min(28, 12 + shift))
        cv2.rectangle(crop, (x0, 24), (x0 + 16, 44), (245, 245, 245), -1)
        cv2.rectangle(crop, (x0 + 3, 27), (x0 + 13, 41), (225, 85, 20), -1)
    return crop


def test_extract_crop_patches_skips_flat_and_separates_marked_cup():
    import numpy as np

    from memory.spatial.identity import extract_crop_patches, patch_mnn_score

    flat = np.full((48, 36, 3), (10, 20, 200), dtype=np.uint8)
    assert extract_crop_patches(flat) is None

    marked_ref = extract_crop_patches(_textured_cup_crop(badge=True, shift=0))
    marked_shifted = extract_crop_patches(_textured_cup_crop(badge=True, shift=2))
    plain = extract_crop_patches(_textured_cup_crop(badge=False))
    assert marked_ref is not None and marked_shifted is not None and plain is not None

    frac_same, sim_same, _ = patch_mnn_score(marked_ref, marked_shifted)
    frac_plain, sim_plain, _ = patch_mnn_score(marked_ref, plain)
    assert sim_same > sim_plain
    assert frac_same >= frac_plain


def test_assess_sites_auto_distractor_and_occluded_mark():
    from dataclasses import replace

    from decision.modules.semantic_planner import SemanticPlannerModule
    from runtime.msgs.geometry import Vector3
    from runtime.msgs.nav import NavigationState
    from runtime.msgs.semantic import Detection3D
    from tests.decision.test_agent_world_harness import _obs_msg

    def frame(ts: float, seq: int, items: list[tuple[int, bool]]) -> object:
        obs = _obs_msg(ts, seq)
        obs.depth.data.fill(2.45)
        dets = []
        for idx, (cx, has_badge) in enumerate(items):
            x, y = cx - 18, 86
            obs.depth.data[y : y + 56, x : x + 36] = 2.0
            crop = _textured_cup_crop(badge=has_badge)
            import cv2

            obs.image.data[y : y + 56, x : x + 36] = cv2.resize(crop, (36, 56))
            dets.append(
                Detection3D(
                    id=f"c-{seq}-{idx}",
                    label="cup",
                    confidence=0.92,
                    position=Vector3(2.0, (160 - cx) / 130.0, 0.87),
                    bbox_2d=[x, y, x + 36, y + 56],
                    ts=ts,
                )
            )
        return replace(
            obs,
            status="positive" if dets else "negative",
            detections=tuple(dets),
            scene_graph=replace(obs.scene_graph, objects=list(dets)),
        )

    def make_planner() -> SemanticPlannerModule:
        m = SemanticPlannerModule(
            product_session_id="test-session",
            visual_search=True,
            scene_graph_max_age_s=0.0,
            persist_scene_memory=False,
            llm_backend="mock",
        )
        m.on_system_modules({})
        m.setup()
        m.navigation_state._deliver(
            NavigationState(boot_id="local", map_id="map-a", map_content_epoch=1, sequence=1)
        )
        return m

    t0 = 500.0
    # Branch 1: marked relocated cup vs co-visible plain distractor -> automatic distractor_sim separates them.
    m1 = make_planner()
    m1.observation._deliver(frame(t0, 1, [(90, True), (230, False)]))
    left_m = min(m1.world_memory.snapshots[0].regions, key=lambda r: r.box[0]).site
    m1.observation._deliver(frame(t0 + 5.0, 2, [(160, True), (230, False)]))
    mid_m = min(m1.world_memory.snapshots[-1].regions, key=lambda r: r.box[0]).site
    verdict_marked = m1.world_memory.assess_sites(left_m, mid_m)
    assert verdict_marked["state"] == "relocated_candidate"
    assert verdict_marked["needs_disambiguation"] is False

    # Branch 2: mark hidden (plain view) at relocated spot -> ambiguous vs distractor -> needs_disambiguation.
    m2 = make_planner()
    m2.observation._deliver(frame(t0, 1, [(90, True), (230, False)]))
    left_o = min(m2.world_memory.snapshots[0].regions, key=lambda r: r.box[0]).site
    m2.observation._deliver(frame(t0 + 5.0, 2, [(160, False), (230, False)]))
    mid_o = min(m2.world_memory.snapshots[-1].regions, key=lambda r: r.box[0]).site
    verdict_occluded = m2.world_memory.assess_sites(left_o, mid_o)
    assert verdict_occluded["state"] != "relocated_candidate"
    assert verdict_occluded["needs_disambiguation"] is True

