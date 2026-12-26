"""Integration tests for P0/P1/P2 wired directly into OnlineSceneMemory."""

from __future__ import annotations

import math

import numpy as np
import pytest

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


def _make_memory_agent():
    from decision.modules.agent_planner import AgentPlannerModule
    from decision.modules.semantic_planner import SemanticPlannerModule
    from runtime.msgs.nav import NavigationState

    planner = SemanticPlannerModule(
        product_session_id="test-session",
        visual_search=True,
        scene_graph_max_age_s=0.0,
        persist_scene_memory=False,
        llm_backend="mock",
    )
    planner.on_system_modules({})
    planner.setup()
    planner.navigation_state._deliver(
        NavigationState(boot_id="local", map_id="map-a", map_content_epoch=1, sequence=1)
    )
    agent = AgentPlannerModule(llm_backend="mock", persist_conversations=False)
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()
    return planner, agent


# P1 relations are exposed through AgentPlanner._tool_query_memory with historical as_of slicing.
def test_query_memory_relations_as_of():
    planner, agent = _make_memory_agent()
    mem = planner.world_memory
    desk = _obj("site_desk", "desk", (0.0, 0.0, 0.71), box=(10, 120, 300, 220))
    cup_l = _obj("site_cup_l", "cup", (-0.14, 0.02, 0.81), colour="red", box=(60, 80, 110, 130))
    cup_r = _obj("site_cup_r", "cup", (0.24, 0.02, 0.81), colour="red", box=(190, 80, 240, 130))

    mem.record_snapshot(
        _solid_frame(), 0.0, -1.0, 1.1, math.pi / 2.0, labels=("desk", "cup"),
        ts=100.0, sequence=1, objects=(desk.target, cup_l.target, cup_r.target),
        regions=(desk, cup_l, cup_r), changed=True,
    )
    mem.record_snapshot(
        _solid_frame((90, 90, 90)), 0.0, -1.0, 1.1, math.pi / 2.0, labels=(), ts=150.0, sequence=2,
        reviews=({"label": "cup", "object_position": list(cup_l.target.position),
                  "observed_ts": 100.0, "observed_sequence": 1, "state": "clear",
                  "samples": {"through": 25}, "site": "site_cup_l", "colour": "red",
                  "box": [60, 80, 110, 130]},),
        changed=True,
    )

    before = agent._tool_query_memory("杯子", relations=True, as_of=120.0)
    assert any(r["predicate"] == "on" and r["status"] == "active" for r in before["relations"])
    assert any(r["predicate"] == "left_of" and r["status"] == "active" for r in before["relations"])

    after = agent._tool_query_memory(
        "cup", snapshot_id="snap_01", site="site_cup_l", detail=True, relations=True, as_of=160.0,
    )
    assert after["detail"]["site"] == "site_cup_l"
    assert after["relations"]
    assert all(r["status"] == "ended" and r["ended_ts"] == 150.0 for r in after["relations"])


# P0 compare_sightings used by plan_search reflects intermediate clearance and co-visible distractors.
def test_plan_search_pair_clearance_and_patch():
    from dataclasses import replace

    import cv2

    from runtime.msgs.geometry import Vector3
    from runtime.msgs.semantic import Detection3D
    from tests.decision.test_agent_world_harness import _obs_msg

    planner, agent = _make_memory_agent()
    mem = planner.world_memory

    def deliver_cups(ts: float, seq: int, items: list[tuple[int, bool]], *, occlude_old: bool = False):
        obs = _obs_msg(ts, seq)
        obs.depth.data.fill(2.45)
        if occlude_old:
            obs.depth.data[70:160, 60:120] = 1.2
        dets = []
        for idx, (cx, has_badge) in enumerate(items):
            x, y = cx - 18, 86
            obs.depth.data[y : y + 56, x : x + 36] = 2.0
            obs.image.data[y : y + 56, x : x + 36] = cv2.resize(_textured_cup_crop(badge=has_badge), (36, 56))
            dets.append(Detection3D(
                id=f"c-{seq}-{idx}", label="cup", confidence=0.92,
                position=Vector3(2.0, (160 - cx) / 130.0, 0.87),
                bbox_2d=[x, y, x + 36, y + 56], ts=ts,
            ))
        planner.observation._deliver(replace(
            obs, status="positive" if dets else "negative",
            detections=tuple(dets), scene_graph=replace(obs.scene_graph, objects=list(dets)),
        ))

    deliver_cups(200.0, 1, [(90, True), (230, False)])
    old_site = min(mem.snapshots[0].regions, key=lambda r: r.box[0]).site

    # Without a clear review at old_site, two separate sightings stay uncertain_lookalike.
    deliver_cups(210.0, 2, [(160, True), (230, False)], occlude_old=True)
    other_site = min(mem.snapshots[1].regions, key=lambda r: r.box[0]).site
    without_clear = agent.plan_search(
        "cup", snapshot_id="snap_01", site=old_site, other_snapshot_id="snap_02", other_site=other_site,
    )
    assert without_clear["identity"]["state"] == "uncertain_lookalike"

    # After old_site is cleared before the later sighting, compare_sightings promotes relocated_candidate.
    mem.record_snapshot(
        _solid_frame((85, 85, 85)), 0.0, 0.0, 0.8, 0.0, ts=220.0, sequence=3,
        reviews=({"label": "cup", "object_position": list(mem.snapshots[0].regions[0].target.position),
                  "observed_ts": 200.0, "observed_sequence": 1, "state": "clear",
                  "samples": {"through": 25}, "site": old_site, "colour": "red",
                  "box": [72, 86, 108, 142]},),
        changed=True,
    )
    deliver_cups(230.0, 4, [(160, True), (230, False)])
    new_snap = mem.snapshots[-1]
    new_site = min(new_snap.regions, key=lambda r: r.box[0]).site
    with_clear = agent.plan_search(
        "cup", snapshot_id="snap_01", site=old_site, other_snapshot_id=new_snap.snapshot_id, other_site=new_site,
    )
    assert with_clear["identity"]["state"] == "relocated_candidate"


# P2 _select_search_view ranks live frontiers via memory while preserving cold-start order.
def test_search_view_memory_frontier_ranking():
    from decision.semantic_navigation.search import SearchHistory
    from tests.decision.test_agent_world_harness import _obs_msg

    planner, _ = _make_memory_agent()
    mem = planner.world_memory
    obs = _obs_msg(300.0, 1, rx=-3.0)
    obs.depth.data.fill(2.5)
    planner.observation._deliver(obs)
    planner._current_instruction = "find cup"
    planner._visual_search = False

    candidates = [
        {"x": 0.1, "y": 0.1, "z": 0.0, "yaw": 0.0, "score": 0.80},
        {"x": 2.2, "y": 0.05, "z": 0.0, "yaw": 0.0, "score": 0.65},
    ]

    def run_probe() -> list[tuple[float, float]]:
        tried: list[tuple[float, float]] = []
        search = SearchHistory(
            "find cup",
            planner._symbolic_llm_instruction_epoch,
            planner._navigation_context,
            planner._observation_boundary,
        )
        planner._search = search
        planner._select_search_view(
            search,
            lambda **_: {
                "available": True,
                "boot_id": "local",
                "map_id": "map-a",
                "map_content_epoch": 1,
                "frame_id": "map",
                "frame_epoch": 1,
                "reference_z": 0.0,
                "candidates": candidates,
            },
            lambda x, y, z: tried.append((x, y)) or {"feasible": False, "reason": "probe"},
            {"range_m": 4.0, "horizontal_fov_rad": 1.2},
        )
        return tried

    # Cold start with no cup history keeps native candidate ordering.
    assert run_probe() == [(0.1, 0.1), (2.2, 0.05)]

    # After cup is cleared at (0, 0) and nearby desk_b exists at (2.2, 0), memory promotes desk_b.
    desk_b = _obj("site_desk_b", "desk", (2.2, 0.0, 0.71))
    cup = _obj("site_cup", "cup", (0.0, 0.0, 0.81), colour="red")
    mem.observe_landmark("desk", (2.2, 0.0, 0.71), conf=0.9)
    mem.record_snapshot(
        _solid_frame(), 0.0, -2.0, 1.1, math.pi / 2.0, labels=("cup", "desk"),
        ts=310.0, sequence=2, objects=(cup.target, desk_b.target), regions=(cup, desk_b), changed=True,
    )
    mem.record_snapshot(
        _solid_frame(), 0.0, -2.0, 1.1, math.pi / 2.0, labels=("desk",),
        ts=320.0, sequence=3, objects=(desk_b.target,), regions=(desk_b,),
        reviews=({"label": "cup", "object_position": [0.0, 0.0, 0.81],
                  "observed_ts": 310.0, "observed_sequence": 2, "state": "clear",
                  "samples": {"through": 25}, "site": "site_cup", "colour": "red",
                  "box": [40, 40, 100, 120]},),
        changed=True,
    )
    assert run_probe() == [(2.2, 0.05), (0.1, 0.1)]


# Depth foreground mask isolates textured foreground cups from wildly different backgrounds.
def test_depth_mask_isolates_cup_from_background():
    import cv2

    from memory.spatial.identity import bhattacharyya_sim, patch_mnn_score
    from memory.spatial.visibility import DepthView

    intrinsics = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_pose = np.eye(4, dtype=np.float64)

    def make_view(bg_bgr: tuple[int, int, int]) -> tuple[FrameObject, np.ndarray]:
        bgr = np.full((240, 320, 3), bg_bgr, dtype=np.uint8)
        depth = np.full((240, 320), 4.0, dtype=np.float32)
        depth[90:154, 136:184] = 1.2
        bgr[90:154, 136:184] = _textured_cup_crop(badge=True)
        # Keep peripheral background inside the oversized box so naive unmasked crops diverge.
        obj = FrameObject(ObjectTarget("c", "cup", (0.0, 0.0, 1.2)), 0.95, box=(124, 82, 196, 162), site="c")
        cam = DepthView(depth, 1.0, intrinsics, cam_pose, (0.2, 6.0))
        obj.measure(bgr, cam)
        return obj, bgr[82:162, 124:196]

    obj_white, raw_white = make_view((240, 240, 240))
    obj_green, raw_green = make_view((20, 220, 40))
    assert obj_white.patches is not None and obj_green.patches is not None
    assert obj_white.lab_hist is not None and obj_green.lab_hist is not None

    _, masked_sim, masked_cnt = patch_mnn_score(obj_white.patches, obj_green.patches)
    masked_color = bhattacharyya_sim(obj_white.lab_hist, obj_green.lab_hist)
    assert masked_cnt >= 12 and masked_sim > 0.92
    assert masked_color > 0.90

    from memory.spatial.identity import extract_crop_patches, extract_lab_hist

    unmasked_color = bhattacharyya_sim(extract_lab_hist(raw_white), extract_lab_hist(raw_green))
    assert masked_color > unmasked_color
    _ = cv2


# Multi-view gallery recovers an earlier badge view when the latest view before clearance hid it.
def test_multiview_gallery_recovers_earlier_mark():
    from dataclasses import replace

    import cv2

    from runtime.msgs.geometry import Vector3
    from runtime.msgs.semantic import Detection3D
    from tests.decision.test_agent_world_harness import _obs_msg

    planner, _ = _make_memory_agent()
    mem = planner.world_memory

    def deliver(ts: float, seq: int, cx_mark: int | None, show_badge: bool, cx_plain: int, *, clear_old: bool = False):
        obs = _obs_msg(ts, seq)
        obs.depth.data.fill(3.2)
        if clear_old:
            # Put desk plane behind the cleared left cup while observing from a clean frame.
            obs.depth.data[80:160, 65:125] = 3.2
        dets = []
        items: list[tuple[int, bool]] = []
        if cx_mark is not None:
            items.append((cx_mark, show_badge))
        items.append((cx_plain, False))
        for idx, (cx, badge) in enumerate(items):
            x, y = cx - 18, 86
            obs.depth.data[y : y + 56, x : x + 36] = 1.4
            obs.image.data[y : y + 56, x : x + 36] = cv2.resize(_textured_cup_crop(badge=badge), (36, 56))
            dets.append(Detection3D(
                id=f"g-{seq}-{idx}", label="cup", confidence=0.92,
                position=Vector3(1.4, (160 - cx) / 130.0, 0.87),
                bbox_2d=[x, y, x + 36, y + 56], ts=ts,
            ))
        planner.observation._deliver(replace(
            obs, status="positive", detections=tuple(dets),
            scene_graph=replace(obs.scene_graph, objects=list(dets)),
        ))

    # Site A observed twice: view 1 shows the badge, view 2 sees the plain back at the same site.
    deliver(400.0, 1, 90, True, 240)
    site_a = min(mem.snapshots[0].regions, key=lambda r: r.box[0]).site
    deliver(405.0, 2, 90, False, 240)

    # Clear site A while marked cup appears at middle site B with plain distractor on the right.
    deliver(420.0, 3, 165, True, 240, clear_old=True)
    site_b = min(mem.snapshots[-1].regions, key=lambda r: r.box[0]).site
    verdict = mem.assess_sites(site_a, site_b)
    assert verdict["state"] == "relocated_candidate"

    # Plain lookalike at a separate site C (cx=125) without the badge remains non-relocated and needs disambiguation.
    deliver(430.0, 4, 125, False, 240, clear_old=True)
    site_c = min(mem.snapshots[-1].regions, key=lambda r: r.box[0]).site
    verdict_plain = mem.assess_sites(site_a, site_c)
    assert verdict_plain["state"] != "relocated_candidate"
    assert verdict_plain["needs_disambiguation"] is True


# Closed-loop integration: occlusion -> inspect_alternate_view -> occlusion-escape GoalService dispatch -> clear relation.
def test_closed_loop_occlusion_escape_approval_to_recheck(tmp_path):
    from types import SimpleNamespace

    from decision.modules.agent_planner import AgentPlannerModule
    from decision.modules.semantic_planner import SemanticPlannerModule
    from decision.semantic_navigation.search import SearchHistory
    from nav.services.goals import GoalService
    from runtime.msgs.nav import NavigationState
    from tests.decision.test_agent_world_harness import _HarnessCommands, _obs_msg

    commands = _HarnessCommands()
    goals = GoalService(command_module="nav.commands", product_session_id="test-session")
    goals.on_system_modules({"nav.commands": commands})
    goals.setup()
    planner = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        product_session_id="test-session",
        approach_distance=0.72,
        visual_search=False,
        scene_graph_max_age_s=0.0,
        persist_scene_memory=False,
        llm_backend="mock",
    )
    planner.on_system_modules({"nav.commands": commands, "nav.goals": goals})
    planner.setup()
    import json

    planner.nav_command.subscribe(goals.goal_command._deliver)
    dispatched: list[dict] = []
    planner.nav_command.subscribe(lambda raw: dispatched.append(json.loads(raw)))
    goals.goal_status.subscribe(planner.goal_status._deliver)
    nav_state = NavigationState(boot_id="local", map_id="map-a", map_content_epoch=1, sequence=1)
    goals.navigation_state._deliver(nav_state)
    planner.navigation_state._deliver(nav_state)
    agent = AgentPlannerModule(llm_backend="mock", conversation_db_path=str(tmp_path / "chat.db"))
    agent.on_system_modules({"SemanticPlannerModule": planner})
    agent.setup()

    mem = planner.world_memory
    desk = _obj("site_desk", "desk", (0.0, 0.0, 0.71), box=(10, 120, 300, 220))
    cup = _obj("site_cup", "cup", (0.0, 0.0, 0.81), colour="red", box=(130, 80, 190, 140))

    # 1. South sighting records active 'on' relation and zero motion commands.
    mem.record_snapshot(
        _solid_frame(), 0.0, -1.5, 1.1, math.pi / 2.0, labels=("desk", "cup"),
        ts=100.0, sequence=1, objects=(desk.target, cup.target), regions=(desk, cup), changed=True,
    )
    rel_before = agent._tool_query_memory("cup", relations=True)
    assert any(r["predicate"] == "on" and r["status"] == "active" for r in rel_before["relations"])
    assert not commands.goals

    # 2. South blocked review -> inspect_alternate_view requiring authorization, zero nav commands.
    mem.record_snapshot(
        _solid_frame((80, 80, 80)), 0.0, -1.5, 1.1, math.pi / 2.0, labels=(),
        ts=110.0, sequence=2,
        reviews=({"label": "cup", "object_position": [0.0, 0.0, 0.81],
                  "observed_ts": 100.0, "observed_sequence": 1, "state": "blocked",
                  "samples": {"blocked": 25}, "site": "site_cup", "colour": "red",
                  "box": [130, 80, 190, 140]},),
        changed=True,
    )
    plan = agent.plan_search("cup", snapshot_id="snap_01", site="site_cup")
    assert plan["decision"]["action"] == "inspect_alternate_view"
    assert plan["decision"]["requires_authorization"] is True
    assert not commands.goals

    # 3. Search view selection suppresses blocked south ray (0, -1.2) and dispatches north escape (0, 1.2) via GoalService.
    obs = _obs_msg(120.0, 3, rx=-2.0)
    obs.depth.data.fill(2.5)
    planner.observation._deliver(obs)
    planner._current_instruction = "find cup"
    planner._instruction_owner = "test-owner"
    search = SearchHistory(
        "find cup",
        planner._symbolic_llm_instruction_epoch,
        planner._navigation_context,
        planner._observation_boundary,
    )
    planner._search = search
    planner._select_search_view(
        search,
        lambda **_: {
            "available": True,
            "boot_id": "local",
            "map_id": "map-a",
            "map_content_epoch": 1,
            "frame_id": "map",
            "frame_epoch": 1,
            "reference_z": 0.0,
            "candidates": [
                {"x": 0.0, "y": -1.2, "z": 0.0, "yaw": math.pi / 2.0, "score": 0.90},
                {"x": 0.0, "y": 1.2, "z": 0.0, "yaw": -math.pi / 2.0, "score": 0.70},
            ],
        },
        lambda x, y, z: {"feasible": True, "start_valid": True, "frame_id": "map", "path": [[0.0, 0.0], [x, y]]},
        {"range_m": 4.0, "horizontal_fov_rad": 1.2},
    )
    assert len(commands.goals) == 1
    assert len(dispatched) == 1 and abs(dispatched[0]["y"] - 1.2) < 1e-6
    assert abs(planner._active_goal.pose.y - 1.2) < 1e-6

    # 4. North clear review retracts the 'on' relation cleanly.
    mem.record_snapshot(
        _solid_frame((95, 95, 95)), 0.0, 1.2, 1.1, -math.pi / 2.0, labels=(),
        ts=130.0, sequence=4,
        reviews=({"label": "cup", "object_position": [0.0, 0.0, 0.81],
                  "observed_ts": 100.0, "observed_sequence": 1, "state": "clear",
                  "samples": {"through": 25}, "site": "site_cup", "colour": "red",
                  "box": [130, 80, 190, 140]},),
        changed=True,
    )
    rel_after = agent._tool_query_memory("cup", relations=True)
    assert any(r["predicate"] == "on" and r["status"] == "ended" for r in rel_after["relations"])


def test_rank_frontiers_chinese_alias() -> None:
    """Chinese target aliases like '杯子' must preserve blocked-ray suppression on English 'cup' sites."""
    mem = OnlineSceneMemory()
    mem.bind_context(("b1", "map-a", 1))
    cup = _obj("site_cup", "cup", (0.0, 0.0, 0.81), colour="red", box=(130, 80, 190, 140))
    mem.record_snapshot(
        _solid_frame(), 0.0, -1.5, 1.1, math.pi / 2.0, labels=("cup",),
        ts=100.0, sequence=1, objects=(cup.target,), regions=(cup,), changed=True,
    )
    mem.record_snapshot(
        _solid_frame((80, 80, 80)), 0.0, -1.5, 1.1, math.pi / 2.0, labels=(),
        ts=110.0, sequence=2,
        reviews=({"label": "cup", "object_position": [0.0, 0.0, 0.81],
                  "observed_ts": 100.0, "observed_sequence": 1, "state": "blocked",
                  "samples": {"blocked": 25}, "site": "site_cup", "colour": "red",
                  "box": [130, 80, 190, 140]},),
        changed=True,
    )
    ranked = mem.rank_frontiers_with_memory(
        [
            {"x": 0.0, "y": -1.2, "z": 0.0, "yaw": math.pi / 2.0, "score": 0.90},
            {"x": 0.0, "y": 1.2, "z": 0.0, "yaw": -math.pi / 2.0, "score": 0.70},
        ],
        "杯子",
    )
    assert ranked[0]["y"] == 1.2 and "occlusion_escape_frontier" in ranked[0]["memory_reason"].split(",")
    assert ranked[1]["y"] == -1.2 and "blocked_view_direction" in ranked[1]["memory_reason"].split(",")


def test_relations_chinese_alias_and_mcp_parity() -> None:
    """Chinese label aliases work in query_relations and MCPServerModule.query_memory(..., relations=True)."""
    import json

    from gateway.mcp_server import MCPServerModule

    planner, agent = _make_memory_agent()
    mem = planner.world_memory
    desk = _obj("site_desk", "desk", (0.0, 0.0, 0.71), box=(10, 120, 300, 220))
    cup = _obj("site_cup", "cup", (-0.10, 0.02, 0.81), colour="red", box=(60, 80, 110, 130))

    mem.record_snapshot(
        _solid_frame(), 0.0, -1.0, 1.1, math.pi / 2.0, labels=("desk", "cup"),
        ts=100.0, sequence=1, objects=(desk.target, cup.target),
        regions=(desk, cup), changed=True,
    )
    mem.record_snapshot(
        _solid_frame((90, 90, 90)), 0.0, -1.0, 1.1, math.pi / 2.0, labels=(), ts=120.0, sequence=2,
        reviews=({"label": "cup", "object_position": list(cup.target.position),
                  "observed_ts": 100.0, "observed_sequence": 1, "state": "clear",
                  "samples": {"through": 25}, "site": "site_cup", "colour": "red",
                  "box": [60, 80, 110, 130]},),
        changed=True,
    )

    assert any(r["predicate"] == "on" for r in mem.query_relations(label="杯子"))
    assert any(r["predicate"] == "on" for r in mem.query_relations(label="红杯子"))
    assert any(r["predicate"] == "on" for r in mem.query_relations(label="书桌"))

    mcp = MCPServerModule()
    mcp.on_system_modules({"MCPServerModule": mcp, "SemanticPlannerModule": planner})
    mcp.setup()

    agent_res = agent._tool_query_memory("杯子", relations=True)
    mcp_res = json.loads(mcp.query_memory("杯子", relations=True))
    assert agent_res["relations"] == mcp_res["relations"]
    assert any(r["predicate"] == "on" and r["status"] == "ended" for r in mcp_res["relations"])


# Rust and Python paths match on sample_many, extract_frame_relations, frontier ranking, and as_of relation slicing.
def test_rust_py_kernels_and_incremental_as_of_parity(monkeypatch: pytest.MonkeyPatch) -> None:
    from decision.semantic_navigation.active_viewpoints import MemorySiteHint, score_frontiers_with_memory
    from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
    from memory.spatial.relations import LocatedEntity, extract_frame_relations
    from memory.spatial.visibility import DepthView

    depth = np.full((240, 320), 2.0, dtype=np.float32)
    K = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam = DepthView(depth, 1.0, K, np.eye(4, dtype=np.float64), (0.25, 5.0))
    boxes = [(114, 94, 146, 140), (170, 94, 202, 140)]

    ents = [
        LocatedEntity("s_desk", "desk", (0.0, 0.0, 0.71), (1.0, 0.6, 0.08)),
        LocatedEntity("s_cup_l", "cup", (-0.14, 0.02, 0.81), (0.12, 0.12, 0.12)),
        LocatedEntity("s_cup_r", "cup", (0.24, 0.02, 0.81), (0.12, 0.12, 0.12)),
    ]
    frontiers = [
        {"id": "f_blk", "x": 0.0, "y": -1.2, "score": 0.80},
        {"id": "f_esc", "x": 0.0, "y": 1.2, "score": 0.65},
    ]
    hints = [MemorySiteHint("s_cup", "cup", (0.0, 0.0, 0.8), "blocked", 15.0, blocked_observer_poses=((0.0, -1.5),))]

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_surfs = cam.sample_many(boxes)
    rs_rels = extract_frame_relations(ents, "snap_01", 10.0, observer_yaw=math.pi / 2.0)
    rs_rank = score_frontiers_with_memory(frontiers, hints, "cup", support_positions=((2.0, 0.0),))

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_surfs = cam.sample_many(boxes)
    py_rels = extract_frame_relations(ents, "snap_01", 10.0, observer_yaw=math.pi / 2.0)
    py_rank = score_frontiers_with_memory(frontiers, hints, "cup", support_positions=((2.0, 0.0),))

    for rs_s, py_s in zip(rs_surfs, py_surfs):
        assert rs_s is not None and py_s is not None
        assert np.allclose(rs_s.points, py_s.points, atol=1e-6)
        assert np.allclose(rs_s.nearby, py_s.nearby, atol=1e-6)
        assert abs(rs_s.margin_m - py_s.margin_m) < 1e-6
    assert [r.to_dict() for r in rs_rels] == [r.to_dict() for r in py_rels]
    assert rs_rank == py_rank

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    mem = OnlineSceneMemory()
    mem.bind_context(("b1", "map-a", 1))
    desk = _obj("s_desk", "desk", (0.0, 0.0, 0.71), box=(10, 120, 300, 220))
    cup = _obj("s_cup", "cup", (-0.10, 0.02, 0.81), colour="red", box=(60, 80, 110, 130))
    cup.lab_hist = np.linspace(0.01, 0.05, 48, dtype=np.float32)
    cup.patches = np.ones((4, 10), dtype=np.float32) * 0.25
    restored = FrameObject.from_region(cup.saved_region(with_depth=False))
    assert restored.lab_hist is None and restored.patches is None
    restored_full = FrameObject.from_region(cup.saved_region(with_depth=True))
    assert restored_full.lab_hist is not None and np.allclose(restored_full.lab_hist, cup.lab_hist, atol=1e-3)
    assert restored_full.patches is not None and np.allclose(restored_full.patches, cup.patches, atol=1e-3)

    mem.record_snapshot(_solid_frame(), 0.0, -1.0, 1.1, math.pi / 2.0, labels=("desk", "cup"),
                        ts=100.0, sequence=1, objects=(desk.target, cup.target), regions=(desk, cup), changed=True)
    mem.record_snapshot(_solid_frame(), 0.0, -1.0, 1.1, math.pi / 2.0, labels=("desk", "cup"),
                        ts=110.0, sequence=2, objects=(desk.target, cup.target), regions=(desk, cup), changed=False)
    mem.record_snapshot(_solid_frame((90, 90, 90)), 0.0, -1.0, 1.1, math.pi / 2.0, labels=(), ts=120.0, sequence=3,
                        reviews=({"label": "cup", "object_position": list(cup.target.position),
                                  "observed_ts": 100.0, "observed_sequence": 1, "state": "clear",
                                  "samples": {"through": 25}, "site": "s_cup", "colour": "red",
                                  "box": [60, 80, 110, 130]},),
                        changed=True)
    assert len(mem.query_relations(label="cup")) == 1
    at_105 = mem.query_relations(label="cup", as_of=105.0)[0]
    assert at_105["status"] == "active" and at_105["support_snapshots"] == ["snap_01"] and at_105["last_ts"] == 100.0
    at_120 = mem.query_relations(label="cup", as_of=120.0)[0]
    assert at_120["status"] == "ended" and len(at_120["support_snapshots"]) == 2


# Persist scene baselines across restart so revisiting unchanged room suppresses false transition events and removing objects still triggers object_missing.
def test_surprise_restart_warmup(tmp_path, monkeypatch):
    import numpy as np

    from memory.modules.temporal import TemporalMemoryModule

    db_dir = tmp_path / "mem_warmup"
    img_desk = _solid_frame((60, 120, 180))
    t1 = TemporalMemoryModule(save_dir=str(db_dir))
    t1.start()
    try:
        mem1 = OnlineSceneMemory()
        mem1.use_history(t1, "s1")
        mem1.bind_context(("b1", "map-w", 1))
        mem1.record_snapshot(img_desk, 1.0, 2.0, 0.3, 0.0, labels=("desk", "mug", "lamp"), ts=100.0, sequence=1, changed=True)
        # Reconcile clearing "mug" via review so PlaceNode.labels only has ("desk", "lamp").
        mem1.record_snapshot(
            img_desk, 1.0, 2.0, 0.3, 0.0, labels=("desk", "lamp"), ts=120.0, sequence=2,
            reviews=({"label": "mug", "object_position": [1.2, 2.0, 0.8], "observed_ts": 100.0, "observed_sequence": 1, "state": "clear", "samples": {"through": 25}, "site": "site_mug_w"},),
            changed=True,
        )
        mem1.finish_visit()
    finally:
        t1.stop()

    t2 = TemporalMemoryModule(save_dir=str(db_dir))
    t2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(t2, "s2")
        mem2.bind_context(("b2", "map-w", 1))
        assert len(mem2._surprise._baselines) >= 1

        # Cleared "mug" must not be resurrected from snap_01 into baseline label_probs.
        pid_w = next(iter(mem2._places._nodes))
        assert "mug" not in mem2._surprise._baselines[pid_w].label_probs

        # Revisit same room unchanged: no spurious scene_transition or object_missing.
        ev_count_before = len(mem2.query_events())
        mem2.record_snapshot(img_desk, 1.0, 2.0, 0.3, 0.0, labels=("desk", "lamp"), ts=200.0, sequence=3, changed=True)
        assert len(mem2.query_events()) == ev_count_before

        # Revisit same room with both desk and lamp missing + changed visual frame.
        changed_bgr = np.full((240, 320, 3), 230, dtype=np.uint8)
        mem2.record_snapshot(changed_bgr, 1.0, 2.0, 0.3, 0.0, labels=(), ts=210.0, sequence=4, changed=True)
        events = mem2.query_events()
        assert len(events) > ev_count_before
        assert events[0]["kind"] == "object_missing"

        # Verify query_landmarks attaches site consistently across Rust and Python paths.
        obj = _obj("site_desk_w", "desk", (1.5, 2.0, 0.7))
        mem2.observe_landmark("desk", (1.5, 2.0, 0.7), conf=0.95)
        mem2.observe_landmark("desk", (1.5, 2.0, 0.7), conf=0.95)
        mem2._nodes[-1].site = obj.site
        monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        rs_lm = mem2.query_landmarks("desk")
        monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        py_lm = mem2.query_landmarks("desk")
        assert rs_lm and py_lm
        assert rs_lm[0]["site"] == obj.site == py_lm[0]["site"]
    finally:
        t2.stop()


# Enforce LRU site bounding and radial distortion compensation in LocalSplatMemory.
def test_splat_lru_and_distortion():
    import numpy as np

    from memory.spatial.spatial_recollection import LocalSplatMemory

    splats = LocalSplatMemory(max_sites=3)
    bgr = np.full((60, 80, 3), 150, dtype=np.uint8)
    depth = np.full((60, 80), 2.0, dtype=np.float32)
    k = np.array([[60.0, 0.0, 40.0], [0.0, 60.0, 30.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_t = np.eye(4, dtype=np.float64)

    for idx in range(5):
        splats.ingest_rgbd(f"site_{idx}", bgr, depth, k, cam_t)
    assert len(splats._sites) == 3
    assert list(splats._sites.keys()) == ["site_2", "site_3", "site_4"]

    # Non-finite matrix rejects safely.
    bad_k = k.copy()
    bad_k[0, 0] = float("nan")
    assert splats.ingest_rgbd("bad", bgr, depth, bad_k, cam_t) == 0

    # Non-zero radial distortion shifts peripheral unprojected world surfels.
    s_pinhole = LocalSplatMemory()
    s_dist = LocalSplatMemory()
    s_pinhole.ingest_rgbd("p", bgr, depth, k, cam_t, stride=4)
    s_dist.ingest_rgbd("d", bgr, depth, k, cam_t, stride=4, D=np.array([-0.28, 0.09, 0.0, 0.0, 0.0]))
    span_pin = float(np.ptp(s_pinhole._sites["p"].xyz[:, 0]))
    span_dist = float(np.ptp(s_dist._sites["d"].xyz[:, 0]))
    assert abs(span_dist - span_pin) > 0.05




