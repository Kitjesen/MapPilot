"""Closed-loop integration tests for relational search, NBV views, zero-shot priors, absent supports, and local fallback."""

from __future__ import annotations

import math
import queue
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from decision.semantic_navigation.active_viewpoints import MemorySiteHint, score_frontiers_with_memory
from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest
from decision.semantic_navigation.scene_memory import FrameObject, LandmarkNode, OnlineSceneMemory
from decision.semantic_navigation.verification import TargetVerification, VerificationSample, verification_messages
from memory.spatial.identity import extract_crop_patches, extract_lab_hist
from memory.spatial.visibility import Surface
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from tests.decision.test_incidental_memory import session as session
from tests.decision.test_region_recall import attach, blue, red


def _textured_crop(seed: int, *, colour: tuple[int, int, int], badge: bool = False) -> np.ndarray:
    rng = np.random.default_rng(seed)
    img = np.zeros((72, 56, 3), dtype=np.uint8)
    base = np.array(colour, dtype=np.int16)
    noise = rng.integers(-28, 29, size=(72, 56, 3), dtype=np.int16)
    img[:] = np.clip(base + noise, 0, 255).astype(np.uint8)
    if badge:
        img[18:42, 14:38] = (230, 80, 15)
    return img


def _frame_with_regions(crops: dict[tuple[int, int, int, int], np.ndarray]) -> np.ndarray:
    frame = np.full((180, 240, 3), 24, dtype=np.uint8)
    for (x0, y0, x1, y1), crop in crops.items():
        frame[y0:y1, x0:x1] = crop[: y1 - y0, : x1 - x0]
    return frame


def _surface(pos: tuple[float, float, float]) -> Surface:
    px, py, pz = pos
    pts = np.array(
        [[px + dx, py + dy, pz] for dx in (-0.04, 0.0, 0.04) for dy in (-0.04, 0.04)],
        dtype=np.float64,
    )
    return Surface(pts, np.empty((0, 3), dtype=np.float64), 0.08, observer=(px, py - 1.0, 1.0))


def test_ws1_relational_matching_recall_history_and_anchor_frontiers():
    mem = OnlineSceneMemory()
    desk_a = FrameObject(ObjectTarget("d1", "desk", (1.0, 0.0, 0.72)), 0.96, (10, 90, 220, 175), site="desk_a")
    monitor = FrameObject(ObjectTarget("m1", "monitor", (1.1, 0.25, 0.95)), 0.95, (40, 20, 110, 85), site="monitor_1")
    cup_near = FrameObject(
        ObjectTarget("c1", "cup", (1.12, -0.05, 0.80)), 0.94, (130, 60, 186, 132), colour="red", site="cup_monitor"
    )
    mem.observe_frame([desk_a, monitor, cup_near], None, ts=10.0, sequence=1)
    mem.record_snapshot(
        np.full((180, 240, 3), 50, dtype=np.uint8), 0.0, 0.0, 0.9, 0.0, ts=10.0, sequence=1,
        labels=("desk", "monitor", "cup"), objects=(desk_a.target, monitor.target, cup_near.target),
        regions=(desk_a, monitor, cup_near), changed=True,
    )

    desk_b = FrameObject(ObjectTarget("d2", "desk", (6.0, 0.0, 0.72)), 0.96, (10, 90, 220, 175), site="desk_b")
    cup_far = FrameObject(
        ObjectTarget("c2", "cup", (6.05, 0.05, 0.80)), 0.99, (90, 60, 146, 132), colour="red", site="cup_alone"
    )
    for seq, ts in ((2, 20.0), (3, 21.0)):
        mem.observe_frame([desk_b, cup_far], None, ts=ts, sequence=seq)
        mem.record_snapshot(
            np.full((180, 240, 3), 60, dtype=np.uint8), 5.0, 0.0, 0.9, 0.0, ts=ts, sequence=seq,
            labels=("desk", "cup"), objects=(desk_b.target, cup_far.target),
            regions=(desk_b, cup_far), changed=True,
        )

    ranked_landmarks = mem.matching_sites("显示器旁边的杯子")
    assert [n.site for n in ranked_landmarks] == ["cup_monitor", "cup_alone"]

    hist = mem.location_history("find a cup next to the monitor")
    assert hist[0]["site"] == "cup_monitor" and hist[0]["relation_match"] is True
    assert hist[1]["site"] == "cup_alone" and hist[1]["relation_match"] is False

    recalled = mem.recall("显示器旁边的杯子", relations=True)
    assert recalled["evidence"][0]["site"] == "cup_monitor"
    assert any(r["predicate"] == "next_to" for r in recalled["relations"])

    # When searching with an observed anchor nearby, frontiers near that anchor win via anchor_proximity.
    frontiers = [
        {"x": 8.0, "y": 4.0, "score": 0.68},
        {"x": 1.3, "y": 0.1, "score": 0.60},
    ]
    ranked_f = mem.rank_frontiers_with_memory(frontiers, "显示器旁边的杯子")
    assert ranked_f[0]["x"] == pytest.approx(1.3)
    assert "anchor_proximity" in ranked_f[0].get("memory_reason", "")


def test_ws2_blocked_site_nbv_proposed_in_plan_search_and_observation(session):
    planner, agent, _ = session
    mem = planner.world_memory

    grid = np.ones((24, 24), dtype=np.uint8)
    grid[8, 6:18] = 2  # South wall blocking approach from y=-1.0 toward cup at (0, 0)
    commands = planner._backends.get("nav.commands")
    commands.depth_map = SimpleNamespace(grid=grid, origin=-3.0, res=0.25)

    cup = FrameObject(ObjectTarget("cup_b", "cup", (0.0, 0.0, 0.80)), 0.93, (80, 60, 120, 120), colour="red", site="cup_b")
    mem.observe_frame([cup], None, ts=1.0, sequence=1)
    mem.record_snapshot(
        np.full((180, 240, 3), 40, dtype=np.uint8), 0.0, -1.5, 0.8, math.pi / 2.0,
        ts=1.0, sequence=1, labels=("cup",), objects=(cup.target,), regions=(cup,), changed=True,
    )
    mem.record_snapshot(
        np.full((180, 240, 3), 40, dtype=np.uint8), 0.0, -1.5, 0.8, math.pi / 2.0,
        ts=2.0, sequence=2,
        reviews=({"site": "cup_b", "label": "cup", "state": "blocked", "object_position": [0.0, 0.0, 0.80],
                  "observed_ts": 1.0, "observed_sequence": 1},),
        changed=True,
    )

    plan = agent.plan_search("cup", snapshot_id="snap_01", site="cup_b")
    assert plan["decision"]["action"] == "inspect_alternate_view"
    assert plan["decision"]["requires_authorization"] is True
    assert "proposed_views" in plan and plan["proposed_views"][0]["y"] > 0.0
    assert all(v["requires_authorization"] is True for v in plan["proposed_views"])

    seen_previews: list[tuple[float, float]] = []
    done = threading.Event()

    def _preview(x: float, y: float, z: float):
        seen_previews.append((round(x, 3), round(y, 3)))
        done.set()
        return {"feasible": False, "reason": "stop_after_first_probe"}

    commands.preview_plan = _preview
    robot = PoseStamped(Pose(Vector3(-0.2, 1.4, 0.0), Quaternion.from_yaw(-math.pi / 2.0)), frame_id="map", ts=3.0)
    planner._current_robot_pose = robot
    planner._current_scene_graph = SimpleNamespace(frame_id="map", ts=3.0, get_object_by_id=lambda _id: None)
    planner._latest_observation = SimpleNamespace(source_ts=3.0)
    planner._current_instruction = "find cup"
    target = ObjectTarget("cup_b", "cup", (0.0, 0.0, 0.80), site="cup_b")
    planner._visual_grounded_targets["cup_b"] = target
    request = ObservationRequest(planner._symbolic_llm_instruction_epoch, "find cup", target, robot)
    planner._pending_observation = request
    planner._select_observation_goal(request, _preview)
    assert done.wait(timeout=2.0)
    assert seen_previews[0][1] > 0.25  # Escapes the south blocked side to the +y north side

    # Without 2D occupancy grid, fallback angular-escape sort still escapes blocked direction.
    commands.depth_map = None
    cands = [
        (1.0, PoseStamped(Pose(Vector3(0.0, -1.0, 0.0), Quaternion.from_yaw(0.0)), frame_id="map")),
        (1.0, PoseStamped(Pose(Vector3(0.0, 1.0, 0.0), Quaternion.from_yaw(0.0)), frame_id="map")),
    ]
    ordered = planner._prioritize_observation_candidates(request, cands, (1.0,), None)
    assert ordered[0][1].y > 0.0


def test_ws3_zero_shot_room_priors_and_checked_absent_supports():
    mem = OnlineSceneMemory()
    # Build two inferred rooms ("kitchen" around x=0 vs "bathroom" around x=10) with zero seen cups.
    for tick, (oid, label, x, y) in enumerate((
        ("fridge", "refrigerator", 0.0, 0.2), ("ksink", "sink", 0.5, -0.3),
        ("fridge", "refrigerator", 0.0, 0.2), ("ksink", "sink", 0.5, -0.3),
        ("toilet", "toilet", 10.0, 0.2), ("mirror", "mirror", 10.4, -0.3),
        ("toilet", "toilet", 10.0, 0.2), ("mirror", "mirror", 10.4, -0.3),
    ), 1):
        mem.observe_frame([FrameObject(ObjectTarget(oid, label, (x, y, 0.8)), 0.95, (10, 10, 60, 60), site=f"{oid}_s")], None, ts=float(tick), sequence=tick)

    frontiers = [
        {"x": 10.2, "y": 0.4, "score": 0.62},  # bathroom
        {"x": 0.4, "y": 0.5, "score": 0.60},   # kitchen
    ]
    ranked = mem.rank_frontiers_with_memory(frontiers, "水杯")
    assert ranked[0]["x"] == pytest.approx(0.4)
    assert "room_semantic_prior" in ranked[0].get("memory_reason", "")
    assert "low_prior_room" in ranked[1].get("memory_reason", "")

    # Track support negative observations in location_history & search_since_ts frontier suppression.
    desk_busy = FrameObject(ObjectTarget("db", "desk", (20.0, 0.0, 0.7)), 0.96, (10, 90, 220, 175), site="hall_desk")
    desk_quiet = FrameObject(ObjectTarget("dq", "desk", (30.0, 0.0, 0.7)), 0.96, (10, 90, 220, 175), site="study_desk")
    cup_busy = FrameObject(ObjectTarget("cb", "cup", (20.0, 0.0, 0.8)), 0.95, (90, 50, 130, 100), colour="red", site="cup_hall")
    cup_quiet = FrameObject(ObjectTarget("cq", "cup", (30.0, 0.0, 0.8)), 0.95, (90, 50, 130, 100), colour="red", site="cup_study")

    # cup_hall appeared 3 times, but hall_desk was patrolled 14 more times empty -> low presence rate.
    for k in range(1, 18):
        mem.record_snapshot(
            np.full((180, 240, 3), 30, dtype=np.uint8), 5.0, 5.0, 0.9, 0.0,
            ts=float(100 + k * 2 - 1), sequence=100 + k * 2 - 1, labels=(), regions=(), changed=True,
        )
        regions = (desk_busy, cup_busy) if k <= 3 else (desk_busy,)
        labels = tuple(r.target.label for r in regions)
        mem.record_snapshot(
            np.full((180, 240, 3), 30, dtype=np.uint8), 19.0, 0.0, 0.9, 0.0,
            ts=float(100 + k * 2), sequence=100 + k * 2, labels=labels, regions=regions, changed=True,
        )
    # cup_study was present on both of 2 study_desk visits -> higher Bayesian rate (3/5 vs 4/20).
    for k in (1, 2):
        mem.record_snapshot(
            np.full((180, 240, 3), 30, dtype=np.uint8), 5.0, 5.0, 0.9, 0.0,
            ts=float(200 + k * 2 - 1), sequence=200 + k * 2 - 1, labels=(), regions=(), changed=True,
        )
        mem.record_snapshot(
            np.full((180, 240, 3), 30, dtype=np.uint8), 29.0, 0.0, 0.9, 0.0,
            ts=float(200 + k * 2), sequence=200 + k * 2, labels=("desk", "cup"), regions=(desk_quiet, cup_quiet), changed=True,
        )

    hist = mem.location_history("cup")
    assert hist[0]["site"] == "cup_study"
    assert hist[1]["site"] == "cup_hall"
    assert hist[1]["support"]["absent_visits"] == 14
    assert hist[1]["support"]["presence_rate"] < 0.25

    # If the current search already checked desk_quiet after t=300 and saw no cup, suppress frontiers near it.
    mem.record_snapshot(
        np.full((180, 240, 3), 30, dtype=np.uint8), 5.0, 5.0, 0.9, 0.0,
        ts=304.0, sequence=304, labels=(), regions=(), changed=True,
    )
    mem.observe_frame([desk_quiet], None, ts=305.0, sequence=305)
    mem.record_snapshot(
        np.full((180, 240, 3), 30, dtype=np.uint8), 29.0, 0.0, 0.9, 0.0,
        ts=305.0, sequence=305, labels=("desk",), regions=(desk_quiet,), changed=True,
    )
    f_search = [
        {"x": 30.1, "y": 0.1, "score": 0.70},
        {"x": 40.0, "y": 0.0, "score": 0.55},
    ]
    ranked_search = mem.rank_frontiers_with_memory(f_search, "cup", search_since_ts=300.0)
    assert any("checked_absent_support" in r.get("memory_reason", "") for r in ranked_search)
    suppressed = next(r for r in ranked_search if r["x"] == pytest.approx(30.1))
    assert suppressed["memory_delta"] < 0.0


def test_ws4_clip_free_local_fallback_hybrid_margin_and_verification_cues(session):
    planner, agent, _ = session
    mem = planner.world_memory

    red_badge = _textured_crop(11, colour=(15, 20, 220), badge=True)
    red_plain = _textured_crop(12, colour=(15, 20, 220), badge=False)
    blue_plain = _textured_crop(13, colour=(220, 20, 15), badge=False)
    box = (40, 40, 96, 112)

    def _add(tick: int, site: str, crop: np.ndarray, colour: str, pos: tuple[float, float, float]):
        obj = FrameObject(
            ObjectTarget(site, "cup", pos),
            0.94,
            box=box,
            surface=_surface(pos),
            colour=colour,
            site=site,
            detail=crop.copy(),
            patches=extract_crop_patches(crop),
            lab_hist=extract_lab_hist(crop),
        )
        mem.record_snapshot(
            _frame_with_regions({box: crop}),
            0.0, -1.0, 0.8, math.pi / 2.0,
            ts=float(tick), sequence=tick, labels=("cup",), objects=(obj.target,), regions=(obj,),
            changed=True,
        )

    # Without vector encoder attached, plan_search still succeeds via local Rust appearance fallback!
    _add(1, "ref_badge", red_badge, "red", (0.0, 0.0, 0.8))
    mem.record_snapshot(
        np.full((180, 240, 3), 24, dtype=np.uint8), 0.0, -1.0, 0.8, math.pi / 2.0,
        ts=2.0, sequence=2,
        reviews=({"site": "ref_badge", "label": "cup", "state": "clear", "object_position": [0.0, 0.0, 0.8],
                  "observed_ts": 1.0, "observed_sequence": 1},),
        changed=True,
    )
    _add(3, "twin_plain", red_plain, "red", (2.0, 0.0, 0.8))
    _add(4, "other_blue", blue_plain, "blue", (4.0, 0.0, 0.8))
    _add(5, "match_badge", red_badge, "red", (6.0, 0.0, 0.8))

    plan = agent.plan_search("cup", snapshot_id="snap_01", site="ref_badge")
    assert plan["image_model"] == "local_appearance_rust"
    assert plan["decision"]["arguments"]["site"] == "match_badge"
    assert plan["candidates"][0]["site"] == "match_badge"

    # Now verify hybrid CLIP + local cues + low-margin disambiguation when CLIP ties twins closely.
    attach(mem)
    mem._vectors.region_features = lambda samples: {
        k: np.array([1.0, 0.0, 0.0], dtype=np.float32) for k in samples
    }
    mem._vectors.image_scores = lambda q, mat: [(i, 0.920 if i % 2 == 0 else 0.925) for i in range(len(mat))]
    ranking = mem.rank_regions("snap_01", "ref_badge", relative="after", allow_local_fallback=True)
    assert ranking["candidates"][0]["site"] == "match_badge"
    assert "appearance_score" in ranking["candidates"][0]

    # Force nearly tied CLIP + empty local cues on twin sites to assert ambiguous_margin triggers hint.
    near_a = _textured_crop(99, colour=(16, 22, 218), badge=True)
    mem2 = OnlineSceneMemory()
    attach(mem2)
    mem2._vectors.region_features = lambda samples: {
        k: np.array([1.0, 0.0, 0.0], dtype=np.float32) for k in samples
    }
    mem2._vectors.image_scores = lambda q, mat: [(i, 0.910 - i * 0.002) for i in range(len(mat))]
    for tick, site, crop in ((1, "orig", near_a), (3, "cand_a", near_a), (4, "cand_b", near_a)):
        obj = FrameObject(ObjectTarget(site, "cup", (float(tick), 0.0, 0.8)), 0.94, box=box, colour="red", site=site, detail=crop.copy())
        mem2.record_snapshot(
            _frame_with_regions({box: crop}), 0.0, -1.0, 0.8, 0.0, ts=float(tick), sequence=tick,
            labels=("cup",), objects=(obj.target,), regions=(obj,), changed=True,
        )
    mem2.record_snapshot(
        np.full((180, 240, 3), 24, dtype=np.uint8), 0.0, -1.0, 0.8, 0.0, ts=2.0, sequence=2,
        reviews=({"site": "orig", "label": "cup", "state": "clear", "object_position": [1.0, 0.0, 0.8],
                  "observed_ts": 1.0, "observed_sequence": 1},),
        changed=True,
    )
    amb_rank = mem2.rank_regions("snap_01", "orig", relative="after")
    assert amb_rank["ambiguous_margin"] is True and amb_rank["score_margin"] <= 0.03

    # Verify verification prompt augmentation injects quantitative appearance_evidence & spatial_relations.
    planner._scene_memory = mem
    planner._target_reference = mem.object_reference({"snapshot_id": "snap_01", "site": "ref_badge"})
    live_snap = mem.get_snapshot("snap_05")
    sample = VerificationSample(
        5.0, (6.0, 0.0, 0.8), (6.0, -1.0, 0.8), box, _frame_with_regions({box: red_badge}),
        snapshot_id=live_snap.snapshot_id, site="match_badge",
    )
    target = ObjectTarget("cup_v", "cup", (6.0, 0.0, 0.8), site="match_badge")
    tv = TargetVerification("t1", 1, "find red cup", target, 4.0, time.monotonic() + 10.0)
    app_ev, rels = planner._verification_memory_context(tv, sample)
    assert app_ev is not None and app_ev["color_sim"] > 0.9 and app_ev["patch_mnn_sim"] > 0.9
    msgs = planner._augment_verification_messages(
        verification_messages("find red cup", target, sample, reference_url=planner._target_reference.image_url),
        tv,
        sample,
        appearance_evidence=app_ev,
        spatial_relations=[{"predicate": "next_to", "subject": "cup", "object": "monitor"}],
    )
    assert "appearance_evidence" in msgs[1]["content"][0]["text"]
    assert "spatial_relations" in msgs[1]["content"][0]["text"]


def test_rust_py_frontier_extension_exact_parity(monkeypatch):
    frontiers = [
        {"x": 4.2, "y": 0.1, "score": 0.60},
        {"x": 8.1, "y": 0.0, "score": 0.70},
        {"x": 0.2, "y": 10.0, "score": 0.62},
    ]
    hints = [
        MemorySiteHint("h1", "cup", (0.0, 0.0, 0.8), "clear", 5.0),
    ]
    kwargs = dict(
        support_positions=((1.5, 0.0),),
        anchor_positions=((4.0, 0.0),),
        absent_support_positions=((8.0, 0.0),),
        room_priors=(0.21, 0.0, -0.11),
    )
    rs_out = score_frontiers_with_memory(frontiers, hints, "cup", **kwargs)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_out = score_frontiers_with_memory(frontiers, hints, "cup", **kwargs)
    assert rs_out == py_out
