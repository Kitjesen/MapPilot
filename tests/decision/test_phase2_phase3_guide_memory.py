"""Unit tests for Phase 2 guide/narration loop and Phase 3 multi-view/support memory."""

from __future__ import annotations

import asyncio
import math
from types import SimpleNamespace

import numpy as np

from decision.modules.agent_planner import AgentPlannerModule
from decision.semantic_navigation.evidence_store import FrameObject, ViewSnapshot
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.narration import NarrationCue, NarrationRouter, TourLedger
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.verification import VerificationSample, verification_messages
from decision.semantic_navigation.world_interface import WorldInterface
from gateway.services.event_handlers import handle_agent_message
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.identity import (
    AZIMUTH_BINS,
    AppearanceCue,
    SitePrototypeBank,
    azimuth_bin,
    extract_crop_patches,
    extract_lab_hist,
)
from memory.storage.temporal_store import TemporalStore
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationState


def _make_hist(values: list[float]) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32)
    return arr / (float(np.linalg.norm(arr)) + 1e-8)


def _make_patches(seed: int, rows: int = 8, cols: int = 12) -> np.ndarray:
    rng = np.random.default_rng(seed)
    mat = rng.standard_normal((rows, cols)).astype(np.float32)
    norms = np.linalg.norm(mat, axis=1, keepdims=True) + 1e-8
    return mat / norms


# Verify trip dedup, time/distance throttling, and QA suspension gates.
def test_tour_ledger():
    ledger = TourLedger(min_interval_s=6.0, min_move_m=1.2)
    ledger.reset("trip-1", "kitchen", 0.0)
    assert ledger.can_emit("room_enter", "room:kitchen:1", (0.0, 0.0), 1.0, priority=2)
    cue = NarrationCue("c1", "room_enter", "已进入茶水间。", "room:kitchen:1", (0.0, 0.0), 1.0, "observed", priority=2)
    ledger.record(cue)
    # Duplicate entity within same trip is blocked.
    assert not ledger.can_emit("room_enter", "room:kitchen:1", (5.0, 0.0), 20.0, priority=2)
    # Time and distance gates block rapid routine narration.
    assert not ledger.can_emit("landmark_near", "chair:1", (0.5, 0.0), 3.0, priority=1)
    assert not ledger.can_emit("landmark_near", "chair:1", (0.5, 0.0), 10.0, priority=1)
    assert ledger.can_emit("landmark_near", "chair:1", (2.0, 0.0), 10.0, priority=1)
    # QA pause blocks routine/pacing cues but lets arrival through.
    ledger.suspend_for_qa()
    assert not ledger.can_emit("escort_wait", "escort_wait", (2.0, 0.0), 12.0, priority=3)
    assert ledger.can_emit("arrival", "kitchen", (2.0, 0.0), 12.0, priority=4)
    ledger.resume_after_qa()
    assert ledger.can_emit("escort_wait", "escort_wait", (2.0, 0.0), 12.0, priority=3)


# Verify epistemic wording, room dedup, and reactive QA without dropping tasks.
def test_narration_router():
    emitted: list[NarrationCue] = []
    router = NarrationRouter(emit_fn=emitted.append, min_interval_s=0.0, min_move_m=0.0)
    router.start_trip("t1", "kitchen", 0.0)
    mem = OnlineSceneMemory()
    mem.remember_place("茶水间", (5.0, 0.0, 0.0), room="kitchen", ts=1.0)
    cues = router.on_step(
        (5.0, 0.0),
        10.0,
        memory=mem,
        recent_reviews=[{"site": "cup_1", "state": "clear", "label": "cup", "snapshot_id": "snap_02"}],
    )
    texts = [c.text for c in cues]
    assert any("茶水间" in t for t in texts)
    assert any("不在原位" in t for t in texts)
    # Same step repeated produces no duplicate cues.
    assert router.on_step((5.0, 0.0), 20.0, memory=mem, recent_reviews=[{"site": "cup_1", "state": "clear", "label": "cup"}]) == []

    # Reactive QA suspends, reads memory, and resumes without dropping task.
    qa = router.answer_reactive_qa("茶水间在哪里", memory=mem)
    assert qa["active_task_preserved"] is True
    assert "茶水间" in qa["answer"]
    assert router.ledger.qa_suspended is False


# Verify 4-stage escort pacing, critic alerts, QA preservation, and arrival framing.
def test_guide_controller():
    mem = OnlineSceneMemory()
    mem._places.upsert_zone("office", (0.0, 0.0), ("desk",), ts=1.0, snapshot_id="s1")
    mem._places.upsert_zone("corridor", (3.0, 0.0), ("doorway",), ts=2.0, snapshot_id="s2")
    mem._places.upsert_zone("kitchen", (6.0, 0.0), ("sink",), ts=3.0, snapshot_id="s3")
    mem.remember_place("咖啡角", (6.0, 0.5, 0.0), room="kitchen", ts=4.0)

    calls: list[tuple[str, tuple]] = []
    router = NarrationRouter(min_interval_s=0.0, min_move_m=0.0)
    guide = GuideController(
        narration_router=router,
        critic=ExecutionCritic(target_recede_m=0.35),
        pause_fn=lambda tid, reason: calls.append(("pause", (tid, reason))),
        resume_fn=lambda tid, reason: calls.append(("resume", (tid, reason))),
        speed_fn=lambda tid, spd, reason: calls.append(("speed", (tid, spd, reason))),
    )
    state = guide.start_guide("带我去咖啡角", mem, (0.0, 0.0, 0.0, 0.0), task_id="nav-42", ts=10.0)
    assert state.anchor.kind == "place"
    assert len(state.waypoints) >= 2

    # Companion slows down -> speed limit lowered.
    r1 = guide.step_escort((1.0, 0.0, 0.0, 0.0), ts=12.0, memory=mem, companion_distance_m=2.4)
    assert r1["pacing_action"] == "set_navigation_speed"
    assert calls[-1] == ("speed", ("nav-42", 0.45, "escort_pace_slow"))

    # Companion lags far behind -> pause_navigation (no raw velocity).
    r2 = guide.step_escort((2.0, 0.0, 0.0, 0.0), ts=14.0, memory=mem, companion_distance_m=4.0)
    assert r2["pacing_action"] == "pause_navigation"
    assert state.paused_for_companion is True
    assert any("等你" in c["text"] for c in r2["cues"])

    # Mid-tour reactive QA preserves task_id and stage.
    qa = guide.handle_reactive_qa("办公区有什么", memory=mem)
    assert qa["active_task_id"] == "nav-42"
    assert qa["active_task_preserved"] is True
    assert state.qa_turns == 1

    # Companion catches up -> resume_navigation.
    r3 = guide.step_escort((2.1, 0.0, 0.0, 0.0), ts=16.0, memory=mem, companion_distance_m=1.2)
    assert r3["pacing_action"] == "resume_navigation"
    assert state.paused_for_companion is False

    # Synthetic receding step triggers ExecutionCritic alert.
    r4 = guide.step_escort((-1.0, 0.0, 0.0, math.pi), ts=25.0, memory=mem, companion_distance_m=1.0)
    assert any(a["kind"] in {"target_receding", "target_passed"} for a in r4["alerts"])

    # Arrival pose framing faces target.
    arr_pose = guide.compute_arrival_pose((5.0, 0.5, 0.0, math.pi), (6.0, 0.5, 0.0))
    assert abs(arr_pose[3] - 0.0) < 1e-6
    cue = guide.mark_arrived(arr_pose, confirmed=True, ts=30.0)
    assert cue is not None and state.arrival_framed is True and state.stage == "arrived"


# Verify AgentPlanner guide_to execution, narration SSE, voice hook, and support recall.
def test_agent_guide_sse():
    mem = OnlineSceneMemory()
    mem.remember_place("休息室", (4.0, 2.0, 0.0), room="living_room", ts=1.0)
    nav_calls: list[dict] = []

    class _FakePlanner:
        def instruction_revision(self):
            return 1

        def submit_owned_pose(self, pose, instruction, run_id, expected_revision=None):
            nav_calls.append({"x": pose.x, "y": pose.y, "yaw": pose.yaw})
            return {"owned": True, "terminal": True, "success": True, "state": "SUCCEEDED"}

        def owned_instruction_status(self, run_id):
            return {"owned": True, "terminal": True, "success": True, "state": "SUCCEEDED"}

    class _FakeGateway:
        def __init__(self):
            self.events = []
            self.spoken = []
            self._voice_cue_bridge = SimpleNamespace(notify_narration=self.spoken.append)

        def push_event(self, event):
            self.events.append(event)

        def _on_agent_message(self, msg):
            handle_agent_message(self, msg)

    gw = _FakeGateway()
    agent = AgentPlannerModule(llm_backend="mock")
    agent.on_system_modules({"SemanticPlannerModule": _FakePlanner(), "GatewayModule": gw})
    agent._world_tools.get_memory = lambda: mem
    agent._on_robot_pose(PoseStamped(Pose(Vector3(0.0, 0.0, 0.0), Quaternion.from_yaw(0.0)), frame_id="map", ts=5.0))
    run = agent._new_run("带我去休息室")
    raw = asyncio.run(agent._tool_guide_to("带我去休息室", run=run))
    assert "arrived" in raw
    assert nav_calls and abs(nav_calls[-1]["x"] - 4.0) < 1e-3
    assert any(e["type"] == "agent_narration" for e in gw.events)
    assert any("休息室" in s for s in gw.spoken)

    qa = agent.answer_guide_question("休息室在哪里")
    assert qa["active_task_preserved"] is True
    assert "休息室" in qa["answer"]

    # support_surfaces kwarg passes cleanly through _tool_query_memory.
    res = agent._tool_query_memory("keys", support_surfaces=True)
    assert res["source"] == "support_surface_archive"


# Verify 6-bin prototype SQLite persistence and unseen-side NBV authorization.
def test_prototype_bank_nbv(tmp_path):
    db_path = str(tmp_path / "temporal_memory.db")
    store = TemporalStore(db_path)
    bank = SitePrototypeBank()
    p_front = _make_patches(101)
    p_side = _make_patches(202)
    h_red = _make_hist([0.9, 0.1, 0.1, 0.0])

    # Bin 0 (observer west of object) and bin 2 (observer north-east).
    proto0 = bank.observe("cup_a", "cup", (-1.5, 0.0), (0.0, 0.0), AppearanceCue(h_red, p_front, (0.1, 0.1, 0.13), "red"), snapshot_id="snap_01", ts=10.0)
    proto1 = bank.observe("cup_a", "cup", (0.5, 1.5), (0.0, 0.0), AppearanceCue(h_red, p_side, (0.1, 0.1, 0.13), "red"), snapshot_id="snap_02", ts=20.0)
    assert proto0 is not None and proto1 is not None
    assert len(bank.bins_for("cup_a")) == 2
    assert len(bank.unobserved_azimuths("cup_a")) == AZIMUTH_BINS - 2
    assert azimuth_bin((-1.5, 0.0), (0.0, 0.0)) != azimuth_bin((1.5, 0.0), (0.0, 0.0))

    store.save_prototypes("map-1", 1, bank.to_rows())
    store.close()

    reloaded_store = TemporalStore(db_path)
    reloaded = SitePrototypeBank()
    reloaded.load_rows(reloaded_store.load_prototypes("map-1", 1))
    reloaded_store.close()
    assert reloaded.bins_for("cup_a") == bank.bins_for("cup_a")
    assert len(reloaded.cues_for("cup_a")) == 2
    assert np.allclose(reloaded.cues_for("cup_a")[0].patches, p_front, atol=1e-2)

    # Disambiguation viewpoints target unseen side and require authorization.
    mem = OnlineSceneMemory()
    mem._prototypes.load_rows(reloaded.to_rows())
    bgr = np.full((240, 320, 3), 80, dtype=np.uint8)
    obj = FrameObject(
        ObjectTarget("c1", "cup", (0.0, 0.0, 0.8)), 0.9, (120, 80, 180, 160),
        colour="red", site="cup_a", patches=p_front, lab_hist=h_red,
    )
    mem.record_snapshot(bgr, -1.5, 0.0, 0.0, 0.0, ts=10.0, sequence=1, labels=("cup",), objects=(obj.target,), regions=(obj,), changed=True)
    grid = np.ones((40, 40), dtype=np.uint8)
    cands = mem.propose_disambiguation_views("cup_a", grid, -4.0, 0.2, (-1.5, 0.0))
    assert cands and all(c["requires_authorization"] is True for c in cands)
    assert all(c["reason"] == "disambiguate_unseen_side" for c in cands)
    # Best unseen viewpoint should lie away from the already-observed (-1.5, 0.0) direction.
    assert cands[0]["x"] > 0.0


# Verify 640px support-surface crop retention across SQLite restart.
def test_support_hires_recall(tmp_path):
    # Create a 720x480 frame containing a wide desk crop (>320px) with a small yellow patch.
    bgr = np.full((480, 720, 3), 120, dtype=np.uint8)
    bgr[160:400, 120:640] = (100, 140, 180)
    bgr[260:290, 360:390] = (20, 230, 240)  # bright yellow keycard (BGR)
    desk = FrameObject(ObjectTarget("d1", "desk", (0.0, 0.0, 0.72)), 0.95, (120, 160, 640, 400), site="desk_s1")
    FrameObject.measure_many([desk], bgr, None)
    assert desk.detail is not None and max(desk.detail.shape[:2]) == 520

    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.start()
    mem = OnlineSceneMemory()
    mem.use_history(temporal, "s1")
    mem.bind_context(("b1", "map-s", 1))
    mem.record_snapshot(
        bgr, 0.0, -1.5, 0.0, math.pi / 2.0, ts=100.0, sequence=1,
        labels=("desk",), objects=(desk.target,), regions=(desk,), changed=True,
    )
    temporal.stop()

    # Fresh process reload without RAM snapshots.
    temporal2 = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(temporal2, "s2")
        mem2.bind_context(("b2", "map-s", 1))
        result = mem2.recall("yellow keycard", support_surfaces=True)
        assert result["source"] == "support_surface_archive"
        assert len(result["views"]) == 1
        assert result["views"][0]["size"] == [520, 240]
        assert result["views"][0]["crop_source"] == "capture"
        assert len(result["image_data_urls"]) == 1
    finally:
        temporal2.stop()


# Smoke check Lab histogram and patch descriptor extraction helpers.
def test_appearance_helpers():
    img = np.full((64, 64, 3), 90, dtype=np.uint8)
    img[16:48, 16:48] = (20, 40, 200)
    h = extract_lab_hist(img)
    p = extract_crop_patches(img)
    assert h is not None and p is not None and p.ndim == 2


# Verify room, colour, and relation compound ranking in location_history and resolve_target.
def test_target_clarity_rank():
    mem = OnlineSceneMemory()
    mem._places.upsert_zone("office", (0.0, 0.0), ("desk", "monitor"), ts=1.0, snapshot_id="so")
    mem._places.upsert_zone("kitchen", (5.0, 0.0), ("desk", "cup"), ts=2.0, snapshot_id="sk")
    bgr = np.full((240, 320, 3), 90, dtype=np.uint8)
    mon = FrameObject(ObjectTarget("m1", "monitor", (0.35, 0.25, 1.0)), 0.95, (180, 60, 260, 140), site="mon_1")
    red_o = FrameObject(ObjectTarget("cr", "cup", (0.05, 0.05, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_o_r")
    blue_o = FrameObject(ObjectTarget("cb", "cup", (-0.45, 0.05, 0.8)), 0.9, (40, 90, 80, 150), colour="blue", site="cup_o_b")
    red_k = FrameObject(ObjectTarget("ck", "cup", (5.0, 0.0, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_k_r")
    mem.record_snapshot(bgr, 0.0, -1.0, 0.0, math.pi / 2.0, ts=10.0, sequence=1, labels=("monitor", "cup"), objects=(mon.target, red_o.target, blue_o.target), regions=(mon, red_o, blue_o), changed=True)
    mem.record_snapshot(bgr, 5.0, -1.0, 0.0, math.pi / 2.0, ts=20.0, sequence=2, labels=("cup",), objects=(red_k.target,), regions=(red_k,), changed=True)

    r_kit = mem.resolve_target("茶水间红杯")
    assert r_kit["status"] == "resolved_exact" and r_kit["best"]["site"] == "cup_k_r"
    assert r_kit["clarity_score"] >= 0.85

    r_blue = mem.resolve_target("办公室蓝杯")
    assert r_blue["status"] == "resolved_exact" and r_blue["best"]["site"] == "cup_o_b"

    r_rel = mem.resolve_target("办公室显示器旁边的红杯")
    assert r_rel["status"] == "resolved_exact" and r_rel["best"]["site"] == "cup_o_r"

    # Unconstrained query keeps legacy dict keys intact.
    plain = mem.location_history("cup")
    assert all("colour_match" not in row and "room_match" not in row for row in plain)


# Verify ambiguous target stops GuideController before launching motion.
def test_ambiguous_guide_clarify():
    mem = OnlineSceneMemory()
    mem._places.upsert_zone("office", (0.0, 0.0), ("desk",), ts=1.0, snapshot_id="so")
    mem._places.upsert_zone("kitchen", (5.0, 0.0), ("desk",), ts=2.0, snapshot_id="sk")
    bgr = np.full((240, 320, 3), 90, dtype=np.uint8)
    c1 = FrameObject(ObjectTarget("c1", "cup", (0.0, 0.0, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_a")
    c2 = FrameObject(ObjectTarget("c2", "cup", (5.0, 0.0, 0.8)), 0.9, (120, 90, 160, 150), colour="red", site="cup_b")
    mem.record_snapshot(bgr, 0.0, -1.0, 0.0, math.pi / 2.0, ts=10.0, sequence=1, labels=("cup",), objects=(c1.target,), regions=(c1,), changed=True)
    mem.record_snapshot(bgr, 5.0, -1.0, 0.0, math.pi / 2.0, ts=20.0, sequence=2, labels=("cup",), objects=(c2.target,), regions=(c2,), changed=True)

    guide = GuideController()
    anchor = guide.anchor_destination("找红杯", mem, (0.0, -1.5, 0.0, 0.0))
    assert anchor.needs_clarification is True
    assert anchor.status == "ambiguous"
    assert anchor.clarity_score < 0.65
    assert anchor.clarification is not None and len(anchor.clarification["options"]) >= 2

    agent = AgentPlannerModule(llm_backend="mock")
    agent.on_system_modules({})
    agent._world_tools.get_memory = lambda: mem
    run = agent._new_run("找红杯")
    raw = asyncio.run(agent._tool_guide_to("找红杯", run=run))
    assert '"needs_clarification": true' in raw


# Verify WorldInterface.inspect_view upgrades thumbnail zoom to stored capture crop.
def test_inspect_stored_crop(tmp_path):
    bgr = np.full((480, 720, 3), 100, dtype=np.uint8)
    bgr[160:400, 120:640] = (110, 140, 180)
    bgr[260:300, 350:390] = (10, 230, 240)
    desk = FrameObject(ObjectTarget("d1", "desk", (0.0, 0.0, 0.72)), 0.95, (120, 160, 640, 400), site="desk_i1")
    FrameObject.measure_many([desk], bgr, None)

    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.start()
    mem = OnlineSceneMemory()
    mem.use_history(temporal, "s1")
    mem.bind_context(("b1", "map-i", 1))
    snap = mem.record_snapshot(bgr, 0.0, -1.5, 0.0, math.pi / 2.0, ts=50.0, sequence=1, labels=("desk",), objects=(desk.target,), regions=(desk,), changed=True)
    snap_id = snap.snapshot_id
    temporal.stop()

    temporal2 = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(temporal2, "s2")
        mem2.bind_context(("b2", "map-i", 1))
        wi = WorldInterface(lambda: mem2)
        desk_norm = [120 / 720 * 1000, 160 / 480 * 1000, 640 / 720 * 1000, 400 / 480 * 1000]
        panel, meta = wi.inspect_view(None, source=snap_id, bbox_norm=desk_norm)
        assert panel is not None and panel.shape == (240, 640, 3)
        assert meta["crop_source"] == "stored_capture"
        assert meta["source_crop_size"] == [520, 240]
        # Containment check: zooming onto the tiny keycard inside the desk still uses stored capture.
        card_norm = [350 / 720 * 1000, 260 / 480 * 1000, 390 / 720 * 1000, 300 / 480 * 1000]
        panel_card, meta_card = wi.inspect_view(None, source=snap_id, bbox_norm=card_norm)
        assert panel_card is not None and meta_card["crop_source"] == "stored_capture"
        assert meta_card["source_crop_size"] == [520, 240]
        assert max(meta_card["sub_crop_size"]) > 35
    finally:
        temporal2.stop()


# Verify verification_messages draws context reticle, pads/upscales crop, and passes target_spec.
def test_verif_reticle_crop():
    import base64

    import cv2

    bgr = np.full((240, 320, 3), 80, dtype=np.uint8)
    bgr[100:130, 140:170] = (15, 220, 240)
    sample = VerificationSample(10.0, (0.0, 0.0, 0.8), (0.0, -1.0, 1.0), (140, 100, 170, 130), bgr)
    msgs = verification_messages(
        "find yellow card on desk",
        ObjectTarget("k1", "keycard", (0.0, 0.0, 0.8)),
        sample,
        pad_ratio=0.18,
        min_crop_dim=224,
        target_spec={"label": "keycard", "colour": "yellow"},
    )
    import json

    payload = json.loads(msgs[1]["content"][0]["text"])
    assert payload["target_spec"] == {"label": "keycard", "colour": "yellow"}
    ctx_raw = base64.b64decode(msgs[1]["content"][1]["image_url"]["url"].split(",", 1)[1])
    crop_raw = base64.b64decode(msgs[1]["content"][2]["image_url"]["url"].split(",", 1)[1])
    ctx = cv2.imdecode(np.frombuffer(ctx_raw, np.uint8), cv2.IMREAD_COLOR)
    crop = cv2.imdecode(np.frombuffer(crop_raw, np.uint8), cv2.IMREAD_COLOR)
    assert ctx is not None and float(np.mean(np.abs(ctx.astype(np.float32) - bgr.astype(np.float32)))) > 0.2
    assert crop is not None and max(crop.shape[:2]) >= 224
