"""Per-frame landmark association, RGB-D changes and their effect on recall."""

from __future__ import annotations

import json
import time
from dataclasses import replace

import numpy as np
import pytest

from decision.modules.semantic_planner import SemanticPlannerModule
from runtime.msgs.geometry import Vector3
from runtime.msgs.nav import NavigationState
from runtime.msgs.semantic import Detection3D
from tests.decision.test_agent_world_harness import _obs_msg
from tests.decision.test_agent_world_harness import replay_now as replay_now


@pytest.fixture
def planner():
    module = SemanticPlannerModule(product_session_id="test-session", visual_search=True, llm_backend="mock")
    module.on_system_modules({})
    module.setup()
    module.navigation_state._deliver(NavigationState(boot_id="b", map_id="map-a", map_content_epoch=1, sequence=1))
    try:
        yield module
    finally:
        module.stop()


def desk(ts, seq, *centres, colour=(10, 20, 200), visible=True):
    obs = _obs_msg(ts, seq)
    obs.depth.data.fill(2.45)
    boxes = []
    for centre in centres:
        x, y = centre - 16, 94
        obs.depth.data[y : y + 46, x : x + 32] = 2
        obs.image.data[y : y + 46, x : x + 32] = colour
        boxes.append(
            Detection3D(
                label="cup",
                confidence=0.9,
                position=Vector3(2, (160 - centre) / 130, 0.87),
                bbox_2d=[x, y, x + 32, y + 46],
                ts=ts,
            )
        )
    hits = tuple(boxes) if visible else ()
    return replace(
        obs,
        status="positive" if hits else "negative",
        detections=hits,
        scene_graph=replace(obs.scene_graph, objects=list(hits)),
    )


def test_two_in_one_frame(planner):
    memory = planner.world_memory
    t = time.time() - 0.2
    first = desk(t, 1, 130, 180)
    planner.observation._deliver(first)
    rows = memory.query_landmarks("杯子")
    assert len(rows) == 2
    assert all(r["hits"] == 1 and not r["confirmed"] for r in rows)
    assert sorted(r["y"] for r in rows) == [-0.154, 0.231]
    planner.record_view_snapshot(first)
    planner.record_view_snapshot(first, landmarks=[{"label": "cup", "bbox": [114, 94, 146, 140]}])
    assert [n.hits for n in memory.nodes] == [1, 1]
    assert len(memory.snapshots[0].objects) == 2
    planner.observation._deliver(desk(t + 0.1, 2, 180, 130))
    assert [n.hits for n in memory.nodes] == [2, 2]
    assert len(memory.snapshots) == 1


@pytest.mark.parametrize("order", [(130, 180), (180, 130)])
def test_new_neighbour(planner, order):
    t = time.time() - 0.3
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2, *order))
    rows = planner.world_memory.query_landmarks("cup")
    assert [(r["y"], r["hits"]) for r in rows] == [(0.231, 2), (-0.154, 1)]
    assert [len(s.objects) for s in planner.world_memory.snapshots] == [1, 2]


def test_empty_then_return(planner):
    memory = planner.world_memory
    t = time.time() - 0.35
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2))
    assert not memory.query_landmarks("cup")
    assert not memory.nodes
    answer = memory.recall("杯子")
    assert [r["sequence"] for r in answer["views"]] == [1, 2]
    assert answer["views"][1]["reviews"][0]["state"] == "clear"
    assert answer["views"][1]["reviews"][0]["observed_sequence"] == 1
    assert not answer["views"][1]["label_match"]
    assert answer["views"][0]["objects"][0]["object_position"][1] > 0
    planner.observation._deliver(desk(t + 0.2, 3, 130))
    assert [n.hits for n in memory.nodes] == [1]
    assert [s.sequence for s in memory.snapshots] == [1, 2, 3]


@pytest.mark.parametrize("case", ["blocked", "partial", "unknown", "surface", "unresolved"])
def test_incomplete_review(planner, case):
    memory = planner.world_memory
    t = time.time() - 0.2
    planner.observation._deliver(desk(t, 1, 130))
    new = desk(t + 0.1, 2, 130, visible=False)
    if case == "blocked":
        new.depth.data[:, :] = 1.0
    elif case == "partial":
        new.depth.data[:, :130] = 1.0
    elif case == "unknown":
        new.depth.data.fill(0.0)
    elif case == "unresolved":
        new.depth.data[:] += 0.2
    planner.observation._deliver(new)
    assert [n.hits for n in memory.nodes] == [1]
    result = memory.recall("cup")
    assert len(result["views"]) == 2
    assert result["views"][1]["reviews"][0]["state"] == case
    assert result["views"][1]["labels"] == []
    assert result["views"][0]["ts"] == t


@pytest.mark.parametrize("side_available", [True, False])
def test_reference_depth_holes(planner, side_available):
    t = time.time() - 0.2
    first = desk(t, 1, 130)
    first.depth.data[151:] = 0
    if not side_available:
        first.depth.data[:, :114] = 0
        first.depth.data[:, 146:] = 0
    planner.observation._deliver(first)
    planner.observation._deliver(desk(t + 0.1, 2))
    state = planner.world_memory.recall("cup")["evidence"][0]["state"]
    assert state == ("clear" if side_available else "unresolved")


def test_other_location(planner):
    memory = planner.world_memory
    t = time.time() - 0.2
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2, 180))
    rows = memory.query_landmarks("cup")
    assert [(r["y"], r["hits"]) for r in rows] == [(-0.154, 1)]
    last = memory.recall("cup")["views"][0]
    assert last["sequence"] == 2 and last["reviews"][0]["state"] == "clear"
    assert last["objects"][0]["object_position"][1] < 0


def test_colour_changes(planner):
    t = time.time() - 0.2
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2, 130, colour=(200, 20, 10)))
    memory = planner.world_memory
    assert [n.hits for n in memory.nodes] == [1]
    last = memory.recall("cup")["views"][0]
    assert last["sequence"] == 2 and last["reviews"][0]["state"] == "appearance_changed"


def test_late_label_does_not_revive(planner):
    memory = planner.world_memory
    t = time.time() - 0.2
    first = desk(t, 1, 130)
    planner.observation._deliver(first)
    planner.observation._deliver(desk(t + 0.1, 2))
    planner.record_view_snapshot(first, landmarks=[{"label": "cup", "bbox": [114, 94, 146, 140]}])
    assert not memory.query_landmarks("cup")
    assert len(memory.snapshots[0].objects) == 1
    assert len(memory.snapshots) == 2


def reopen(tmp_path, session, epoch=1):
    from memory.modules.temporal import TemporalMemoryModule

    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.setup()
    temporal.start()
    planner = SemanticPlannerModule(product_session_id=session, visual_search=True, llm_backend="mock")
    planner.on_system_modules({"TemporalMemoryModule": temporal})
    planner.setup()
    planner.navigation_state._deliver(
        NavigationState(
            boot_id=session,
            map_id="map-a",
            map_content_epoch=epoch,
            sequence=1,
        )
    )
    return planner, temporal


def test_recheck_after_restart(tmp_path):
    from decision.modules.agent_planner import AgentPlannerModule
    from gateway.mcp_server import MCPServerModule

    first, writer = reopen(tmp_path, "day-one")
    try:
        t = time.time() - 0.05
        first.observation._deliver(replace(desk(t, 1, 130), product_session_id="day-one"))
        old = first.world_memory.snapshots[0].snapshot_id
    finally:
        first.stop()
        writer.stop()
    second, writer = reopen(tmp_path, "day-two")
    commands = []
    second.nav_command.subscribe(commands.append)
    try:
        mem = second.world_memory
        assert not mem.nodes
        restored = mem.recall("cup", snapshot_id=old)
        assert restored["views"][0]["archived"] and restored["views"][0]["session_id"] == "day-one"
        assert restored["image_data_url"].startswith("data:image/jpeg;base64,")
        second.observation._deliver(replace(desk(time.time(), 1), product_session_id="day-two"))
        assert not mem.nodes
        assert len(mem.snapshots) == 1 and mem.snapshots[0].snapshot_id != old
        modules = {"SemanticPlannerModule": second}
        agent = AgentPlannerModule(llm_backend="mock")
        agent.on_system_modules(modules)
        server = MCPServerModule()
        server.on_system_modules(modules)
        page = agent._tool_query_memory("杯子")
        assert page["evidence"][0]["state"] == "clear"
        assert page["evidence"][0]["snapshot_id"] == old
        assert page["evidence"][0]["review_snapshot_id"] == mem.snapshots[0].snapshot_id
        assert page["evidence"][0]["last_seen_ts"] == t
        previous = agent._tool_query_memory("杯子", as_of=t)
        assert previous["evidence"][0]["state"] == "seen" and len(previous["views"]) == 1
        assert json.loads(server.query_memory("杯子", as_of=t))["evidence"] == previous["evidence"]
        assert json.loads(server.query_memory("杯子"))["evidence"] == page["evidence"]
        agent.stop()
        assert not commands
    finally:
        second.stop()
        writer.stop()
    third, writer = reopen(tmp_path, "day-three")
    try:
        answer = third.world_memory.recall("cup")
        assert answer["evidence"][0]["state"] == "clear"
        third.observation._deliver(replace(desk(time.time(), 1, 130), product_session_id="day-three"))
        assert [n.hits for n in third.world_memory.nodes] == [1]
        assert [e["state"] for e in third.world_memory.recall("cup")["evidence"]] == ["seen", "clear"]
        third.navigation_state._deliver(
            NavigationState(
                boot_id="day-three",
                map_id="map-a",
                map_content_epoch=2,
                sequence=2,
            )
        )
        assert not third.world_memory.recall("cup")["views"]
        assert third.world_memory.get_snapshot(old) is None
    finally:
        third.stop()
        writer.stop()


@pytest.mark.parametrize("cleared_early", [False, True])
def test_old_evidence_lookup(tmp_path, cleared_early):
    first, writer = reopen(tmp_path, "test-session")
    try:
        t = time.time() - 0.35
        first.observation._deliver(desk(t, 1, 130))
        if cleared_early:
            first.observation._deliver(desk(t + 0.01, 2))
        # The next 49 views place the old location behind the camera.
        for n in range(3, 52):
            first.record_view_snapshot(_obs_msg(t + n * 0.005, n, rx=float(n)))
        assert len(first.world_memory.snapshots) == 48
    finally:
        first.stop()
        writer.stop()

    restored, writer = reopen(tmp_path, "after-eviction")
    try:
        memory = restored.world_memory
        resumed = replace(desk(time.time(), 2), product_session_id="after-eviction")
        restored.observation._deliver(resumed)
        result = memory.recall("杯子")
        assert result["views"][0]["snapshot_id"] == "snap_01"
        assert result["views"][1]["reviews"][0]["state"] == "clear"
        assert result["views"][1]["archived"] == cleared_early
        assert result["evidence"][0]["state"] == "clear"
        assert memory.get_snapshot("snap_01").ts == t
        assert memory.recall("cup", snapshot_id="snap_01")["image_data_url"].startswith("data:image/jpeg")
        assert memory.recall("cup", as_of=t)["evidence"][0]["state"] == "seen"
        assert memory.recall("cup", as_of=t, snapshot_id="snap_02")["error"] == "snapshot_unavailable"
        assert memory.recall("cup", as_of=t, similar_to="snap_02")["error"] == "snapshot_unavailable"
    finally:
        restored.stop()
        writer.stop()


def test_pinned_review(tmp_path, replay_now):
    planner, writer = reopen(tmp_path, "test-session")
    try:
        t = replay_now - 0.35
        planner.observation._deliver(desk(t, 1, 130))
        planner.observation._deliver(desk(t + 0.01, 2))
        # 49 later photos with the same label push both original views out of the recent results.
        for n in range(3, 52):
            planner.world_memory.record_snapshot(
                np.zeros((32, 32, 3), dtype=np.uint8),
                float(n),
                0,
                0,
                0,
                labels=["cup"],
                ts=t + n * 0.005,
                sequence=n,
            )
    finally:
        planner.stop()
        writer.stop()

    restored, writer = reopen(tmp_path, "follow-up")
    try:
        memory = restored.world_memory
        for query in ("cup", ""):
            page = memory.recall(query, snapshot_id="snap_01")
            assert page["evidence"][0]["state"] == "clear"
            assert page["evidence"][0]["review_snapshot_id"] == "snap_02"
            assert len(page["views"]) == 1
            prior = memory.recall(query, snapshot_id="snap_01", as_of=t)
            assert prior["evidence"][0]["state"] == "seen"
        review = memory.recall("cup", snapshot_id="snap_02")
        assert review["evidence"][0]["snapshot_id"] == "snap_01"
    finally:
        restored.stop()
        writer.stop()


def test_storage_budget():
    from memory.storage.temporal_store import TemporalStore

    store = TemporalStore(":memory:")
    pixels = np.zeros((8, 8, 3), dtype=np.uint8)
    try:
        for number in (1, 2, 3):
            meta = {"ts": float(number), "snapshot_id": f"snap_{number:02}", "labels": ["cup"]}
            store.save_view(number=number, map_id="map", epoch=1, meta=meta, thumbnail=pixels, capacity=2)
        assert [r["ts"] for r, _ in store.load_views("map", 1, limit=4)] == [2, 3]
        assert not store.load_views("map", 2, limit=4)
    finally:
        store.close()


def test_review_survives_page_limit(planner, replay_now):
    t = replay_now - 0.5
    for i in range(8):
        view = desk(t + i * 0.02, i + 1, 130)
        view = replace(view, robot_pose=_obs_msg(t + i * 0.02, i + 1, ry=float(i)).robot_pose)
        planner.observation._deliver(view)
    planner.observation._deliver(desk(t + 0.2, 9))
    page = planner.world_memory.recall("cup")
    assert [v["sequence"] for v in page["views"][:2]] == [8, 9]
    assert page["evidence"][0]["state"] == "clear"
    rest = planner.world_memory.recall("cup", after=page["next_after"])
    assert sorted(r["sequence"] for r in page["views"] + rest["views"]) == list(range(1, 10))


def test_pixel_recall(monkeypatch):
    from decision.modules.agent_planner import AgentPlannerModule
    from gateway.mcp_server import MCPServerModule
    from memory.modules.vector import VectorMemoryModule

    encoded = []
    prompts = []

    class PixelEncoder:
        def encode_image(self, image):
            encoded.append(image.shape)
            return image.mean(axis=(0, 1))

        def encode_text(self, texts):
            prompts.extend(texts)
            return np.array([[0.0, 0.0, 1.0]])

    vector = VectorMemoryModule()
    vector._encoder_type = "mobileclip"
    vector._encoder = PixelEncoder()
    monkeypatch.setattr(vector, "query_location", lambda text: {"found": False})
    planner = SemanticPlannerModule(product_session_id="test-session", visual_search=True, llm_backend="mock")
    agent = AgentPlannerModule(llm_backend="mock")
    server = MCPServerModule()
    modules = {"SemanticPlannerModule": planner, "VectorMemoryModule": vector}
    planner.on_system_modules(modules)
    planner.setup()
    agent.on_system_modules(modules)
    server.on_system_modules(modules)
    planner.navigation_state._deliver(NavigationState(boot_id="test", map_id="map-a", map_content_epoch=1, sequence=1))
    commands = []
    planner.nav_command.subscribe(commands.append)
    try:
        t = time.time() - 0.3
        for i, col in enumerate([(0, 0, 200), (0, 20, 200), (190, 0, 0)], 1):
            frame = _obs_msg(t + i * 0.04, i, rx=float(i))
            frame.image.data[:] = col
            planner.observation._deliver(frame)
        page = agent._tool_query_memory("笔记本电脑")
        assert prompts == ["laptop"]
        assert [row["sequence"] for row in page["views"]] == [1, 2, 3]
        assert page["views"][0]["image_score"] == 1.0
        assert not page["evidence"] and not any(r["label_match"] for r in page["views"])
        reference = page["views"][0]["snapshot_id"]
        near = agent._tool_query_memory("laptop", similar_to=reference)
        assert [row["sequence"] for row in near["views"]] == [2, 3]
        assert json.loads(server.query_memory("laptop", similar_to=reference))["views"] == near["views"]
        agent._tool_query_memory("桌子旁边的红色杯子")
        assert "桌子旁边的红色杯子" in prompts[-1] and "cup" in prompts[-1]
        assert len(encoded) == 3 and not commands
        past = agent._tool_query_memory("laptop", as_of=t + 0.09)
        assert {row["sequence"] for row in past["views"]} == {1, 2}
        assert agent._tool_query_memory("laptop", similar_to="expired")["error"] == "snapshot_unavailable"
        vector._encoder_type = "lexical_hash"
        assert agent._tool_query_memory("laptop", similar_to=reference)["error"] == "image_encoder_unavailable"
        assert "image_score" not in agent._tool_query_memory("laptop")["views"][0]
    finally:
        agent.stop()
        planner.stop()


def test_visit_recall(tmp_path):
    from types import SimpleNamespace

    # Seven similar views during one stop, another room, and a return to the first stop.
    def rank(text, frames, *, similar_to, **kwargs):
        return {key: 1 - index / 100 for index, key in enumerate(frames) if key != similar_to}

    planner, writer = reopen(tmp_path, "tour")
    try:
        memory = planner.world_memory
        memory._vectors = SimpleNamespace(rank_images=rank)
        for i, x in enumerate([0] * 7 + [4, 0], 1):
            memory.record_snapshot(
                np.zeros((12, 16, 3), dtype=np.uint8), x, 0, 0, 0, ts=float(i), sequence=i, changed=True
            )
        result = memory.recall("red cup")
        assert [v["sequence"] for v in result["views"][:3]] == [1, 8, 9]
        assert [v["visit"] for v in result["views"][:3]] == [[0, 1], [1, 1], [0, 2]]
        next_page = memory.recall("red cup", after=result["next_after"])
        assert sorted(v["sequence"] for v in result["views"] + next_page["views"]) == list(range(1, 10))
        assert [v["sequence"] for v in memory.recall("cup", similar_to="snap_01")["views"][:3]] == [2, 8, 9]
        assert [v["sequence"] for v in memory.recall("cup", as_of=7.5)["views"]] == list(range(1, 7))
    finally:
        planner.stop()
        writer.stop()

    restored, writer = reopen(tmp_path, "later")
    try:
        restored.world_memory._vectors = SimpleNamespace(rank_images=rank)
        assert [v["sequence"] for v in restored.world_memory.recall("cup")["views"][:3]] == [1, 8, 9]
    finally:
        restored.stop()
        writer.stop()


def test_background_index(tmp_path, monkeypatch):
    import threading

    from decision.semantic_navigation.scene_memory import OnlineSceneMemory
    from memory.modules.temporal import TemporalMemoryModule
    from memory.modules.vector import VectorMemoryModule

    started = threading.Event()
    release = threading.Event()
    saved = threading.Event()
    ready = threading.Event()
    encoded = []

    class BlockingEncoder:
        def encode_image(self, image):
            encoded.append(threading.current_thread().name)
            started.set()
            assert release.wait(5)
            return np.array([1.0, 0.0])

        def encode_text(self, texts):
            return np.array([[1.0, 0.0]])

    def start():
        vectors = VectorMemoryModule()
        vectors._encoder = BlockingEncoder()
        vectors._encoder_type = "mobileclip"
        vectors._embedding_dim = 2
        writer = TemporalMemoryModule(save_dir=str(tmp_path))
        writer.setup()
        writer.start()
        mem = OnlineSceneMemory()
        mem.use_history(writer, "index", vectors)
        return mem, writer

    mem, writer = start()
    save = writer.store.save_view

    def record(**values):
        save(**values)
        if values["number"] == 2:
            saved.set()

    monkeypatch.setattr(writer.store, "save_view", record)
    pixels = np.zeros((16, 16, 3), dtype=np.uint8)
    try:
        mem.bind_context(("before", "m", 1))
        mem.record_snapshot(pixels, 0, 0, 0, 0, ts=10)
        assert started.wait(3)
        mem.record_snapshot(pixels, 2, 0, 0, 0, ts=11)
        assert saved.wait(3)
        assert writer.store.view_number() == 2
    finally:
        release.set()
        writer.stop()

    reopened, writer = start()
    try:
        cache = writer.store.cache_images

        def report(model, vectors):
            cache(model, vectors)
            if len(encoded) == 3:
                ready.set()

        monkeypatch.setattr(writer.store, "cache_images", report)
        # Store another unindexed thumbnail before the new session binds its map.
        meta = {**mem.snapshots[-1].to_meta(), "ts": 12.0, "snapshot_id": "snap_03", "regions": [], "yaw": 0.0}
        writer.store.save_view(number=3, map_id="m", epoch=1, meta=meta, thumbnail=mem.snapshots[-1].bgr, capacity=10)
        reopened.bind_context(("after", "m", 1))
        assert ready.wait(3)
        assert reopened.recall("cup")["views"]
        assert len(encoded) == 3 and set(encoded) == {"VisualMemory-index"}
    finally:
        writer.stop()


def test_archived_pixel_recall(tmp_path):
    from memory.modules.vector import VectorMemoryModule

    encoded = []

    class Channels:
        def encode_image(self, image):
            encoded.append(image.shape)
            return image.mean(axis=(0, 1))

        def encode_text(self, texts):
            return np.array([[0.0, 0.0, 1.0]])

    def attach(memory):
        vectors = VectorMemoryModule()
        vectors._encoder = Channels()
        vectors._encoder_type = "mobileclip"
        vectors._embedding_dim = 3
        memory._vectors = vectors
        return vectors

    first, writer = reopen(tmp_path, "initial")
    try:
        for i in range(1, 53):
            # The only red frame and the reference are both outside the 48-photo cache.
            colour = (0, 0, 230) if i == 1 else (0, 5, 220) if i == 2 else (210, 0, 0)
            first.world_memory.record_snapshot(
                np.full((12, 16, 3), colour, dtype=np.uint8),
                float(i),
                0,
                0,
                0,
                ts=1000.0 + i,
                sequence=i,
                changed=True,
            )
    finally:
        first.stop()
        writer.stop()

    for session in ("query", "reopened"):
        planner, writer = reopen(tmp_path, session)
        try:
            memory = planner.world_memory
            attach(memory)
            page = memory.recall("red cup")
            assert page["views"][0]["sequence"] == 1
            assert page["views"][0]["archived"] and not page["evidence"]
            near = memory.recall("red cup", similar_to="snap_02")
            assert near["views"][0]["sequence"] == 1
            assert all(v["sequence"] != 2 for v in near["views"])
            assert [v["sequence"] for v in memory.recall("red cup", as_of=1001.0)["views"]] == [1]
            assert len(encoded) == 52
        finally:
            planner.stop()
            writer.stop()


def test_pre_resolution_review(planner, monkeypatch):
    t = time.time() - 0.25
    planner.observation._deliver(desk(t, 1, 130))
    seen = []
    planner._current_instruction = "find cup"
    monkeypatch.setattr(planner, "_try_resolve", lambda *_: seen.append(planner.world_memory.query_landmarks("cup")))
    planner.observation._deliver(desk(t + 0.1, 2))
    assert seen == [[]]


def test_old_vector_is_read_only(planner):
    from types import SimpleNamespace

    from decision.modules.agent_planner import AgentPlannerModule
    from gateway.mcp_server import MCPServerModule

    t = time.time() - 0.25
    planner.observation._deliver(desk(t, 1, 130))
    hit = dict(
        x=0,
        y=0,
        z=0.87,
        map_id="map-a",
        map_content_epoch=1,
        frame_id="map",
        sequence=1,
        ts=t,
        labels="cup",
        navigable=True,
        score=0.9,
    )
    result = dict(found=True, best=hit, results=[hit], navigable=True, semantic_encoder_ready=True, degraded=False)
    vector = SimpleNamespace(query_location=lambda _: result, get_memory_stats=lambda: result)
    planner._backends.vector_memory = vector
    assert not planner._try_vector_memory("find cup")
    assert planner._memory_view.snapshot_id == "snap_01"
    planner.observation._deliver(desk(t + 0.1, 2))
    assert not planner._try_vector_memory("find cup")
    assert planner._memory_view is None
    modules = {"SemanticPlannerModule": planner, "VectorMemoryModule": vector}
    agent = AgentPlannerModule(llm_backend="mock")
    agent.on_system_modules(modules)
    server = MCPServerModule()
    server.on_system_modules(modules)
    try:
        hint = agent._tool_query_memory("cup")["vector_hint"]
        assert hint["snapshot_id"] == "snap_01" and hint["query_only"] and hint["reason"] == "site_changed"
        row = json.loads(server.query_memory("cup"))["results"][0]
        assert not row["navigable"] and row["query_only"] and row["snapshot_id"] == "snap_01"
    finally:
        agent.stop()


def test_review_matches_one_site(planner, replay_now):
    t = replay_now - 0.3
    planner.observation._deliver(desk(t, 1, 130, 180))
    original = planner.world_memory.snapshots[0]
    planner.observation._deliver(desk(t + 0.1, 2, 180))
    mem = planner.world_memory
    assert len(mem.nodes) == 1 and mem.nodes[0].hits == 2
    assert mem.can_revisit(original, "cup")
    assert [e["state"] for e in mem.recall("cup")["evidence"]] == ["seen", "clear"]
    planner.observation._deliver(desk(t + 0.2, 3))
    assert not mem.can_revisit(original, "cup")


@pytest.mark.parametrize("reason", ["mismatch", "path_blocked"])
def test_nearby_alternative(planner, monkeypatch, reason):
    planner.observation._deliver(desk(time.time(), 1, 130, 180))
    queued = []
    monkeypatch.setattr(planner, "_queue_observation_goal", lambda _text, oid, **kw: queued.append(oid))
    assert planner._recall_landmark("find cup")
    first = planner._visual_grounded_targets[queued[0]]
    planner._object_candidates[first.object_id] = reason
    planner._visual_rejected_positions.append(first.position)
    if reason == "path_blocked":
        assert not planner._recall_landmark("find cup")
        assert len(queued) == 1
        return
    assert planner._recall_landmark("find cup")
    second = planner._visual_grounded_targets[queued[1]]
    assert second.site != first.site and second.position != first.position
    assert planner._observed_target(second.object_id) == second


@pytest.mark.parametrize("resolution", ["unavailable", "miss", "same", "other"])
def test_retry_visible_neighbour(planner, monkeypatch, resolution):
    from types import SimpleNamespace

    from decision.semantic_navigation.verification import TargetVerification

    frame = desk(time.time(), 1, 130, 180)
    for n, obj in enumerate(frame.detections):
        obj.id = f"cup-{n}"
    planner.observation._deliver(frame)
    queued = []
    monkeypatch.setattr(planner, "_queue_observation_goal", lambda text, oid, **kw: queued.append((oid, kw)))
    assert planner._recall_landmark("find cup")
    first = planner._visual_grounded_targets[queued[0][0]]
    state = TargetVerification(
        "goal", planner.instruction_revision(), "find cup", first, frame.source_ts, time.monotonic() + 10
    )
    planner._active_goal = SimpleNamespace(task_id="goal", terminal=True, cancel_request_id="")
    planner._verification = state

    def resolve(*args, excluded_object_ids, **kwargs):
        assert "cup-0" in excluded_object_ids and "cup-1" not in excluded_object_ids
        if resolution == "miss":
            return None
        return SimpleNamespace(candidate_id="cup-0" if resolution == "same" else "cup-1", confidence=1.0)

    planner._goal_resolver = None if resolution == "unavailable" else SimpleNamespace(fast_resolve=resolve)
    planner._finish_target_verification(state, "mismatch", "wrong cup")
    assert len(queued) == 2
    oid, options = queued[1]
    assert options["after_verification"] is state
    if resolution == "other":
        assert oid == "cup-1"
    else:
        second = planner._visual_grounded_targets[oid]
        assert planner.world_memory.seen_together(first.site, second.site)


def test_clear_during_preview(planner, monkeypatch):
    from decision.semantic_navigation.observation import ObservationRequest

    t = time.time() - 0.2
    planner.observation._deliver(desk(t, 1, 130))
    monkeypatch.setattr(planner, "_queue_observation_goal", lambda *args, **kw: None)
    assert planner._recall_landmark("find cup")
    target = next(iter(planner._visual_grounded_targets.values()))
    pending = ObservationRequest(planner.instruction_revision(), "", target, planner._current_robot_pose)
    planner._pending_observation = pending
    assert planner._observation_request_is_current(pending)
    planner.observation._deliver(desk(t + 0.1, 2))
    assert not planner._observation_request_is_current(pending)
    assert planner._pending_visual_target() is None


@pytest.mark.parametrize("from_memory", [True, False])
def test_clear_during_verification(planner, monkeypatch, from_memory):
    from types import SimpleNamespace

    from decision.modules.llm import LLMResponse
    from decision.semantic_navigation.verification import TargetVerification, VerificationSample

    t = time.time() - 0.2
    frame = desk(t, 1, 130)
    frame.detections[0].id = "cup-7"
    planner.observation._deliver(frame)
    if from_memory:
        monkeypatch.setattr(planner, "_queue_observation_goal", lambda *args, **kw: None)
        assert planner._recall_landmark("find cup")
        target = next(iter(planner._visual_grounded_targets.values()))
    else:
        target = planner._observed_target("cup-7")
    assert target.site == planner.world_memory.nodes[0].site
    sample = VerificationSample(t, target.position, (0, 0, 0.87), (114, 94, 146, 140), frame.image.data)
    state = TargetVerification(
        "goal",
        planner.instruction_revision(),
        "find cup",
        target,
        t - 1,
        time.monotonic() + 10,
        state="checking",
        confirmations=1,
        request_id="second",
        sample=sample,
    )
    planner._active_goal = SimpleNamespace(task_id="goal", terminal=True, cancel_request_id="")
    planner._verification = state
    statuses = []
    planner.planner_status.subscribe(statuses.append)
    planner.observation._deliver(desk(t + 0.1, 2))
    assert planner.world_memory.recall("cup")["evidence"][0]["state"] == "clear"
    planner._on_verification_response(
        LLMResponse(
            request_id="second",
            model="offline",
            text=json.dumps({"target_id": target.object_id, "verdict": "match", "reason": "cup in old frame"}),
        )
    )
    assert state.confirmations == 1
    assert state.reason == "target_site_no_longer_supported"
    assert state.terminal and "COMPLETED" not in statuses


def test_saved_view_revisit(tmp_path):
    import threading

    from memory.modules.temporal import TemporalMemoryModule
    from nav.services.goals import GoalService
    from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus
    from tests.decision.test_agent_world_harness import _HarnessCommands

    first, writer = reopen(tmp_path, "test-session")
    try:
        first.observation._deliver(_obs_msg(time.time() - 0.5, 1, rx=1.75))
        view_id = first.world_memory.snapshots[0].snapshot_id
    finally:
        first.stop()
        writer.stop()

    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.setup()
    temporal.start()
    cmds = _HarnessCommands()
    goals = GoalService(command_module="nav.commands", product_session_id="new-session")
    goals.on_system_modules({"nav.commands": cmds})
    goals.setup()
    current = SemanticPlannerModule(product_session_id="new-session", visual_search=True, llm_backend="mock")
    current.on_system_modules({"nav.commands": cmds, "nav.goals": goals, "TemporalMemoryModule": temporal})
    current.setup()
    current.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(current.goal_status._deliver)
    goals.task_status.subscribe(current.navigation_goal_status._deliver)
    state = NavigationState(boot_id="new", map_id="map-a", map_content_epoch=1, sequence=1)
    goals.navigation_state._deliver(state)
    current.navigation_state._deliver(state)
    sent = threading.Event()
    current.nav_command.subscribe(lambda _: sent.set())
    try:
        current.observation._deliver(replace(_obs_msg(time.time() - 0.1, 1, rx=5), product_session_id="new-session"))
        page = current.world_memory.recall("laptop", snapshot_id=view_id)
        assert page["views"][0]["archived"] and not cmds.goals
        current.submit_owned_instruction("find laptop", "return", snapshot_id=view_id)
        current.observation._deliver(replace(_obs_msg(time.time(), 2, rx=5), product_session_id="new-session"))
        assert sent.wait(2)
        task = current._active_goal
        assert task.purpose == "search" and task.pose.x == 1.75 and task.target is None
        current.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="new",
                sequence=1,
                goal_epoch=1,
                task_id=task.task_id,
                request_id=task.request_id,
                state=NavigationGoalState.REACHED,
            )
        )
        status = current.owned_instruction_status("return")
        assert not status["success"] and not status["terminal"]
    finally:
        current.stop()
        goals.stop()
        temporal.stop()


# Opposite-viewpoint self-occlusion merges a stationary 3D cup, rejects foreground/distant cups, and respects Lab hist.
def test_opposite_view_self_occlusion(planner, replay_now):
    from runtime.msgs.geometry import Pose, PoseStamped, Quaternion

    def cam_view(ts: float, seq: int, rx: float, forward_x: float, obj_x: float, depth_val: float, crop_bgr):
        obs = _obs_msg(ts, seq, rx=rx)
        rot = np.array(
            [
                [0.0, 0.0, forward_x],
                [-forward_x, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ],
            dtype=np.float64,
        )
        pose = np.eye(4, dtype=np.float64)
        pose[:3, :3] = rot
        pose[:3, 3] = [rx, 0.0, 0.87]
        obs.depth.data.fill(2.5)
        obs.depth.data[90:150, 144:176] = depth_val
        obs.image.data[90:150, 144:176] = crop_bgr
        det = Detection3D(
            id=f"c-{seq}",
            label="cup",
            confidence=0.92,
            position=Vector3(obj_x, 0.0, 0.87),
            bbox_2d=[144, 90, 176, 150],
            ts=ts,
        )
        yaw = 0.0 if forward_x > 0 else np.pi
        return replace(
            obs,
            status="positive",
            detections=(det,),
            robot_pose=PoseStamped(Pose(Vector3(rx, 0.0, 0.87), Quaternion.from_yaw(yaw)), frame_id="map", ts=ts),
            map_from_camera=pose,
            scene_graph=replace(obs.scene_graph, objects=[det]),
        )

    memory = planner.world_memory
    t = replay_now - 0.5

    # Multi-color cup: 60% red/blue halves flip dominant BGR channel slightly across sides with compatible Lab hist.
    south_crop = np.empty((60, 32, 3), dtype=np.uint8)
    south_crop[:32, :] = (20, 20, 210)
    south_crop[32:, :] = (200, 20, 20)
    north_crop = np.empty((60, 32, 3), dtype=np.uint8)
    north_crop[:28, :] = (20, 20, 210)
    north_crop[28:, :] = (200, 20, 20)

    # 1. Opposite south -> north observations of a 10 cm stationary cup must merge without splitting or false blocked.
    planner.observation._deliver(cam_view(t, 1, -1.0, 1.0, -0.05, 0.95, south_crop))
    assert len(memory.nodes) == 1
    orig_site = memory.nodes[0].site

    planner.observation._deliver(cam_view(t + 0.1, 2, 1.0, -1.0, 0.05, 0.95, north_crop))
    assert len(memory.nodes) == 1
    assert memory.nodes[0].site == orig_site
    assert memory.nodes[0].hits == 2
    hist = memory.location_history("cup")
    assert len(hist) == 1 and hist[0]["state"] == "seen"

    # 2. Same-side foreground occluder cup 0.12 m closer along the same ray must NOT merge.
    solid_red = np.full((60, 32, 3), (10, 20, 200), dtype=np.uint8)
    planner.observation._deliver(cam_view(t + 0.2, 3, -1.0, 1.0, -0.17, 0.83, solid_red))
    planner.observation._deliver(cam_view(t + 0.3, 4, -1.0, 1.0, -0.29, 0.71, solid_red))
    assert any(r["state"] == "blocked" for r in memory.location_history("cup"))

    # 3. Genuine opposite-viewpoint foreground cup 0.35 m closer (> max_thickness) must NOT merge.
    planner.observation._deliver(cam_view(t + 0.4, 5, 1.0, -1.0, 0.40, 0.60, solid_red))
    assert len(memory.location_history("cup")) >= 3
