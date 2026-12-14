"""One camera result must feed every history index exactly once."""

import json
from unittest.mock import Mock

import numpy as np

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.semantic_planner import SemanticPlannerModule
from gateway.mcp_server import MCPServerModule
from lingtu.assembly.host.wiring.connect import apply_full_stack_wires
from memory.modules.episodic import EpisodicMemoryModule
from memory.modules.temporal import TemporalMemoryModule
from memory.modules.vector import VectorMemoryModule
from memory.spatial.episodic import EpisodicMemory
from memory.storage.temporal_store import TemporalStore
from runtime import Module, Out
from runtime.host import autoconnect
from runtime.msgs.geometry import Pose, PoseStamped, Vector3
from runtime.msgs.nav import NavigationState
from runtime.msgs.semantic import Detection3D, SceneGraph, SemanticObservation
from runtime.msgs.sensor import Image


class PerceptionFeed(Module, layer=2):
    observation: Out[SemanticObservation]
    observation_image: Out[Image]
    scene_graph: Out[SceneGraph]
    robot_pose: Out[PoseStamped]


def test_same_frame_indexes(monkeypatch, tmp_path):
    # Keep the real Host wiring and skill discovery without starting external services.
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    monkeypatch.setattr(MCPServerModule, "start", Module.start)
    monkeypatch.setattr(VectorMemoryModule, "_init_encoder", lambda self: None)
    monkeypatch.setattr(VectorMemoryModule, "_init_store", lambda self: None)
    builder = autoconnect(
        PerceptionFeed.compose(alias="PerceptionModule"),
        SemanticPlannerModule.compose(product_session_id="session", visual_search=True, llm_backend="mock",
                                      scene_graph_max_age_s=0, save_dir=str(tmp_path)),
        AgentPlannerModule.compose(llm_backend="mock"),
        MCPServerModule.compose(),
        EpisodicMemoryModule.compose(),
        TemporalMemoryModule.compose(save_dir=str(tmp_path)),
        VectorMemoryModule.compose(store_interval=0),
    )
    apply_full_stack_wires(builder, driver_module="missing", slam_profile="none")
    system = builder.build()
    system.start()
    try:
        feed = system.get_module("PerceptionModule")
        planner = system.get_module("SemanticPlannerModule")
        agent = system.get_module("AgentPlannerModule")
        server = system.get_module("MCPServerModule")
        episodic = system.get_module("EpisodicMemoryModule")
        temporal = system.get_module("TemporalMemoryModule")
        vector = system.get_module("VectorMemoryModule")
        state = NavigationState(boot_id="test", sequence=1, map_id="shop", map_content_epoch=4)
        for module in (planner, agent, vector):
            module.navigation_state._deliver(state)
        commands = []
        planner.nav_command.subscribe(commands.append)
        cup = Detection3D(label="cup", ts=100, position=Vector3(5, 0, 1))
        laptop = Detection3D(label="laptop", ts=102, position=Vector3(6, 0, 1))
        for seq, detected in enumerate(((cup,), (laptop,), ()), 1):
            ts = 98 + 2 * seq
            pose = PoseStamped(Pose(Vector3(3, 0, 0.8)), frame_id="map", ts=ts)
            image = Image(np.full((240, 320, 3), seq * 30, dtype=np.uint8), ts=ts)
            scene = SceneGraph(objects=[cup] if seq == 1 else [cup, laptop],
                               ts=ts, map_id="shop", content_epoch=4)
            feed.observation.publish(SemanticObservation(
                product_session_id="session", sequence=seq, source_ts=ts,
                status="positive" if detected else "negative", robot_pose=pose,
                scene_graph=scene, detections=detected, map_id="shop", content_epoch=4, image=image,
            ))
            feed.observation_image.publish(image)
            feed.robot_pose.publish(pose)
            feed.scene_graph.publish(scene)

        assert [(r.timestamp, r.labels) for r in episodic.memory.recent_n(5)] == [(100, ["cup"]), (102, ["laptop"])]
        assert temporal.query_last_seen("cup").timestamp == 100
        assert "at (5.0, 0.0, 1.0) from (3.0, 0.0, 0.8)" in temporal.get_entity_history("cup")
        last = temporal.query_last_seen("laptop")
        assert (last.timestamp, last.position, last.sequence, last.map_id, last.content_epoch) == (
            102, (3, 0, 0.8), 2, "shop", 4,
        )
        assert [(r["ts"], r["sequence"], r["labels"]) for r in vector._np_metadata] == [
            (100, 1, "cup"), (102, 2, "laptop"),
        ]
        assert not json.loads(server.query_memory("sofa"))["count"]
        history = json.loads(server.query_memory("laptop"))
        hit, = (r for r in history["results"] if r["source"] == "episodic")
        assert hit["labels"] == ["laptop"] and hit["observed_from"] == [3, 0, 0.8]
        assert hit["ts"] == 102 and hit["query_only"]
        assert [(v["ts"], v["labels"]) for v in history["views"]] == [(102, ["laptop"]), (100, ["cup"])]
        detail = agent._tool_query_memory("laptop", snapshot_id=hit["snapshot_id"])
        assert detail["views"] == history["views"][:1]
        assert detail["image_data_url"].startswith("data:image/jpeg;base64,")
        assert not commands
    finally:
        system.stop()
    store = TemporalStore(str(tmp_path / "temporal_memory.db"))
    try:
        rows = store.query()
        assert [(r["label"], r["ts"], r["robot_x"]) for r in rows] == [("laptop", 102, 3), ("cup", 100, 3)]
    finally:
        store.close()


def test_radius_before_limit():
    store = TemporalStore(":memory:")
    try:
        store.insert("cup", pos_x=1, pos_y=2, ts=1)
        for ts in range(2, 8):
            store.insert("cup", pos_x=8, pos_y=7, ts=ts)
        row, = store.query(label="cup", near_x=1, near_y=2, radius=0.5, limit=1)
        assert row["ts"] == 1
    finally:
        store.close()


def test_episodic_text_batch():
    encoder = Mock()
    encoder.encode_text.return_value = np.array([[1.0, 0.0]], dtype=np.float32)
    memory = EpisodicMemory(clip_encoder=encoder)
    memory.add(np.zeros(3), ["cup"], description="cup on the desk")
    encoder.encode_text.assert_called_once_with(["cup on the desk"])
    record, = memory.query_by_text("coffee mug")
    encoder.encode_text.assert_called_with(["coffee mug"])
    assert record.embedding.shape == (2,)
