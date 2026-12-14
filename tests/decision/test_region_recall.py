"""An image region is a search example, not evidence that two records are one object."""

from __future__ import annotations

import base64
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from decision.modules.agent_planner import AgentPlannerModule
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
from decision.tasks.sdk_agent import model_tool_output
from gateway.mcp_server import MCPServerModule, _text
from gateway.routes.commands import register_command_routes
from memory.modules.vector import VectorMemoryModule
from tests.decision.test_scene_changes import planner as planner
from tests.decision.test_scene_changes import reopen


class Pixels:
    def __init__(self):
        self.shapes = []

    def encode_image(self, image):
        self.shapes.append(image.shape)
        return image.mean(axis=(0, 1))

    def encode_text(self, texts):
        raise AssertionError("Region retrieval must not use text features")


def attach(mem, name="channels"):
    vectors = VectorMemoryModule(encoder_model_name=name)
    vectors._encoder = Pixels()
    vectors._encoder_type = "mobileclip"
    vectors._embedding_dim = 3
    mem._vectors = vectors
    return vectors._encoder


def record(mem, seq, *colours, ts=100.0):
    bgr = np.full((480, 640, 3), (200, 20, 20), dtype=np.uint8)
    regions = []
    for i, (site, bgr_colour) in enumerate(colours):
        x = 30 + 90 * i
        bgr[110:182, x : x + 56] = bgr_colour
        obj = FrameObject(ObjectTarget("", "cup", (float(i), 0.0, 1.0)), 0.95, box=(x, 110, x + 56, 182), site=site)
        obj.measure(bgr, None)
        regions.append(obj)
    return mem.record_snapshot(
        bgr,
        0,
        0,
        0,
        0,
        labels=("cup",),
        ts=ts,
        sequence=seq,
        objects=tuple(o.target for o in regions),
        regions=tuple(regions),
        changed=True,
    )


red = (12, 12, 224)
blue = (220, 5, 5)
yellow = (8, 175, 182)
example = {"site": "wanted", "similar_to": "snap_02"}


def objects(mem):
    record(mem, 1, ("earlier", yellow))
    record(mem, 2, ("wanted", red), ("other", red))
    record(mem, 3, ("other", red), ("later", blue))
    record(mem, 4, ("later", red), ("blue", blue))
    record(mem, 5, ("later", yellow))


def test_region_candidates(planner):
    mem = planner.world_memory
    objects(mem)
    assert mem.recall("cup", **example)["error"] == "image_encoder_unavailable"
    pixels = attach(mem)
    empty = mem.recall("cup", relative="after", exclude_sites=["later", "blue"], **example)
    assert empty["views"] == [] and not pixels.shapes
    earlier = mem.recall("cup", relative="before", **example)
    assert [p["sequence"] for p in earlier["views"]] == [1]
    assert len(pixels.shapes) == 2
    page = mem.recall("cup", relative="after", **example)
    assert [v["match"]["site"] for v in page["views"]] == ["later", "blue"]
    assert [v["sequence"] for v in page["views"]] == [4, 4]
    assert page["reference"]["co_visible"] == ["other"]
    assert page["reference"]["site"] == "wanted" and page["candidates"] is True
    assert "vector_hint" not in page and "evidence" not in page
    assert page["views"][0]["image_score"] > page["views"][1]["image_score"]
    assert set(pixels.shapes) == {(72, 56, 3)}
    text, ref, first, second = model_tool_output(page)
    assert "base64" not in text["text"] and all(i["type"] == "image" for i in [ref, first, second])
    for part, channel in ((ref, 2), (first, 2), (second, 0)):
        jpeg = base64.b64decode(part["image_url"].split(",")[1])
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert image[30, 25, channel] > 200
    excluded = mem.recall("cup", exclude_sites=["later"], relative="after", **example)
    assert [p["match"]["site"] for p in excluded["views"]] == ["blue"]
    assert mem.recall("cup", relative="after", **example) == page
    assert mem.recall("cup", as_of=99.0, **example)["error"] == "snapshot_unavailable"
    assert mem.recall("cup", similar_to="snap_01", site="later")["error"] == "region_unavailable"
    assert mem.recall("cup", timeline=True, **example)["error"] == "choose_timeline_or_similarity"


def test_candidate_review(planner):
    from tests.decision.test_scene_changes import desk

    for seq, centres in enumerate(((130,), (), (180,), ()), 1):
        planner.record_view_snapshot(desk(100.0 + seq, seq, *centres))
    mem = planner.world_memory
    attach(mem)
    site = mem.snapshots[0].regions[0].site
    args = dict(similar_to="snap_01", site=site, relative="after")
    prior = mem.recall("cup", as_of=103, **args)["views"][0]
    assert prior["site_status"] == {"state": "seen", "snapshot_id": "snap_03", "ts": 103.0}
    assert prior["match"]["source"] == "thumbnail"
    latest = mem.recall("cup", **args)["views"][0]
    assert latest["snapshot_id"] == "snap_03"
    assert latest["site_status"] == {"state": "clear", "snapshot_id": "snap_04", "ts": 104.0}
    assert latest["distance_m"] == prior["distance_m"] > 0
    assert latest["image_score"] == prior["image_score"]


def test_region_batches():
    mem = OnlineSceneMemory()
    encoder = attach(mem)
    batches = []

    def encode_images(crops):
        batches.append(len(crops))
        return [encoder.encode_image(image) for image in crops]

    encoder.encode_images = encode_images
    record(mem, 1, ("wanted", red))
    for seq in range(2, 11):
        record(mem, seq, (str(seq), red if seq == 3 else blue), ts=100.0 + seq)
    ref = dict(similar_to="snap_01", site="wanted")
    partial = mem.recall("cup", as_of=105, **ref)
    assert partial["views"][0]["match"]["site"] == "3"
    assert batches == [4] and len(encoder.shapes) == 5
    # Only the remaining five regions need encoding. Dismissing a record then reuses all pixels.
    all_sites = mem.recall("cup", **ref)
    assert all_sites["total_sites"] == 9 and all_sites["views"][0]["match"]["site"] == "3"
    assert batches == [4, 4] and len(encoder.shapes) == 10
    mem.recall("cup", exclude_sites=["3"], **ref)
    assert len(encoder.shapes) == 10


def test_region_pages():
    mem = OnlineSceneMemory()
    attach(mem)
    record(mem, 1, ("wanted", red))
    for seq in range(2, 10):
        record(mem, seq, (str(seq), red), ts=100.0 + seq)
    ref = {"site": "wanted", "similar_to": "snap_01"}
    page = mem.recall("cup", since=103, as_of=108, **ref)
    assert page["total_sites"] == 6
    results = []
    while page["views"]:
        results.extend(v["sequence"] for v in page["views"])
        if not page.get("next_after"):
            break
        page = mem.recall("cup", since=103, as_of=108, after=page["next_after"], **ref)
    assert results == [8, 7, 6, 5, 4, 3]
    assert mem.recall("cup", since=200, **ref)["views"] == []


def test_persisted_regions(tmp_path):
    old, writer = reopen(tmp_path, "record")
    try:
        mem = old.world_memory
        objects(mem)
        for i in range(6, 57):
            mem.record_snapshot(np.zeros((40, 64, 3), np.uint8), 0, 0, 0, 0, ts=100.0 + i, sequence=i, changed=True)
    finally:
        old.stop()
        writer.stop()
    for name, expected in (("channels", 6), ("channels", 0), ("other-model", 6)):
        reader, writer = reopen(tmp_path, "query")
        try:
            mem = reader.world_memory
            pixels = attach(mem, name)
            reply = mem.recall("cup", **example)
            assert [r["match"]["site"] for r in reply["views"]] == ["later", "earlier", "blue"]
            assert all(r["archived"] for r in reply["views"])
            assert len(pixels.shapes) == expected
            assert not mem.nodes
            mem.bind_context(("new", "map-a", 2))
            assert mem.recall("cup", **example)["error"] == "snapshot_unavailable"
        finally:
            reader.stop()
            writer.stop()


def test_archive_reviews(tmp_path):
    from tests.decision.test_scene_changes import desk

    planner, writer = reopen(tmp_path, "archive")
    try:
        for seq, centres in enumerate(((130,), (), (180,), ()), 1):
            planner.record_view_snapshot(desk(100.0 + seq, seq, *centres))
        mem = planner.world_memory
        left = mem.snapshots[0].regions[0].site
        right = mem.snapshots[2].regions[0].site
        for seq in range(5, 55):
            mem.record_snapshot(np.zeros((40, 64, 3), np.uint8), 0, 0, 0, 0, ts=100.0 + seq, sequence=seq, changed=True)
    finally:
        planner.stop()
        writer.stop()

    reader, writer = reopen(tmp_path, "later")
    try:
        mem = reader.world_memory
        attach(mem)
        # An empty photo only mentions a site in its reviews, never in its direct detections.
        rows = list(writer.store.site_history("map-a", 1, sites=(right,)))
        assert [r["sequence"] for r in rows] == [4, 3]
        assert [v["sequence"] for v in mem.recall("cup", site=left)["views"]] == [1, 2]
        args = dict(site=left, similar_to="snap_01", relative="after")
        winner = mem.recall("cup", **args)["views"][0]
        assert winner["archived"] and winner["snapshot_id"] == "snap_03"
        assert winner["site_status"] == {"state": "clear", "snapshot_id": "snap_04", "ts": 104.0}
        assert mem.recall("cup", as_of=103, **args)["views"][0]["site_status"]["state"] == "seen"
        assert not mem.nodes
    finally:
        reader.stop()
        writer.stop()


@pytest.mark.parametrize("batched", [False, True])
def test_demand_index(tmp_path, monkeypatch, batched):
    import threading

    from memory.modules.temporal import TemporalMemoryModule

    planner, writer = reopen(tmp_path, "capture")
    try:
        objects(planner.world_memory)
    finally:
        planner.stop()
        writer.stop()

    writer = TemporalMemoryModule(save_dir=str(tmp_path))
    writer.setup()
    writer.start()
    mem = OnlineSceneMemory()
    encoder = attach(mem)
    worker = threading.Event()
    release = threading.Event()
    ready = threading.Event()
    cached = []
    original = writer.store.cache_regions

    def cache(model, vectors):
        original(model, vectors)
        cached.extend(vectors)
        if len(cached) == 2:
            ready.set()

    def pause(image):
        if image.shape == (72, 56, 3):
            worker.set()
            assert threading.current_thread().name == "VisualMemory-index"
            release.wait(8)
        return image.mean(axis=(0, 1))

    batches = []

    def encode_many(images):
        batches.append(len(images))
        return [pause(image) for image in images]

    if batched:
        monkeypatch.setattr(encoder, "encode_images", encode_many, raising=False)
    monkeypatch.setattr(writer.store, "cache_regions", cache)
    monkeypatch.setattr(encoder, "encode_image", pause)
    mem.use_history(writer, "read", mem._vectors)
    try:
        mem.bind_context(("read", "map-a", 1))
        assert not worker.is_set()
        initial = mem.recall("cup", relative="before", **example)
        assert initial["indexing"] == {"ready": 0, "total": 2}
        assert "candidates" not in initial
        assert worker.wait(3)
        # A blocked encoder must not prevent timeline reads or schedule unrelated sites.
        assert mem.recall("cup", site="earlier")["views"][0]["sequence"] == 1
        assert mem.recall("cup", relative="before", **example)["indexing"] == initial["indexing"]
        release.set()
        assert ready.wait(5)
        page = mem.recall("cup", relative="before", **example)
        assert page["views"][0]["match"]["site"] == "earlier"
        assert set(cached) == {(1, "earlier"), (2, "wanted")}
        assert batches == ([2] if batched else [])
    finally:
        release.set()
        writer.stop()


def test_region_interfaces(planner):
    agent = AgentPlannerModule(llm_backend="mock")
    mcp = MCPServerModule()
    modules = {"SemanticPlannerModule": planner}
    agent.on_system_modules(modules)
    mcp.on_system_modules({**modules, "MCPServerModule": mcp})
    commands = []
    planner.nav_command.subscribe(commands.append)
    app = FastAPI()
    register_command_routes(app, SimpleNamespace(_all_modules={"AgentPlannerModule": agent}))
    try:
        objects(planner.world_memory)
        attach(planner.world_memory)
        args = dict(**example, exclude_sites=["later"], relative="after")
        query = dict(snapshot_id="snap_02", site="wanted", similar=True, exclude_sites=["later"], relative="after")
        with TestClient(app) as client:
            response = client.get("/api/v1/agent/memory", params=query)
            assert response.status_code == 200
            page = response.json()
            assert page == json.loads(mcp.query_memory("", **args)) == agent._tool_query_memory("", **args)
            assert [p["match"]["site"] for p in page["views"]] == ["blue"]
            tool = next(t for t in mcp._tool_list if t["name"] == "query_memory")
            assert tool["inputSchema"]["properties"]["exclude_sites"]["items"] == {"type": "string"}
            assert tool["inputSchema"]["properties"]["all_frames"]["type"] == "boolean"
            assert tool["annotations"]["readOnlyHint"]
            reply = _text(1, mcp._tool_registry["query_memory"]("cup", **args), output_schema=tool["outputSchema"])[
                "result"
            ]
            assert reply["structuredContent"]["views"] == page["views"]
            assert [part["type"] for part in reply["content"]] == ["text", "image", "image"]
            assert "base64" not in reply["content"][0]["text"]
        assert not commands and agent._active_run is None
    finally:
        agent.stop()
