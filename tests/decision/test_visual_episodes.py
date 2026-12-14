"""Captures, sightings and support from geometry have distinct meanings in recall."""

from __future__ import annotations

import json
import time
from dataclasses import replace

import pytest

from tests.decision.test_scene_changes import desk, reopen
from tests.decision.test_scene_changes import planner as planner


def test_last_support(planner):
    t = time.time() - 0.35
    memory = planner.world_memory
    for seq in range(1, 12):
        planner.observation._deliver(desk(t + seq / 100, seq, 130, visible=seq < 5))
    # The first four captures have a detection. 5 through 11 support only its surface.
    planner.observation._deliver(desk(t + 0.12, 12))
    shots = memory.snapshots
    assert [v.sequence for v in shots] == [1, 4, 5, 11, 12]
    assert [r["state"] for v in shots for r in v.reviews] == ["surface", "surface", "clear"]
    current = memory.recall("cup")["evidence"][0]
    assert current["observed_sequence"] == 4
    assert current["snapshot_id"] == shots[1].snapshot_id
    assert current["last_seen_ts"] == pytest.approx(t + 0.04, abs=0.0001, rel=0)
    assert current["change_window"] == {
        "after_ts": t + 0.11,
        "by_ts": t + 0.12,
        "support": "surface",
        "from_snapshot": shots[3].snapshot_id,
        "to_snapshot": shots[4].snapshot_id,
    }
    assert not memory.nodes


def test_support_before_occlusion(planner):
    t = time.time() - 0.3
    memory = planner.world_memory
    for seq in range(1, 10):
        planner.observation._deliver(desk(t + seq / 100, seq, 130))
    assert len(memory.snapshots) == 1
    cover = desk(t + 0.10, 10)
    cover.depth.data.fill(1.0)
    planner.observation._deliver(cover)
    planner.observation._deliver(desk(t + 0.11, 11))
    assert [s.sequence for s in memory.snapshots] == [1, 9, 10, 11]
    before = memory.recall("杯子", as_of=cover.source_ts)["evidence"][0]
    assert before["state"] == "blocked" and "change_window" not in before
    interval = memory.recall("杯子")["evidence"][0]["change_window"]
    assert interval["support"] == "seen" and interval["after_ts"] == t + 0.09
    assert interval["by_ts"] == t + 0.11


def test_distinct_colour(planner):
    t = time.time() - 0.2
    memory = planner.world_memory
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2, 130, colour=(220, 10, 10)))
    red = memory.recall("红色杯子")
    assert [(r["colour"], r["state"]) for r in red["evidence"]] == [("red", "appearance_changed")]
    assert [r["sequence"] for r in red["views"][:2]] == [1, 2]
    assert [r["state"] for r in memory.recall("blue mug")["evidence"]] == ["seen"]
    assert len(memory.recall("杯子")["evidence"]) == 2


def test_chronology(planner):
    t = time.time() - 0.3
    mem = planner.world_memory
    for i in range(1, 7):
        obs = desk(t + i / 100, i, 130, visible=i < 4)
        if i == 6:
            obs.depth.data.fill(1.0)
        planner.observation._deliver(obs)
    planner.observation._deliver(desk(t + 0.07, 7))
    page = mem.recall("杯子", timeline=True)
    assert [v["sequence"] for v in page["views"]] == [1, 3, 5, 6, 7]
    assert [v["events"][0]["state"] for v in page["views"]] == ["seen", "seen", "surface", "blocked", "clear"]
    assert page["total_frames"] == 5 and "next_after" not in page
    assert page["evidence"][0]["surface_ts"] == t + 0.05
    earlier = mem.recall("cup", since=t + 0.03, as_of=t + 0.06)
    assert earlier["timeline"] and [v["sequence"] for v in earlier["views"]] == [3, 5, 6]
    assert earlier["evidence"][0]["state"] == "blocked"
    assert "change_window" not in earlier["evidence"][0]
    later = mem.recall("cup", since=t + 0.06)
    assert [v["sequence"] for v in later["views"]] == [6, 7]
    assert "change_window" not in later["evidence"][0]
    assert "first_snapshot_id" not in later["evidence"][0]
    assert mem.recall("cup", since=t + 1)["views"] == []
    assert mem.recall("cup", since=t, as_of=t - 1)["error"] == "invalid_time_range"
    assert mem.recall("cup", timeline=True, similar_to="snap_01")["error"] == "choose_timeline_or_similarity"


def test_sheet_and_boxes(planner):
    import base64

    import cv2
    import numpy as np

    mem = planner.world_memory
    t = time.time() - 0.2
    planner.observation._deliver(desk(t, 1, 130))
    planner.observation._deliver(desk(t + 0.1, 2))
    page = mem.recall("cup", timeline=True)
    image = base64.b64decode(page["image_data_url"].split(",")[1])
    sheet = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR)
    assert page["sheet_size"] == [sheet.shape[1], sheet.shape[0]] == [640, 264]
    a, b = page["views"]
    assert a["frame_size"] == b["frame_size"] == [320, 240]
    assert a["image_rect"] == [0, 24, 320, 240]
    assert b["image_rect"] == [320, 24, 320, 240]
    assert a["events"][0]["box"] == [114, 94, 146, 140]
    assert b["events"][0]["box"] == [125, 109, 136, 126]
    for view, snap in zip(page["views"], mem.snapshots):
        x, y, w, h = view["image_rect"]
        crop = sheet[y : y + h, x : x + w]
        # Each crop should match its own source more closely than the other photo.
        other = mem.snapshots[1] if snap.sequence == 1 else mem.snapshots[0]
        assert cv2.norm(crop, snap.bgr) < cv2.norm(crop, other.bgr)
    one = mem.recall("cup", timeline=True, as_of=t)
    assert one["sheet_size"] == [320, 240]
    assert one["views"][0]["image_rect"] == [0, 0, 320, 240]


def test_same_label_sites(planner):
    t = time.time() - 0.3
    mem = planner.world_memory
    for i, centres in enumerate(((130, 180), (180,), (130, 180)), 1):
        planner.observation._deliver(desk(t + i / 100, i, *centres))
    all_cups = mem.recall("cup", timeline=True)
    assert len(all_cups["evidence"]) == 3
    assert "comparison" not in all_cups
    pair = mem.recall("cup", timeline=True, as_of=t + 0.02)
    comparison = pair["comparison"]
    assert comparison["kind"] == "co_visible"
    assert comparison["snapshots"] == ["snap_01", "snap_01"]
    assert comparison["distance_m"] == pytest.approx(50 / 130, abs=0.001)
    old = next(r for r in all_cups["evidence"] if r["state"] == "clear")
    one = mem.recall("杯子", site=old["site"])
    assert one["evidence"] == [old]
    assert "comparison" not in one
    assert [v["sequence"] for v in one["views"]] == [1, 2]
    assert [v["label_match"] for v in one["views"]] == [True, False]
    assert all([e["site"] for e in v["events"]] == [old["site"]] for v in one["views"])
    other = mem.recall("", timeline=True, snapshot_id="snap_03")
    assert len(other["evidence"]) == 2
    assert all(r["state"] == "seen" and r["site"] != old["site"] for r in other["evidence"])
    assert sorted(r["first_seen_ts"] for r in other["evidence"]) == [t + 0.01, t + 0.03]


def test_recovered_sighting(planner):
    t = time.time() - 0.3
    for i in range(1, 6):
        obs = desk(t + i / 100, i, 130, visible=i != 3)
        if i == 3:
            obs.depth.data.fill(1.0)
        planner.observation._deliver(obs)
    page = planner.world_memory.recall("cup", timeline=True)
    assert [v["sequence"] for v in page["views"]] == [1, 2, 3, 4, 5]
    assert [v["events"][0]["state"] for v in page["views"]] == ["seen", "seen", "blocked", "seen", "seen"]
    assert page["evidence"][0]["state"] == "seen"
    assert "change_window" not in page["evidence"][0]
    gap = page["evidence"][0]["last_occlusion"]
    assert gap == {
        "from_snapshot": page["views"][1]["snapshot_id"],
        "blocked_snapshot": page["views"][2]["snapshot_id"],
        "to_snapshot": page["views"][3]["snapshot_id"],
        "after_ts": t + 0.02,
        "by_ts": t + 0.04,
    }
    until = planner.world_memory.recall("cup", snapshot_id=gap["blocked_snapshot"], relative="through")
    assert until["evidence"][0]["state"] == "blocked"
    assert "last_occlusion" not in until["evidence"][0]


def test_live_citation(planner):
    mem = planner.world_memory
    t = time.time() - 0.2
    for i in range(1, 5):
        planner.observation._deliver(desk(t + i / 100, i, 130))
    visits = [(n.node_id, n.visits, n.snapshot_id) for n in mem.visited_nodes]
    page = mem.recall("cup", timeline=True)
    last = page["views"][-1]
    assert last["sequence"] == 4 and len(mem.snapshots) == 1
    selected = last["snapshot_id"]
    assert mem.get_snapshot(selected).sequence == 4
    assert mem.recall("cup", snapshot_id=selected)["views"][0]["sequence"] == 4
    planner.observation._deliver(desk(t + 0.05, 5, 130))
    assert mem.get_snapshot(selected).sequence == 4
    assert [(n.node_id, n.visits, n.snapshot_id) for n in mem.visited_nodes] == visits
    planner.observation._deliver(desk(t + 0.06, 6))
    assert mem.recall("cup", snapshot_id=selected)["views"][0]["ts"] == t + 0.04


def test_colour_window(planner):
    t = time.time() - 0.2
    for i in range(1, 4):
        planner.observation._deliver(desk(t + i / 100, i, 130, visible=i == 1))
    planner.observation._deliver(desk(t + 0.04, 4, 130, colour=(200, 10, 10)))
    page = planner.world_memory.recall("红杯", timeline=True)
    assert [v["sequence"] for v in page["views"]] == [1, 4]
    window = page["evidence"][0]["change_window"]
    assert window["after_ts"] == t + 0.01 and window["support"] == "seen"
    assert window["from_snapshot"] == page["views"][0]["snapshot_id"]


def test_archive_pages(tmp_path):
    first, writer = reopen(tmp_path, "test-session")
    t = time.time() - 0.4
    try:
        for i in range(1, 55):
            obs = desk(t + i / 200, i, *((130,) if i % 2 else ()))
            first.record_view_snapshot(obs)
        assert len(first.world_memory.snapshots) == 48
    finally:
        first.stop()
        writer.stop()
    restored, writer = reopen(tmp_path, "next-day")
    try:
        mem = restored.world_memory
        page = mem.recall("cup", timeline=True)
        assert page["total_frames"] == 54
        frames = []
        while True:
            sites = {r["site"] for r in page["evidence"]}
            for v in page["views"]:
                assert v["archived"] and v["events"][0]["site"] in sites
                frames.append(v["sequence"])
            if "next_after" not in page:
                break
            page = mem.recall("cup", timeline=True, after=page["next_after"])
        assert frames == list(range(1, 55))
        old = mem.recall("", timeline=True, snapshot_id="snap_01")
        assert [v["sequence"] for v in old["views"]] == [1, 2]
        assert old["evidence"][0]["change_window"]["by_ts"] == t + 0.01
        assert old["views"][0]["frame_size"] == [320, 240]
        assert old["views"][1]["events"][0]["box"] == [125, 109, 136, 126]
        assert [v["sequence"] for v in mem.recall("cup", since=t + 0.01, as_of=t + 0.02)["views"]] == [2, 3, 4]
        mem.bind_context(("next-day", "map-a", 2))
        assert not mem.recall("cup", timeline=True)["views"]
        assert not mem.nodes
    finally:
        restored.stop()
        writer.stop()


def test_overnight_recall(tmp_path):
    old, writer = reopen(tmp_path, "evening")
    yesterday = time.time() - 86400
    try:
        old.record_view_snapshot(replace(desk(yesterday, 1, 130), product_session_id="evening"))
    finally:
        old.stop()
        writer.stop()
    current, writer = reopen(tmp_path, "morning")
    try:
        mem = current.world_memory
        now = time.time() - 0.2
        for seq, centres in enumerate(((), (180,)), 1):
            current.observation._deliver(replace(desk(now + seq / 100, seq, *centres), product_session_id="morning"))
        history = mem.recall("红杯", timeline=True)
        assert [v["archived"] for v in history["views"]] == [True, False, False]
        assert [v["sequence"] for v in history["views"]] == [1, 1, 2]
        new, previous = history["evidence"]
        assert previous["change_window"]["after_ts"] == yesterday
        assert previous["change_window"]["by_ts"] == now + 0.01
        assert new["site"] != previous["site"] and new["state"] == "seen"
        compare = history["comparison"]
        assert compare["kind"] == "seen_after_clear"
        assert compare["snapshots"] == ["snap_01", "snap_03"]
        assert compare["distance_m"] == pytest.approx(50 / 130, abs=0.001)
        assert "comparison" not in mem.recall("红杯", since=now)
        old_only = mem.recall("红杯", as_of=yesterday, timeline=True)
        assert old_only["evidence"][0]["state"] == "seen"
        today = mem.recall("红杯", since=now, site=previous["site"])
        assert [v["sequence"] for v in today["views"]] == [1]
        assert today["evidence"][0]["colour"] == "red"
        assert "change_window" not in today["evidence"][0]
        # An earlier photo can identify the site, but must not supply evidence inside today's window.
        focus = mem.recall("红杯", since=now, snapshot_id="snap_01")
        assert focus == today
        future = mem.recall("红杯", timeline=True, as_of=yesterday, snapshot_id="snap_03")
        assert future["error"] == "snapshot_unavailable"
    finally:
        current.stop()
        writer.stop()


@pytest.mark.parametrize("change_map", [False, True])
def test_last_before_close(tmp_path, change_map):
    first, writer = reopen(tmp_path, "test-session")
    try:
        t = time.time() - 0.25
        for i in range(1, 7):
            first.observation._deliver(desk(t + i / 100, i, 130, visible=i < 4))
        if change_map:
            first.world_memory.bind_context(("test-session", "map-a", 2))
            assert not first.world_memory.recall("cup", timeline=True)["views"]
    finally:
        first.stop()
        writer.stop()
    restored, writer = reopen(tmp_path, "next-day")
    try:
        restored.observation._deliver(replace(desk(time.time(), 1), product_session_id="next-day"))
        page = restored.world_memory.recall("cup", timeline=True)
        assert [v["sequence"] for v in page["views"]] == [1, 3, 6, 1]
        assert page["evidence"][0]["change_window"]["after_ts"] == t + 0.06
    finally:
        restored.stop()
        writer.stop()


def test_read_only_timeline(planner):
    from decision.modules.agent_planner import AgentPlannerModule
    from gateway.mcp_server import MCPServerModule

    class NoSearch:
        def rank_images(self, *args, **kwargs):
            pytest.fail("timeline invoked an image encoder")

        def query_location(self, *args, **kwargs):
            pytest.fail("timeline asked for a location hint")

    t = time.time() - 0.2
    commands = []
    planner.nav_command.subscribe(commands.append)
    for i, centres in enumerate(((130,), ()), 1):
        planner.observation._deliver(desk(t + i / 100, i, *centres))
    vectors = NoSearch()
    planner.world_memory._vectors = vectors
    modules = {"SemanticPlannerModule": planner, "VectorMemoryModule": vectors}
    agent = AgentPlannerModule(llm_backend="mock")
    agent.on_system_modules(modules)
    server = MCPServerModule()
    server.on_system_modules(modules)
    try:
        page = agent._tool_query_memory("杯子", timeline=True)
        assert page == json.loads(server.query_memory("杯子", timeline=True))
        options = dict(site=page["evidence"][0]["site"], since=t, as_of=t + 0.01)
        prior = agent._tool_query_memory("杯子", **options)
        assert prior == json.loads(server.query_memory("杯子", **options))
        assert len(prior["views"]) == 1 and prior["evidence"][0]["state"] == "seen"
        assert not commands
    finally:
        agent.stop()
