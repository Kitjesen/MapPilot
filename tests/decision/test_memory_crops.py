"""A detected region can retain more pixels than a crop of the archived thumbnail."""

from __future__ import annotations

import base64
from dataclasses import replace

import cv2
import numpy as np

from memory.storage.temporal_store import TemporalStore
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat
from tests.decision.test_scene_changes import desk, reopen
from tests.decision.test_scene_changes import planner as planner


def two_mugs(ts, seq):
    obs = desk(ts, seq, 130, 180)
    bgr = cv2.resize(obs.image.data, (640, 480), interpolation=cv2.INTER_NEAREST)
    bgr[188:280, 328:392] = (215, 20, 10)
    depth = cv2.resize(obs.depth.data, (640, 480), interpolation=cv2.INTER_NEAREST)
    hits = tuple(replace(d, bbox_2d=[2 * x for x in d.bbox_2d]) for d in obs.detections)
    k = obs.camera_info
    return replace(
        obs,
        image=Image(bgr, format=ImageFormat.BGR, ts=ts),
        depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=ts),
        camera_info=CameraIntrinsics(fx=k.fx * 2, fy=k.fy * 2, cx=k.cx * 2, cy=k.cy * 2, width=640, height=480),
        detections=hits,
        scene_graph=replace(obs.scene_graph, objects=list(hits)),
    )


def pixels(page):
    data = base64.b64decode(page["image_data_url"].split(",")[1])
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


def test_archived_detail(tmp_path):
    first, writer = reopen(tmp_path, "test-session")
    try:
        first.record_view_snapshot(two_mugs(100.0, 1))
        first.record_view_snapshot(two_mugs(101.0, 2))
        site = first.world_memory.snapshots[0].regions[0].site
        live = first.world_memory.recall("", snapshot_id="snap_01", site=site, detail=True)
        assert live["detail"]["source"] == "capture" and pixels(live).shape == (92, 64, 3)
    finally:
        first.stop()
        writer.stop()
    reader, writer = reopen(tmp_path, "following-day")
    try:
        mem = reader.world_memory
        page = mem.recall("杯子", timeline=True)
        assert [v["sequence"] for v in page["views"]] == [1, 2]
        assert all(v["archived"] and not v["has_highres"] for v in page["views"])
        for photo in page["views"]:
            for index, subject in enumerate(photo["subjects"]):
                response = mem.recall("", snapshot_id=photo["snapshot_id"], site=subject["site"], detail=True)
                assert response["detail"]["source"] == "capture"
                assert response["detail"]["site"] == subject["site"]
                assert response["detail"]["size"] == [64, 92]
                assert response["views"][0]["archived"]
                image = pixels(response)
                assert image.shape == (92, 64, 3)
                assert image[40, 30, 2 if index == 0 else 0] > 180
        assert (
            mem.recall("", snapshot_id="snap_01", site=site, detail=True, as_of=99)["error"] == "snapshot_unavailable"
        )
        assert not mem.nodes
    finally:
        reader.stop()
        writer.stop()


def test_review_has_no_crop(planner):
    planner.record_view_snapshot(desk(100.0, 1, 130))
    planner.record_view_snapshot(desk(101.0, 2))
    mem = planner.world_memory
    site = mem.snapshots[0].regions[0].site
    assert mem.recall("", snapshot_id="snap_02", site=site, detail=True)["error"] == "region_unavailable"
    assert mem.recall("", snapshot_id="snap_01", detail=True)["error"] == "detail_reference_required"
    assert (
        mem.recall("", snapshot_id="snap_01", site=site, relative="after", detail=True)["error"]
        == "detail_filters_conflict"
    )


def test_thumbnail_only(tmp_path):
    # A retained photo from before local crops existed still has box coordinates.
    mod, writer = reopen(tmp_path, "older")
    try:
        mod.record_view_snapshot(two_mugs(100.0, 1))
        site = mod.world_memory.snapshots[0].regions[1].site
    finally:
        mod.stop()
        writer.stop()
    import sqlite3

    with sqlite3.connect(tmp_path / "temporal_memory.db") as db:
        db.execute("DROP TABLE visual_crops")
    db.close()
    reader, writer = reopen(tmp_path, "now")
    try:
        page = reader.world_memory.recall("", snapshot_id="snap_01", site=site, detail=True)
        assert page["detail"]["source"] == "thumbnail"
        assert page["detail"]["size"] == [32, 46]
        assert pixels(page)[20, 15, 0] > 180
    finally:
        reader.stop()
        writer.stop()


def test_late_detail(tmp_path):
    from decision.semantic_navigation.observation import ObjectTarget
    from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
    from memory.modules.temporal import TemporalMemoryModule

    writer = TemporalMemoryModule(save_dir=str(tmp_path))
    writer.setup()
    writer.start()
    mem = OnlineSceneMemory(max_highres_snapshots=2)
    mem.use_history(writer, "late")
    mem.bind_context(("boot", "desk", 1))
    bgr = np.zeros((480, 720, 3), np.uint8)
    bgr[0:240, 0:640] = (10, 20, 201)
    try:
        for n in (1, 3, 4, 2):
            region = FrameObject(ObjectTarget("", "box", (1.0, 0.0, 0.0)), 1.0, box=(0, 0, 640, 240), site="desk")
            region.measure(bgr, None)
            assert region.detail.shape == (120, 320, 3)
            assert not np.shares_memory(region.detail, bgr)
            mem.record_snapshot(bgr, 0, 0, 0, 0, ts=float(n), sequence=n, changed=True, regions=(region,))
        assert [v.sequence for v in mem.snapshots if v.regions[0].detail is not None] == [3, 4]
        assert [v.sequence for v in mem.snapshots if v.full_bgr is not None] == [3, 4]
    finally:
        writer.stop()
    # The late second capture is immediately outside the hot window, but is still a retained photo.
    store = TemporalStore(str(tmp_path / "temporal_memory.db"))
    try:
        assert store.load_crop("desk", 1, 4, "desk")[1:] == (320, 120)
    finally:
        store.close()


def test_crop_retention():
    store = TemporalStore(":memory:")
    crop = np.zeros((60, 40, 3), np.uint8)
    frame = np.zeros((240, 320, 3), np.uint8)
    try:
        for number in (1, 2, 3):
            store.save_view(
                number=number,
                map_id="a",
                epoch=1,
                meta={"ts": float(number)},
                thumbnail=frame,
                capacity=2,
                crops={"desk": crop},
            )
            assert store.load_crop("a", 1, number, "desk")
        assert store.load_crop("a", 1, 1, "desk") is None
        assert store.load_crop("a", 2, 3, "desk") is None
        assert store.load_crop("b", 1, 3, "desk") is None
        assert store.load_crop("a", 1, 3, "other") is None
        # Late metadata updates do not erase the original image.
        store.save_view(number=3, map_id="a", epoch=1, meta={"ts": 3.0}, thumbnail=frame, capacity=2)
        assert store.load_crop("a", 1, 3, "desk")
        assert store._get_conn().execute("SELECT COUNT(*) FROM visual_crops").fetchone()[0] == 2
    finally:
        store.close()
