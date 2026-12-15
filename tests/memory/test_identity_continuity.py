"""Unit tests for P0 object identity continuity and DINOv3 patch extraction."""

from __future__ import annotations

import numpy as np
import pytest

from memory.spatial.episodic import SiteEvent
from memory.spatial.identity import (
    AppearanceCue,
    assess_site_identity,
    bhattacharyya_sim,
    depth_foreground_mask,
    extent_compatibility,
    extract_lab_hist,
    patch_mnn_batch_score,
    patch_mnn_score,
)
from perception.encoding.dino import DinoEncoder


def _event(snap: str, ts: float, site: str, state: str = "seen", pos=(0.0, 0.0, 0.8), seq: int = 1) -> SiteEvent:
    return SiteEvent(
        snapshot_id=snap,
        ts=ts,
        sequence=seq,
        site=site,
        label="cup",
        colour="red",
        position=pos,
        state=state,
        observed_ts=ts,
        observed_sequence=seq,
        visit=None,
        box=(10, 10, 90, 90),
    )


# Depth foreground mask isolates near object pixels from background walls.
def test_fg_mask_isolates_cup():
    depth = np.full((60, 60), 3.6, dtype=np.float32)
    depth[18:42, 20:40] = 1.15
    mask = depth_foreground_mask(depth)
    assert bool(mask[30, 30]) is True
    assert bool(mask[5, 5]) is False

    nan_depth = np.full((40, 40), np.nan, dtype=np.float32)
    fb = depth_foreground_mask(nan_depth)
    assert bool(fb[20, 20]) is True
    assert bool(fb[0, 0]) is False


# Foreground-masked Lab histograms cleanly separate red vs blue despite shared table background.
def test_lab_hist_color_separation():
    bg = np.full((64, 64, 3), (180, 180, 180), dtype=np.uint8)
    red_crop = bg.copy()
    red_crop[16:48, 16:48] = (20, 25, 220)
    blue_crop = bg.copy()
    blue_crop[16:48, 16:48] = (220, 30, 20)
    fg = np.zeros((64, 64), dtype=bool)
    fg[16:48, 16:48] = True

    h_red_a = extract_lab_hist(red_crop, fg)
    h_red_b = extract_lab_hist(red_crop, fg)
    h_blue = extract_lab_hist(blue_crop, fg)
    assert bhattacharyya_sim(h_red_a, h_red_b) > 0.999
    assert bhattacharyya_sim(h_red_a, h_blue) < 0.50


# Rust and Python fallback paths return matching MNN patch similarity metrics.
def test_patch_mnn_rust_py_parity(monkeypatch: pytest.MonkeyPatch):
    rng = np.random.default_rng(17)
    base = rng.normal(size=(16, 32)).astype(np.float32)
    other = np.vstack([base[::-1][:12] * 2.0 + 0.02 * rng.normal(size=(12, 32)).astype(np.float32), np.zeros((1, 32), dtype=np.float32)])

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_res = patch_mnn_score(base, other, min_sim=0.35)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_res = patch_mnn_score(base, other, min_sim=0.35)

    assert rs_res[2] == py_res[2]
    assert abs(rs_res[0] - py_res[0]) < 1e-6
    assert abs(rs_res[1] - py_res[1]) < 1e-6
    assert rs_res[2] >= 10


# Batch MNN patch matching across odd-sized gallery matrices matches pure-Python fallback.
def test_patch_mnn_batch_rust_py_parity(monkeypatch: pytest.MonkeyPatch):
    rng = np.random.default_rng(31)
    q = rng.normal(size=(17, 32)).astype(np.float32)
    gallery = [
        rng.normal(size=(13, 32)).astype(np.float32),
        rng.normal(size=(19, 32)).astype(np.float32),
        rng.normal(size=(5, 32)).astype(np.float32),
    ]
    gallery[1][:10] = q[:10] * 1.4 + 0.01 * rng.normal(size=(10, 32)).astype(np.float32)

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_out = patch_mnn_batch_score(q, gallery, min_sim=0.35)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_out = patch_mnn_batch_score(q, gallery, min_sim=0.35)

    assert len(rs_out) == len(py_out) == 3
    for rs_item, py_item in zip(rs_out, py_out):
        assert rs_item[2] == py_item[2]
        assert abs(rs_item[0] - py_item[0]) < 1e-6
        assert abs(rs_item[1] - py_item[1]) < 1e-6


# Sorted 3D extents tolerate yaw rotation while separating distinct object sizes.
def test_extent_scale_and_rotation():
    cup = (0.09, 0.09, 0.13)
    cup_rot45 = (0.125, 0.125, 0.13)
    crate = (0.28, 0.28, 0.30)
    assert extent_compatibility(cup, cup_rot45) >= 0.70
    assert extent_compatibility(cup, crate) < 0.55


@pytest.mark.parametrize("return_state", ["seen", "surface", "blocked"])
def test_round_trip(return_state):
    first = [_event("one", 1, "desk"), _event("three", 3, "desk", state=return_state)]
    elsewhere = [_event("two", 2, "shelf", pos=(3.0, 0, 0.8))]
    for a, b in ((first, elsewhere), (elsewhere, first), (first, first)):
        verdict = assess_site_identity(a, b)
        assert verdict.state == "uncertain_lookalike"
        assert not verdict.is_proven and verdict.needs_disambiguation


def test_clear_then_refilled():
    # A new occupant invalidates an earlier clearance as evidence for a move.
    history = [_event("a", 1, "desk"), _event("b", 2, "desk", "clear"), _event("c", 3, "desk")]
    cue = AppearanceCue(patches=np.eye(8, dtype=np.float32))
    verdict = assess_site_identity(history, [_event("d", 4, "shelf")], cue, cue, distractor_sim=0.2)
    assert verdict.state == "uncertain_lookalike"
    assert "old_site_not_cleared" in verdict.reasons


def test_view_dependent_colour():
    # COIL-100 object 27 has a green body but a red truck bed visible from one end.
    result = assess_site_identity(
        [_event("side", 1, "garage")], [_event("rear", 2, "shelf")],
        AppearanceCue(colour_tag="green"), AppearanceCue(colour_tag="red"),
    )
    assert result.state == "distinct_appearance" and "colour_tag_mismatch" in result.reasons
    assert not result.is_proven and result.needs_disambiguation


# Epistemic lattice separates co-visible twins, geometry, appearance, relocation, and uncertain swaps.
def test_identity_lattice_states(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    rng = np.random.default_rng(23)
    p_cup_a = rng.normal(size=(16, 32)).astype(np.float32)
    p_cup_b = rng.normal(size=(16, 32)).astype(np.float32)
    bg = np.full((48, 48, 3), (30, 35, 210), dtype=np.uint8)
    blue = np.full((48, 48, 3), (210, 35, 30), dtype=np.uint8)
    h_red = extract_lab_hist(bg)
    h_blue = extract_lab_hist(blue)

    # 1. Co-visible in one frame.
    v_co = assess_site_identity(
        [_event("snap_1", 10.0, "site_L", pos=(-0.1, 0.0, 0.8))],
        [_event("snap_1", 10.0, "site_R", pos=(0.25, 0.0, 0.8))],
    )
    assert v_co.state == "distinct_co_visible" and v_co.is_proven

    # 2. Geometric mismatch.
    v_geo = assess_site_identity(
        [_event("snap_1", 10.0, "site_A"), _event("snap_2", 20.0, "site_A", state="clear")],
        [_event("snap_3", 30.0, "site_B")],
        AppearanceCue(extent_m=(0.09, 0.09, 0.13)),
        AppearanceCue(extent_m=(0.26, 0.26, 0.32)),
    )
    assert v_geo.state == "distinct_geometry" and not v_geo.is_proven and v_geo.needs_disambiguation

    # 3. Appearance mismatch.
    v_app = assess_site_identity(
        [_event("snap_1", 10.0, "site_A"), _event("snap_2", 20.0, "site_A", state="clear")],
        [_event("snap_3", 30.0, "site_B")],
        AppearanceCue(lab_hist=h_red, extent_m=(0.09, 0.09, 0.13)),
        AppearanceCue(lab_hist=h_blue, extent_m=(0.09, 0.09, 0.13)),
    )
    assert v_app.state == "distinct_appearance" and not v_app.is_proven and v_app.needs_disambiguation

    # 4. Relocation candidate with clearance, patch match, and distractor margin.
    cue_a = AppearanceCue(lab_hist=h_red, patches=p_cup_a, extent_m=(0.09, 0.09, 0.13), colour_tag="red")
    cue_b = AppearanceCue(lab_hist=h_red, patches=p_cup_a, extent_m=(0.09, 0.09, 0.13), colour_tag="red")
    v_rel = assess_site_identity(
        [_event("snap_1", 10.0, "site_A"), _event("snap_2", 20.0, "site_A", state="clear")],
        [_event("snap_3", 30.0, "site_B")],
        cue_a,
        cue_b,
        distractor_sim=0.55,
    )
    assert v_rel.state == "relocated_candidate" and not v_rel.is_proven and not v_rel.needs_disambiguation

    # 5. Identical twins without clearance or strong unique patches remain uncertain_lookalike.
    v_unc = assess_site_identity(
        [_event("snap_1", 10.0, "site_A"), _event("snap_2", 15.0, "site_A", state="blocked")],
        [_event("snap_3", 20.0, "site_B")],
        AppearanceCue(lab_hist=h_red, patches=p_cup_a, extent_m=(0.09, 0.09, 0.13)),
        AppearanceCue(lab_hist=h_red, patches=p_cup_a, extent_m=(0.09, 0.09, 0.13)),
    )
    assert v_unc.state == "uncertain_lookalike" and not v_unc.is_proven and v_unc.needs_disambiguation

    # Uncorrelated patch patterns on same-color lookalikes refute match.
    v_diff_p = assess_site_identity(
        [_event("snap_1", 10.0, "site_A"), _event("snap_2", 20.0, "site_A", state="clear")],
        [_event("snap_3", 30.0, "site_B")],
        AppearanceCue(lab_hist=h_red, patches=p_cup_a),
        AppearanceCue(lab_hist=h_red, patches=p_cup_b),
    )
    assert v_diff_p.state == "distinct_appearance" and not v_diff_p.is_proven and v_diff_p.needs_disambiguation


# DINOv3 patch extractor skips register tokens and isolates foreground patches.
def test_dino_patch_extraction():
    torch = pytest.importorskip("torch")
    from types import SimpleNamespace

    grid_side = 336 // 16
    n_spatial = grid_side * grid_side
    tokens = torch.zeros((1, 1 + 4 + n_spatial, 384), dtype=torch.float32)
    tokens[0, 0, 0] = 2.0  # CLS
    tokens[0, 1:5, 1] = 9.0  # register tokens that must be skipped
    for r in range(grid_side):
        for c in range(grid_side):
            idx = 5 + r * grid_side + c
            tokens[0, idx, 2] = 1.0
            tokens[0, idx, 3] = float(r == 10 and c == 10)

    class _DummyModel:
        device = torch.device("cpu")

        def __call__(self, pixel_values):
            assert tuple(pixel_values.shape) == (1, 3, 336, 336)
            return SimpleNamespace(last_hidden_state=tokens)

    enc = DinoEncoder(input_size=336)
    enc._model = _DummyModel()
    crop = np.full((84, 84, 3), 120, dtype=np.uint8)
    fg = np.zeros((84, 84), dtype=bool)
    fg[20:60, 20:60] = True

    cls_vec, patches = enc.encode_with_patches(crop, fg_mask=fg)
    assert cls_vec.shape == (384,)
    assert abs(float(np.linalg.norm(cls_vec)) - 1.0) < 1e-5
    # Register token dim-1 signal must never leak into spatial patches.
    assert float(np.max(np.abs(patches[:, 1]))) == 0.0
    assert 4 <= patches.shape[0] < n_spatial

    # Tiny mask falls back to central 60% spatial grid.
    tiny = np.zeros((84, 84), dtype=bool)
    tiny[40, 40] = True
    _, fb_patches = enc.encode_with_patches(crop, fg_mask=tiny)
    assert fb_patches.shape[0] > 50 and fb_patches.shape[0] < n_spatial


# Multi-view gallery matches across viewpoints when the latest observation hides the distinguishing patch.
def test_assess_site_identity_multiview_gallery():
    rng = np.random.default_rng(41)
    p_front = rng.normal(size=(16, 32)).astype(np.float32)
    p_back = rng.normal(size=(16, 32)).astype(np.float32)
    p_plain = rng.normal(size=(16, 32)).astype(np.float32)

    ev_a = [
        _event("snap_1", 10.0, "site_A", seq=1),
        _event("snap_2", 15.0, "site_A", seq=2),
        _event("snap_3", 20.0, "site_A", state="clear", seq=3),
    ]
    ev_b = [_event("snap_4", 30.0, "site_B", seq=4)]

    gal_a = [
        AppearanceCue(patches=p_front, extent_m=(0.09, 0.09, 0.13), colour_tag="red"),
        AppearanceCue(patches=p_back, extent_m=(0.09, 0.09, 0.13), colour_tag="red"),
    ]
    v_match = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.45,
        gallery_a=gal_a,
        gallery_b=[AppearanceCue(patches=p_front, extent_m=(0.09, 0.09, 0.13), colour_tag="red")],
    )
    assert v_match.state == "relocated_candidate" and not v_match.needs_disambiguation

    v_plain = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.45,
        gallery_a=gal_a,
        gallery_b=[AppearanceCue(patches=p_plain, extent_m=(0.09, 0.09, 0.13), colour_tag="red")],
    )
    assert v_plain.state == "distinct_appearance"

    v_close_distractor = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.96,
        gallery_a=gal_a,
        gallery_b=[AppearanceCue(patches=p_front, extent_m=(0.09, 0.09, 0.13), colour_tag="red")],
    )
    assert v_close_distractor.state == "uncertain_lookalike" and v_close_distractor.needs_disambiguation


# Coarse single-hue tag flips across viewpoints must not override a strongly compatible Lab histogram.
def test_multicolor_tag_flip_defers_to_lab_hist():
    rng = np.random.default_rng(73)
    patches = rng.normal(size=(16, 32)).astype(np.float32)
    fg = np.ones((32, 32), dtype=bool)
    red_blue = np.full((32, 32, 3), (20, 25, 210), dtype=np.uint8)
    red_blue[:, :14] = (210, 40, 20)
    plain_blue = np.full((32, 32, 3), (220, 30, 20), dtype=np.uint8)
    hist_rb = extract_lab_hist(red_blue, fg)
    hist_blue = extract_lab_hist(plain_blue, fg)

    ev_a = [_event("snap_1", 10.0, "site_A", seq=1), _event("snap_2", 20.0, "site_A", state="clear", seq=2)]
    ev_b = [_event("snap_3", 30.0, "site_B", seq=3)]

    v_compat = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.45,
        cue_a=AppearanceCue(lab_hist=hist_rb, patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="blue"),
        cue_b=AppearanceCue(lab_hist=hist_rb, patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="red"),
    )
    assert v_compat.state == "relocated_candidate" and not v_compat.needs_disambiguation

    v_no_hist = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.45,
        cue_a=AppearanceCue(patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="blue"),
        cue_b=AppearanceCue(patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="red"),
    )
    assert v_no_hist.state == "distinct_appearance" and "colour_tag_mismatch" in v_no_hist.reasons

    v_low_sim = assess_site_identity(
        ev_a, ev_b, distractor_sim=0.45,
        cue_a=AppearanceCue(lab_hist=hist_rb, patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="red"),
        cue_b=AppearanceCue(lab_hist=hist_blue, patches=patches, extent_m=(0.09, 0.09, 0.13), colour_tag="blue"),
    )
    assert v_low_sim.state == "distinct_appearance" and "colour_tag_mismatch" in v_low_sim.reasons


# Rust and Python appearance extraction agree closely on Lab histograms, patches, and dominant colour.
def test_appearance_rust_py_parity(monkeypatch: pytest.MonkeyPatch):
    import cv2

    from memory.spatial.identity import extract_crop_patches, extract_frame_appearances

    rng = np.random.default_rng(19)
    bgr = rng.integers(15, 235, size=(96, 96, 3), dtype=np.uint8)
    bgr[20:76, 24:72] = (20, 30, 210)
    cv2.rectangle(bgr, (34, 34), (62, 56), (245, 245, 245), -1)
    cv2.rectangle(bgr, (38, 38), (58, 52), (225, 85, 20), -1)
    depth = np.full((96, 96), 3.2, dtype=np.float32)
    depth[20:76, 24:72] = 1.25
    crop = bgr[20:76, 24:72]
    fg = np.ones((56, 48), dtype=bool)

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_hist = extract_lab_hist(crop, fg)
    rs_patch = extract_crop_patches(crop, fg)
    rs_batch = extract_frame_appearances(bgr, depth, 1.0, [(24, 20, 72, 76)])

    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_hist = extract_lab_hist(crop, fg)
    py_patch = extract_crop_patches(crop, fg)
    py_batch = extract_frame_appearances(bgr, depth, 1.0, [(24, 20, 72, 76)])

    assert bhattacharyya_sim(rs_hist, py_hist) > 0.995
    assert rs_patch is not None and py_patch is not None
    assert np.allclose(rs_patch, py_patch, atol=1e-3)
    _, sim, _ = patch_mnn_score(rs_patch, py_patch)
    assert sim > 0.99
    assert rs_batch[0][0] == py_batch[0][0] == "blue"
    assert bhattacharyya_sim(rs_batch[0][1], py_batch[0][1]) > 0.995

    tex = rng.integers(20, 235, size=(56, 48, 3), dtype=np.uint8)
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_tex = extract_crop_patches(tex, fg)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_tex = extract_crop_patches(tex, fg)
    assert rs_tex is not None and py_tex is not None
    tex_frac, tex_sim, _ = patch_mnn_score(rs_tex, py_tex)
    assert tex_frac == 1.0 and tex_sim > 0.999


# Legacy SQLite DBs without visual_frame_sites/labels backfill automatically on open.
def test_sqlite_index_backfill(tmp_path):
    from memory.storage.temporal_store import TemporalStore

    db_path = str(tmp_path / "legacy.db")
    store = TemporalStore(db_path)
    img = np.full((24, 32, 3), 80, dtype=np.uint8)
    meta = {
        "snapshot_id": "snap_01",
        "ts": 100.0,
        "sequence": 1,
        "x": 0.0,
        "y": 0.0,
        "z": 0.8,
        "yaw": 0.0,
        "room": "office",
        "labels": ["cup"],
        "verification": None,
        "objects": [],
        "reviews": [],
        "session_id": "s1",
        "source_generation": 1,
        "visit": None,
        "frame_size": [32, 24],
        "regions": [{"site": "site:1", "label": "cup", "position": [1.0, 0.0, 0.8], "conf": 0.9, "colour": "red", "box": [2, 2, 16, 16], "patch": None}],
    }
    store.save_view(number=1, map_id="map-a", epoch=1, meta=meta, thumbnail=img, capacity=10)
    conn = store._get_conn()
    conn.execute("DELETE FROM visual_frame_sites")
    conn.execute("DELETE FROM visual_frame_labels")
    conn.execute("PRAGMA user_version = 0")
    conn.commit()
    store.close()

    reopened = TemporalStore(db_path)
    try:
        assert reopened._get_conn().execute("PRAGMA user_version").fetchone()[0] == 2
        assert len(list(reopened.site_history("map-a", 1, sites=("site:1",)))) == 1
        assert len(reopened.load_views("map-a", 1, limit=4, labels=("cup",))) == 1
    finally:
        reopened.close()
