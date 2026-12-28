"""Contract, layout, semantic-entity, and scene-memory checks for factory_workshop@3.0.0."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import pytest
from sim.catalog import CatalogResolver
from sim.scripts.mujoco import rgbd_visual_explore_acceptance as explore_acc
from sim.tools.worlds.factory_workshop.v3_builder import build_v3_layout, validate_layout

from decision.semantic_navigation.scene_memory import OnlineSceneMemory

ROOT = Path(__file__).resolve().parents[2]
BASE_XML = ROOT / "sim/packages/worlds/factory_workshop/2.0.0/physics/campus.xml"
V3_PKG = ROOT / "sim/packages/worlds/factory_workshop/3.0.0"
V3_XML = V3_PKG / "physics/campus.xml"
V3_ENTITIES = V3_PKG / "metadata/semantic-entities.json"


def test_v3_layout_has_zero_overlaps_and_valid_clearances():
    report = validate_layout(BASE_XML, build_v3_layout())
    assert report["ok"] is True, f"Layout errors: {report['errors']}"
    assert report["zone_count"] == 7
    assert report["prop_count"] >= 50


def test_v3_world_package_and_assets_resolve_cleanly(tmp_path: Path):
    assert V3_XML.is_file(), f"Missing assembled 3.0.0 XML: {V3_XML}"
    resolver = CatalogResolver.from_repository(ROOT)
    base_session = ROOT / "sim/sessions/products/doso/thunder_v4/default.yaml"
    res2 = resolver.resolve(base_session)
    assert res2.session["world"] == "factory_workshop@2.0.0"

    v3_session = tmp_path / "v3_session.yaml"
    v3_session.write_text(
        base_session.read_text(encoding="utf-8").replace("factory_workshop@2.0.0", "factory_workshop@3.0.0"),
        encoding="utf-8",
    )
    res3 = resolver.resolve(v3_session)
    assert res3.session["world"] == "factory_workshop@3.0.0"

    tree = ET.parse(V3_XML)
    asset = tree.getroot().find("asset")
    assert asset is not None
    for el in asset:
        f = el.get("file")
        if f:
            assert (V3_XML.parent / f).is_file(), f"Missing asset file: {f}"

    model = mujoco.MjModel.from_xml_path(str(V3_XML))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert model.ngeom > 7260


def test_v3_semantic_entities_match_exploration_presets():
    assert V3_ENTITIES.is_file(), f"Missing semantic entities: {V3_ENTITIES}"
    meta = json.loads(V3_ENTITIES.read_text(encoding="utf-8"))
    target_presets = meta["target_presets"]
    for preset_key, entries in target_presets.items():
        assert preset_key in explore_acc._TARGET_PRESETS
        expected = explore_acc._TARGET_PRESETS[preset_key]
        exp_by_id = {name: (lo, hi) for name, lo, hi in expected}
        for item in entries:
            eid = item["id"]
            assert eid in exp_by_id, f"{eid} missing from _TARGET_PRESETS[{preset_key}]"
            assert exp_by_id[eid][0] == pytest.approx(tuple(item["xy_lo"]), abs=1e-3)
            assert exp_by_id[eid][1] == pytest.approx(tuple(item["xy_hi"]), abs=1e-3)


def test_v3_rooms_and_target_priors_in_scene_memory():
    mem = OnlineSceneMemory()
    # Confirmed office (desk + sofa + chair >= 2 hits) vs kitchen (refrigerator alone)
    mem.observe_landmark("desk", (72.2, 22.8, 0.75), 0.90)
    mem.observe_landmark("desk", (72.2, 22.85, 0.75), 0.92)
    mem.observe_landmark("sofa", (66.4, 23.0, 0.45), 0.88)
    mem.observe_landmark("sofa", (66.45, 23.02, 0.45), 0.89)
    mem.observe_landmark("refrigerator", (72.5, 32.5, 1.0), 0.91)
    mem.observe_landmark("refrigerator", (72.52, 32.48, 1.0), 0.90)

    # QC Lab, Electrical Room, Loading Dock, Charging Bay, Assembly Area
    for lbl, pos in (
        ("cmm machine", (83.6, 33.1, 1.2)),
        ("server rack", (33.9, 66.1, 1.1)),
        ("forklift", (93.4, 23.1, 1.1)),
        ("charging station", (52.6, 66.1, 1.0)),
        ("conveyor belt", (35.8, 31.8, 0.8)),
    ):
        mem.observe_landmark(lbl, pos, 0.88)
        mem.observe_landmark(lbl, (pos[0] + 0.05, pos[1], pos[2]), 0.90)

    assert mem.infer_zone_room(83.6, 33.1)[0] == "qc_lab"
    # "server rack" maps to server_room (explicitly aliased with electrical_room in evidence_store).
    assert mem.infer_zone_room(33.9, 66.1)[0] in {"server_room", "electrical_room"}
    assert mem.infer_zone_room(93.4, 23.1)[0] == "loading_dock"
    assert mem.infer_zone_room(52.6, 66.1)[0] == "charging_bay"
    assert mem.infer_zone_room(35.8, 31.8)[0] == "assembly_area"
    assert mem.frontier_room_prior(33.9, 66.1, "find the server rack") > 0.2
    assert mem.frontier_room_prior(93.4, 23.1, "find the yellow forklift") > 0.2
    assert mem.frontier_room_prior(33.9, 66.1, "find the warehouse storage rack") < 0.0
