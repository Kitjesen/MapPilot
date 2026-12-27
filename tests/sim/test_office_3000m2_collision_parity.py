"""Collision-parity and clearance gate for office_floor_3000m2."""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

WORLD_DIR = (
    Path(__file__).resolve().parents[2]
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
)
XML_PATH = WORLD_DIR / "physics" / "office_floor_3000m2.xml"
META_PATH = WORLD_DIR / "layout_metadata.json"
MANIFEST_PATH = WORLD_DIR / "assets" / "assets_manifest.json"

FLOOR_SLAB_NAMES = frozenset({"ground_main", "srv_raised_floor", "srv_ramp"})

AABB = tuple[float, float, float, float, float, float]


def _obj_bounds(path: Path) -> tuple[float, float, float, float, float]:
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            if line.startswith("v "):
                parts = line.split()
                xs.append(float(parts[1]))
                ys.append(float(parts[2]))
                zs.append(float(parts[3]))
    if not xs:
        return (0.2, 0.2, 0.2, 0.0, 0.2)
    return (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), min(zs), max(zs))


def _load_scene_geoms() -> tuple[list[tuple[str, str, AABB]], list[tuple[str, str, str, AABB]]]:
    root = ET.parse(XML_PATH).getroot()
    manifest_models = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))["models"]

    asset_meshes: dict[str, tuple[str, tuple[float, float, float]]] = {}
    for mesh_el in root.findall("./asset/mesh"):
        sc = [float(v) for v in mesh_el.attrib.get("scale", "1 1 1").split()]
        asset_meshes[mesh_el.attrib["name"]] = (mesh_el.attrib["file"], (sc[0], sc[1], sc[2]))

    cc0_part_to_model: dict[str, str] = {}
    for model_id, mdata in manifest_models.items():
        for part in mdata["parts"]:
            cc0_part_to_model[part["mesh_name"]] = model_id

    custom_cache: dict[str, tuple[float, float, float, float, float]] = {}

    def _geom_aabb(geom: ET.Element) -> AABB | None:
        gtype = geom.attrib.get("type", "box")
        if gtype == "plane":
            return None
        if gtype == "capsule" and "fromto" in geom.attrib:
            v = [float(x) for x in geom.attrib["fromto"].split()]
            r = float(geom.attrib["size"].split()[0])
            return (
                min(v[0], v[3]) - r,
                min(v[1], v[4]) - r,
                max(v[0], v[3]) + r,
                max(v[1], v[4]) + r,
                min(v[2], v[5]) - r,
                max(v[2], v[5]) + r,
            )
        pos = [float(x) for x in geom.attrib.get("pos", "0 0 0").split()]
        euler = [float(x) for x in geom.attrib.get("euler", "0 0 0").split()]
        yaw = euler[2]
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        if gtype == "box":
            sz = [float(x) for x in geom.attrib["size"].split()]
            hx = sz[0] * c + sz[1] * s
            hy = sz[0] * s + sz[1] * c
            return (pos[0] - hx, pos[1] - hy, pos[0] + hx, pos[1] + hy, pos[2] - sz[2], pos[2] + sz[2])
        if gtype == "cylinder":
            sz = [float(x) for x in geom.attrib["size"].split()]
            r, hz = sz[0], sz[1]
            return (pos[0] - r, pos[1] - r, pos[0] + r, pos[1] + r, pos[2] - hz, pos[2] + hz)
        if gtype == "mesh":
            mname = geom.attrib["mesh"]
            frel, sc = asset_meshes[mname]
            matched_mid = None
            for pname, mid in cc0_part_to_model.items():
                if mname == pname or mname.startswith(pname + "_"):
                    matched_mid = mid
                    break
            if matched_mid is not None:
                dx, dy, dz = manifest_models[matched_mid]["dims_xyz_m"]
                dx, dy, dz = dx * sc[0], dy * sc[1], dz * sc[2]
                hx = 0.5 * (dx * c + dy * s)
                hy = 0.5 * (dx * s + dy * c)
                return (pos[0] - hx, pos[1] - hy, pos[0] + hx, pos[1] + hy, pos[2], pos[2] + dz)
            if frel not in custom_cache:
                for cand in (WORLD_DIR / "assets" / frel, WORLD_DIR / frel, WORLD_DIR / "physics" / frel):
                    if cand.is_file():
                        custom_cache[frel] = _obj_bounds(cand)
                        break
                else:
                    raise FileNotFoundError(f"Missing mesh asset: {frel}")
            dx, dy, dz, zmin, zmax = custom_cache[frel]
            hx = 0.5 * (dx * sc[0] * c + dy * sc[1] * s)
            hy = 0.5 * (dx * sc[0] * s + dy * sc[1] * c)
            return (
                pos[0] - hx,
                pos[1] - hy,
                pos[0] + hx,
                pos[1] + hy,
                pos[2] + zmin * sc[2],
                pos[2] + zmax * sc[2],
            )
        return None

    solids: list[tuple[str, str, AABB]] = []
    visuals: list[tuple[str, str, str, AABB]] = []
    for geom in root.findall("./worldbody/geom"):
        name = geom.attrib.get("name", "")
        bb = _geom_aabb(geom)
        if bb is None:
            continue
        if geom.attrib.get("contype", "1").strip() != "0":
            solids.append((name, geom.attrib.get("type", "box"), bb))
        else:
            visuals.append((name, geom.attrib.get("type", "box"), geom.attrib.get("mesh", ""), bb))
    return solids, visuals


def _max_free_span(lo: float, hi: float, blocked: list[tuple[float, float]]) -> float:
    clipped = sorted((max(lo, a), min(hi, b)) for a, b in blocked if b > lo and a < hi)
    merged: list[list[float]] = []
    for a, b in clipped:
        if not merged or a > merged[-1][1]:
            merged.append([a, b])
        else:
            merged[-1][1] = max(merged[-1][1], b)
    best = 0.0
    cursor = lo
    for a, b in merged:
        best = max(best, a - cursor)
        cursor = max(cursor, b)
    return max(best, hi - cursor)


def test_office_xml_loads_in_mujoco() -> None:
    model = mujoco.MjModel.from_xml_path(str(XML_PATH))
    assert model.ngeom > 3000

    root = ET.parse(XML_PATH).getroot()
    by_name = {g.attrib.get("name", ""): g for g in root.findall("./worldbody/geom")}
    for required_solid in ("lobby_kiosk_b", "lobby_kiosk_p", "lobby_bench_b", "bp_booth_gl"):
        assert required_solid in by_name, f"Missing expected geom {required_solid}"
        assert by_name[required_solid].attrib.get("contype", "1") != "0", (
            f"{required_solid} must be a solid collider"
        )

    dleaves = [g for n, g in by_name.items() if "_dleaf_" in n]
    assert dleaves, "Expected glass door leaf geoms"
    for leaf in dleaves:
        assert leaf.attrib.get("contype", "1") != "0", f"Door leaf {leaf.attrib['name']} must be solid"


def test_zero_uncovered_floor_visuals() -> None:
    solids, visuals = _load_scene_geoms()
    solid_obs = [
        (name, gtype, bb)
        for name, gtype, bb in solids
        if name not in FLOOR_SLAB_NAMES and bb[5] > 0.06
    ]

    uncovered: list[tuple[str, str, float, float, float, float]] = []
    for name, gtype, mesh, (x0, y0, x1, y1, z0, z1) in visuals:
        # Ignore flat floor inlays, carpets, dock pads, and tactile strips.
        if z1 <= 0.035 or (z1 - z0 <= 0.035 and z0 <= 0.14):
            continue
        # Ignore elevated wall/ceiling/monitor fixtures above robot floor collision band.
        if z0 >= 0.65:
            continue

        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        covered = False
        for _sname, _stype, (sx0, sy0, sx1, sy1, sz0, sz1) in solid_obs:
            if (sx0 - 0.08) <= cx <= (sx1 + 0.08) and (sy0 - 0.08) <= cy <= (sy1 + 0.08):
                if sz0 <= z1 and sz1 >= z0:
                    covered = True
                    break
                # Object resting on top of a solid support surface directly beneath it.
                if sz1 >= 0.16 and z0 >= sz1 - 0.10:
                    covered = True
                    break
            # Thin wall-flush trim whose entire XY footprint stays on a solid wall/box.
            if gtype == "box" and min(x1 - x0, y1 - y0) <= 0.09:
                if (
                    (sx0 - 0.08) <= x0
                    and x1 <= (sx1 + 0.08)
                    and (sy0 - 0.08) <= y0
                    and y1 <= (sy1 + 0.08)
                    and (sz0 - 0.08) <= z1
                    and (sz1 + 0.08) >= z0
                ):
                    covered = True
                    break
        if not covered:
            uncovered.append((name, mesh, round(cx, 2), round(cy, 2), round(z0, 2), round(z1, 2)))

    assert not uncovered, (
        f"Found {len(uncovered)} uncovered floor-standing visual geoms; first 10: {uncovered[:10]}"
    )


def test_pois_start_and_doorways_clear() -> None:
    solids, _visuals = _load_scene_geoms()
    meta = json.loads(META_PATH.read_text(encoding="utf-8"))
    obstacles = [
        (name, bb)
        for name, _gtype, bb in solids
        if name not in FLOOR_SLAB_NAMES
    ]

    check_points: list[tuple[str, float, float, float]] = [
        ("default_start", float(meta["default_start"][0]), float(meta["default_start"][1]), 0.0)
    ]
    for pid, info in meta["pois"].items():
        xyz = info["xyz"]
        check_points.append((f"poi:{pid}", float(xyz[0]), float(xyz[1]), float(xyz[2])))

    for label, px, py, pz in check_points:
        for name, (x0, y0, x1, y1, z0, z1) in obstacles:
            if z1 <= pz + 0.14 or z0 >= pz + 1.80:
                continue
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            dist = math.hypot(dx, dy)
            assert dist >= 0.40, (
                f"{label} at ({px}, {py}, {pz}) is only {dist:.2f}m from solid '{name}'"
            )

    # Every doorway lintel defines an exact wall opening; check clear floor width >= 0.90m.
    lintels = [(name, bb) for name, bb in obstacles if "_lintel_" in name]
    assert len(lintels) >= 15, f"Expected >= 15 doorway lintels, found {len(lintels)}"

    for lname, (lx0, ly0, lx1, ly1, _lz0, _lz1) in lintels:
        horizontal = (lx1 - lx0) >= (ly1 - ly0)
        blocked: list[tuple[float, float]] = []
        if horizontal:
            cy = 0.5 * (ly0 + ly1)
            for _name, (x0, y0, x1, y1, z0, z1) in obstacles:
                if z1 <= 0.14 or z0 >= 1.80:
                    continue
                if y1 > cy - 0.45 and y0 < cy + 0.45:
                    blocked.append((x0, x1))
            clear_w = _max_free_span(lx0, lx1, blocked)
        else:
            cx = 0.5 * (lx0 + lx1)
            for _name, (x0, y0, x1, y1, z0, z1) in obstacles:
                if z1 <= 0.14 or z0 >= 1.80:
                    continue
                if x1 > cx - 0.45 and x0 < cx + 0.45:
                    blocked.append((y0, y1))
            clear_w = _max_free_span(ly0, ly1, blocked)
        assert clear_w >= 0.90, f"Doorway {lname} clear walk width is {clear_w:.2f}m (< 0.90m)"
