"""Zero-prior 6-regime 3,000 m2 office world builder & shell-grid extractor (v3).

Reads `office_floor_3000m2.xml` strictly read-only and generates per-episode temporary overlays
covering:
- R1_DoorLockMix: visually identical unlocked vs. locked/jammed hinged doors.
- R2_MassDetourSpectrum: continuous mass/friction spectrum with visually deceptive loaded boxes.
- R3_OccludedClutter: foreground chair occluding 50% open / 50% hidden heavy obstacle.
- R4_DynamicRevisit: 2-leg restart with 50% persistent barricade / 50% dynamically cleared.
- R5_LongHorizonOffice: unscripted multi-room tour (zero stage waypoints for any method).
- R6_NegControl: pre-opened doors & off-axis clutter.
"""

from __future__ import annotations

import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np

from sim.evaluation.office_interactive_world import (
    OFFICE_XML,
    PORTALS,
    _add_free_box,
    _add_hinged_door,
    _add_jambs,
    _ensure_mats,
    _rewrite_asset_paths,
    _strip_static_leaves,
    _tune_visual_for_eval,
)

SHELL_DIM = 320
SHELL_ORIGIN = -2.0
SHELL_RES = 0.20

REGIME_LIST = (
    "R1_DoorLockMix",
    "R2_MassDetourSpectrum",
    "R3_OccludedClutter",
    "R4_DynamicRevisit",
    "R5_LongHorizonOffice",
    "R6_NegControl",
)

# Permanent building shell exclusions (dynamic/overhead/floor geoms stay out of static shell;
# static `dleaf` geoms are kept unless stripped by an active portal in `portal_keys`).
_NON_SHELL_KW = (
    "floor", "ground", "ramp", "slab", "carpet", "tact", "ceil", "light", "truss",
    "dfr_", "dfrost", "hdl_", "lintel", "plant", "bin", "sofa",
    "_ch_", "chair", "bistro_base",
)


def build_empty_shell_grid(
    xml_path: Path = OFFICE_XML,
    dim: int = SHELL_DIM,
    origin: float = SHELL_ORIGIN,
    res: float = SHELL_RES,
    *,
    portal_keys: tuple[str, ...] = (),
) -> np.ndarray:
    """Build square bool grid of permanent structural walls/piers/jambs (zero active-portal leaves/boxes/chairs)."""
    occ = np.zeros((dim, dim), dtype=bool)
    wb = ET.parse(xml_path).getroot().find("worldbody")
    assert wb is not None
    active_specs = [PORTALS[pk] for pk in portal_keys if pk in PORTALS]
    for g in wb.findall("geom"):
        if g.get("contype", "1") == "0":
            continue
        name = (g.get("name") or "").lower()
        if any(k in name for k in _NON_SHELL_KW):
            continue
        gt = g.get("type", "box")
        pos = [float(v) for v in (g.get("pos") or "0 0 0").split()]
        if "_dleaf_" in name and any(
            name.startswith(sp.strip_prefix)
            and (sp.open_min - 0.60) <= (pos[0] if sp.axis == "h" else pos[1]) <= (sp.open_max + 0.60)
            for sp in active_specs
        ):
            continue
        sz = [float(v) for v in (g.get("size") or "0.1 0.1 0.1").split()]
        if gt == "box":
            z0, z1 = pos[2] - sz[2], pos[2] + sz[2]
            if z0 >= 0.85 or z1 <= 0.08:
                continue
            x0, x1 = pos[0] - sz[0], pos[0] + sz[0]
            y0, y1 = pos[1] - sz[1], pos[1] + sz[1]
        elif gt == "cylinder":
            z0, z1 = pos[2] - sz[1], pos[2] + sz[1]
            if z0 >= 0.85 or z1 <= 0.08:
                continue
            x0, x1 = pos[0] - sz[0], pos[0] + sz[0]
            y0, y1 = pos[1] - sz[0], pos[1] + sz[0]
        else:
            continue
        ix0 = max(0, int(math.floor((x0 - origin) / res)))
        ix1 = min(dim - 1, int(math.ceil((x1 - origin) / res)))
        iy0 = max(0, int(math.floor((y0 - origin) / res)))
        iy1 = min(dim - 1, int(math.ceil((y1 - origin) / res)))
        occ[iy0 : iy1 + 1, ix0 : ix1 + 1] = True
    # Include permanent structural walnut jamb walls for active portals (leaves stay open!).
    for pk in portal_keys:
        if pk not in PORTALS:
            continue
        sp = PORTALS[pk]
        segs = []
        if sp.gap_min > sp.open_min + 0.02:
            segs.append((sp.open_min, sp.gap_min))
        if sp.gap_max > sp.gap_min and sp.open_max > sp.gap_max + 0.02:
            segs.append((sp.gap_max, sp.open_max))
        for a, b in segs:
            if sp.axis == "h":
                x0, x1, y0, y1 = a, b, sp.wall_coord - 0.08, sp.wall_coord + 0.08
            else:
                x0, x1, y0, y1 = sp.wall_coord - 0.08, sp.wall_coord + 0.08, a, b
            ix0 = max(0, int(math.floor((x0 - origin) / res)))
            ix1 = min(dim - 1, int(math.ceil((x1 - origin) / res)))
            iy0 = max(0, int(math.floor((y0 - origin) / res)))
            iy1 = min(dim - 1, int(math.ceil((y1 - origin) / res)))
            occ[iy0 : iy1 + 1, ix0 : ix1 + 1] = True
    return occ


def active_portal_keys(params: dict[str, Any]) -> tuple[str, ...]:
    reg = params["regime"]
    if reg == "R5_LongHorizonOffice":
        return ("horizon_n", "srv_s")
    if reg == "R6_NegControl":
        return ("showroom_w",) if params["neg_variant"] == "open_door" else ("lobby_e",)
    pk = params.get("portal_key")
    return (str(pk),) if pk else ()


def sample_regime_params(regime: str, seed: int) -> dict[str, Any]:
    rng = random.Random(10000 + REGIME_LIST.index(regime) * 997 + seed * 37)
    p: dict[str, Any] = {
        "regime": regime,
        "seed": int(seed),
        "init_y": rng.uniform(-0.10, 0.10),
        "goal_y": rng.uniform(-0.10, 0.10),
        "init_yaw": rng.uniform(-0.08, 0.08),
        "door_deg": rng.uniform(8.0, 18.0),
        "door_mass": rng.uniform(0.55, 1.35),
        "door_damp": rng.uniform(0.45, 0.90),
        "box_y_jit": rng.uniform(-0.07, 0.07),
        "box_mass": rng.uniform(0.45, 0.90),
        "box_fric": rng.uniform(0.28, 0.52),
        "crate_mass": rng.uniform(24.0, 34.0),
        "crate_fric": rng.uniform(0.90, 1.28),
        "chair_y": rng.uniform(-0.14, 0.14),
    }
    if regime == "R1_DoorLockMix":
        # Exact 50/50 unlocked vs visually-identical locked/jammed door across 3 portals.
        p["door_locked"] = bool(seed % 2 == 1)
        p["portal_key"] = ("horizon_n", "showroom_w", "noc_s")[seed % 3]
    elif regime == "R2_MassDetourSpectrum":
        # Continuous mass spectrum with visually identical cardboard box (light vs deceptive heavy!).
        p["portal_key"] = ("exec_s_e", "noc_s", "horizon_n", "showroom_w")[seed % 4]
        mass_bins = (0.5, 0.8, 1.4, 3.2, 6.5, 12.0, 18.0, 22.0, 26.0, 30.0, 0.6, 24.0)
        p["box_mass"] = float(mass_bins[seed % len(mass_bins)])
        p["box_fric"] = 0.35 if p["box_mass"] < 4.0 else rng.uniform(0.75, 1.20)
        p["is_deceptive_heavy"] = bool(p["box_mass"] >= 10.0)
    elif regime == "R3_OccludedClutter":
        # 50% open behind chair, 50% hidden heavy obstacle right in chair's shadow cone.
        p["has_hidden"] = bool(seed % 2 == 1)
        p["aisle_idx"] = seed % 2
    elif regime == "R4_DynamicRevisit":
        p["portal_key"] = ("exec_s_e", "noc_s", "horizon_n")[seed % 3]
        p["leg2_cleared"] = bool(seed % 2 == 1)
        p["revisit_kind"] = "locked_door" if (seed % 4 < 2) else "heavy_crate"
    elif regime == "R5_LongHorizonOffice":
        p["door1_locked"] = bool(seed % 3 == 1)
        p["box_heavy"] = bool(seed % 2 == 1)
        if p["box_heavy"]:
            p["box_mass"] = rng.uniform(22.0, 32.0)
            p["box_fric"] = rng.uniform(0.90, 1.25)
    elif regime == "R6_NegControl":
        p["neg_variant"] = "open_door" if (seed % 2 == 0) else "offset_box"
    return p


def regime_meta(params: dict[str, Any]) -> dict[str, Any]:
    reg = params["regime"]
    iy, gy, iyaw = float(params["init_y"]), float(params["goal_y"]), float(params["init_yaw"])
    bj = float(params["box_y_jit"])
    if reg == "R1_DoorLockMix":
        pk = params["portal_key"]
        if pk == "horizon_n":
            return {"init_xy": (25.50 + iy, 10.20), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (25.50 + gy, 17.60), "portal": pk, "cap_s": 58.0, "door_xy": (25.50, 13.50)}
        if pk == "showroom_w":
            return {"init_xy": (41.20, 6.90 + iy), "init_yaw": iyaw, "goal_xy": (46.50, 8.80 + gy), "portal": pk, "cap_s": 58.0, "door_xy": (44.00, 6.90)}
        return {"init_xy": (36.60 + iy, 33.40), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (36.60 + gy, 41.20), "portal": pk, "cap_s": 58.0, "door_xy": (36.60, 36.50)}

    if reg == "R2_MassDetourSpectrum":
        pk = params["portal_key"]
        if pk == "exec_s_e":
            return {"init_xy": (12.30 + iy, 33.60), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (12.30 + gy, 40.80), "portal": pk, "box_xy": (12.30 + bj, 36.50), "cap_s": 58.0}
        if pk == "noc_s":
            return {"init_xy": (36.60 + iy, 33.40), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (36.60 + gy, 41.00), "portal": pk, "box_xy": (36.60 + bj, 36.50), "cap_s": 58.0}
        if pk == "horizon_n":
            return {"init_xy": (25.50 + iy, 10.20), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (25.50 + gy, 17.60), "portal": pk, "box_xy": (25.50 + bj, 13.50), "cap_s": 58.0}
        return {"init_xy": (41.20, 6.90 + iy), "init_yaw": iyaw, "goal_xy": (46.50, 8.80 + gy), "portal": pk, "box_xy": (44.00, 6.90 + bj), "cap_s": 58.0}

    if reg == "R3_OccludedClutter":
        yc = float(params["chair_y"])
        if params["aisle_idx"] == 0:
            # Open Engineering Bullpen EW aisle (clear of Focus Desk and Huddle Table).
            return {"init_xy": (25.00, 25.00 + iy), "init_yaw": iyaw, "goal_xy": (31.00, 25.00 + gy), "chair_xy": (27.35, 25.00 + yc), "hidden_xy": (28.95, 25.00 + yc), "cap_s": 44.0}
        # Open Engineering Bullpen NS aisle.
        return {"init_xy": (26.00 + iy, 20.00), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (26.00 + gy, 27.00), "chair_xy": (26.00 + yc, 22.60), "hidden_xy": (26.00 + yc, 24.20), "cap_s": 44.0}

    if reg == "R4_DynamicRevisit":
        pk = params["portal_key"]
        if pk == "exec_s_e":
            return {"init_xy": (12.30 + iy, 33.40), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (12.30 + gy, 40.80), "portal": pk, "obj_xy": (12.30, 36.50), "cap_s": 55.0}
        if pk == "noc_s":
            return {"init_xy": (36.60 + iy, 33.40), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (36.60 + gy, 41.00), "portal": pk, "obj_xy": (36.60, 36.50), "cap_s": 55.0}
        return {"init_xy": (25.50 + iy, 10.20), "init_yaw": math.pi * 0.5 + iyaw, "goal_xy": (25.50 + gy, 17.60), "portal": pk, "obj_xy": (25.50, 13.50), "cap_s": 55.0}

    if reg == "R5_LongHorizonOffice":
        return {
            "init_xy": (25.50 + iy, 10.20),
            "init_yaw": math.pi * 0.5 + iyaw,
            "goal_xy": (26.00 + gy, 41.50),
            "door1_xy": (25.50, 13.50),
            "box_xy": (26.00 + bj, 21.00),
            "chair_xy": (26.20, 27.60 + float(params["chair_y"])),
            "door2_xy": (26.00, 36.50),
            "cap_s": 145.0,
        }

    # R6_NegControl
    if params["neg_variant"] == "open_door":
        return {"init_xy": (41.20, 6.90 + iy), "init_yaw": iyaw, "goal_xy": (46.50, 8.80 + gy), "portal": "showroom_w", "cap_s": 35.0}
    return {"init_xy": (13.00, 8.60 + iy), "init_yaw": iyaw, "goal_xy": (21.50, 8.60 + gy), "portal": "lobby_e", "box_xy": (18.20, 10.60), "cap_s": 35.0}


def build_regime_xml(params: dict[str, Any], out_path: Path, *, leg_idx: int = 1) -> Path:
    """Build temporary MuJoCo XML overlay on top of read-only office_floor_3000m2.xml."""
    root = ET.parse(OFFICE_XML).getroot()
    _rewrite_asset_paths(root)
    _tune_visual_for_eval(root)
    opt = root.find("option")
    if opt is not None:
        opt.set("timestep", "0.005")
        opt.set("integrator", "implicitfast")
    wb = root.find("worldbody")
    asset = root.find("asset")
    assert wb is not None and asset is not None
    _ensure_mats(asset)
    for b in list(wb.findall("body")):
        if b.get("name") == "robot_placeholder":
            wb.remove(b)

    reg = params["regime"]
    meta = regime_meta(params)
    reg_m: set[str] = set()
    reg_mat: set[str] = set()

    def _add_door(pk: str, name: str, jname: str, *, locked: bool = False, pre_open: bool = False) -> None:
        sp = PORTALS[pk]
        _strip_static_leaves(wb, sp)
        _add_jambs(wb, sp, pk)
        deg = float(params["door_deg"])
        if sp.axis == "v":
            # Vertical-axis portals (showroom_w) swing negative into east room.
            rng_deg = (-deg - 0.6, -deg + 0.6) if locked else ((-105.0, -82.0) if pre_open else (-105.0, 0.0))
        else:
            rng_deg = (deg - 0.6, deg + 0.6) if locked else ((82.0, 105.0) if pre_open else (0.0, 105.0))
        damp = 45.0 if locked else float(params["door_damp"])
        mass = 35.0 if locked else float(params["door_mass"])
        _add_hinged_door(wb, name, jname, sp, swing_sign=1.0, range_deg=rng_deg, mass=mass, damping=damp)

    if reg == "R1_DoorLockMix":
        _add_door(params["portal_key"], "door_1", "door_hinge", locked=bool(params["door_locked"]))

    elif reg == "R2_MassDetourSpectrum":
        pk = params["portal_key"]
        _strip_static_leaves(wb, PORTALS[pk])
        _add_jambs(wb, PORTALS[pk], pk)
        # Visually IDENTICAL cardboard box across the entire 0.5-30 kg mass spectrum!
        _add_free_box(
            wb, asset, "light_box", meta["box_xy"], (0.34, 0.34, 0.30),
            float(params["box_mass"]), float(params["box_fric"]), "box_card",
            "cardboard_box_01", 1.15, 0.0, reg_m, reg_mat,
        )

    elif reg == "R3_OccludedClutter":
        _add_free_box(
            wb, asset, "mid_chair", meta["chair_xy"], (0.22, 0.24, 0.46),
            8.5, 0.90, "chair_slate", "dining_chair_02", 0.98, 90.0, reg_m, reg_mat,
        )
        if params["has_hidden"]:
            _add_free_box(
                wb, asset, "heavy_crate", meta["hidden_xy"], (0.40, 0.36, 0.36),
                float(params["crate_mass"]), float(params["crate_fric"]), "crate_heavy",
                "metal_tool_chest", 0.95, 0.0, reg_m, reg_mat,
            )

    elif reg == "R4_DynamicRevisit":
        pk = params["portal_key"]
        cleared = (leg_idx == 2) and bool(params["leg2_cleared"])
        if params["revisit_kind"] == "locked_door":
            _add_door(pk, "door_1", "door_hinge", locked=(not cleared), pre_open=cleared)
        else:
            _strip_static_leaves(wb, PORTALS[pk])
            _add_jambs(wb, PORTALS[pk], pk)
            if not cleared:
                _add_free_box(
                    wb, asset, "heavy_crate", meta["obj_xy"], (0.42, 0.36, 0.36),
                    float(params["crate_mass"]), float(params["crate_fric"]), "crate_heavy",
                    "metal_tool_chest", 1.0, 0.0, reg_m, reg_mat,
                )

    elif reg == "R5_LongHorizonOffice":
        _add_door("horizon_n", "door_1", "door_hinge", locked=bool(params["door1_locked"]))
        _add_door("srv_s", "door_2", "door_hinge_2", locked=False)
        _add_free_box(
            wb, asset, "light_box", meta["box_xy"], (0.34, 0.34, 0.30),
            float(params["box_mass"]), float(params["box_fric"]), "box_card",
            "cardboard_box_01", 1.15, 0.0, reg_m, reg_mat,
        )
        _add_free_box(
            wb, asset, "mid_chair", meta["chair_xy"], (0.22, 0.24, 0.46),
            8.5, 0.90, "chair_slate", "dining_chair_02", 0.98, 90.0, reg_m, reg_mat,
        )

    elif reg == "R6_NegControl":
        if params["neg_variant"] == "open_door":
            _add_door("showroom_w", "door_1", "door_hinge", locked=False, pre_open=True)
        else:
            _add_door("lobby_e", "door_1", "door_hinge", locked=False, pre_open=True)
            _add_free_box(
                wb, asset, "light_box", meta["box_xy"], (0.34, 0.34, 0.30),
                0.65, 0.40, "box_card", "cardboard_box_01", 1.15, 0.0, reg_m, reg_mat,
            )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return out_path
