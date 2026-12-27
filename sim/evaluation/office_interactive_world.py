"""3,000 m2 12-room office overlay builder and 2D A* planner for interactive navigation.

Loads `sim/packages/worlds/office_floor_3000m2/physics/office_floor_3000m2.xml` read-only,
constructs per-scenario temporary XML overlays with solid walnut portal jambs, hinged doors,
and CC0-dressed physics-enabled interactive objects, and computes real topology-derived
global paths (L_P, L_D, Delta_L) via inflated 8-connected A* with line-of-sight smoothing.
"""

from __future__ import annotations

import heapq
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from scipy.ndimage import binary_dilation

from sim.evaluation.office_scene_props import ASSETS_DIR, load_cc0_manifest, register_cc0_model

REPO_ROOT = Path(__file__).resolve().parents[2]
OFFICE_DIR = REPO_ROOT / "sim/packages/worlds/office_floor_3000m2"
OFFICE_XML = OFFICE_DIR / "physics/office_floor_3000m2.xml"
OFFICE_BOUNDS = (60.0, 50.0)
GRID_RES_M = 0.20
INFLATE_R_M = 0.48
CC0_MANIFEST = load_cc0_manifest()

SCENARIO_LIST = (
    "O1_ServerRoomDoor",
    "O2_LibraryShortDetour",
    "O3_LibraryBarricadeRevisit",
    "O4_NOCWarmCrossover",
    "O5_BoardroomMidDetour",
    "O6_BullpenZeroPrior",
    "O7_ShowroomNegControl",
    "O8_GrandOfficeTour",
)

OFFICE_BODIES = ("door_1", "door_2", "light_box", "heavy_crate", "mid_chair", "hidden_block")
_NON_OBS_KW = ("floor", "ground", "ramp", "slab", "carpet", "tact", "ceil", "light", "truss")


@dataclass(frozen=True)
class PortalSpec:
    name: str
    axis: str  # "h" (wall along x, opening in x) or "v" (wall along y, opening in y)
    wall_coord: float
    open_min: float
    open_max: float
    gap_min: float
    gap_max: float
    strip_prefix: str
    z_base: float = 0.0
    door_h: float = 1.12
    door_z0: float = 0.04


# Real office doorways narrowed cleanly to 1.40 m single portals for armless interaction.
PORTALS: dict[str, PortalSpec] = {
    "srv_s": PortalSpec("srv_s", "h", 36.50, 24.80, 27.20, 25.30, 26.70, "srv_s", door_h=1.04, door_z0=0.14),
    "exec_s_e": PortalSpec("exec_s_e", "h", 36.50, 11.10, 13.50, 11.60, 13.00, "exec_s"),
    "noc_s": PortalSpec("noc_s", "h", 36.50, 35.40, 37.80, 35.90, 37.30, "noc_s"),
    "horizon_n": PortalSpec("horizon_n", "h", 13.50, 24.20, 26.80, 24.80, 26.20, "horizon_n"),
    "showroom_w": PortalSpec("showroom_w", "v", 44.00, 5.60, 8.20, 6.20, 7.60, "showroom_w"),
    "lobby_e": PortalSpec("lobby_e", "v", 16.00, 6.80, 10.40, 7.90, 9.30, "lobby_e"),
}

_STATIC_MATS = {
    "jamb_walnut": ("0.42 0.29 0.19 1", "0.10", "0.18"),
    "door_teal": ("0.13 0.42 0.52 1", "0.22", "0.32"),
    "box_card": ("0.76 0.56 0.30 1", "0.06", "0.10"),
    "crate_heavy": ("0.70 0.19 0.15 1", "0.14", "0.22"),
    "chair_slate": ("0.26 0.34 0.44 1", "0.08", "0.14"),
    "part_steel": ("0.42 0.46 0.52 1", "0.18", "0.26"),
    "mat_brass": ("0.80 0.65 0.28 1", "0.60", "0.65"),
}


def _strip_static_leaves(wb: ET.Element, spec: PortalSpec) -> None:
    tags = ("_dleaf_", "_dfr_", "_dfrost_", "_hdl_")
    lo, hi = spec.open_min - 0.60, spec.open_max + 0.60
    for g in list(wb.findall("geom")):
        name = g.get("name") or ""
        if not name.startswith(spec.strip_prefix) or not any(t in name for t in tags):
            continue
        pos = [float(v) for v in (g.get("pos") or "0 0 0").split()]
        coord = pos[0] if spec.axis == "h" else pos[1]
        if lo <= coord <= hi:
            wb.remove(g)


def _add_jambs(wb: ET.Element, spec: PortalSpec, tag: str) -> None:
    segs: list[tuple[float, float]] = []
    if spec.gap_min > spec.open_min + 0.02:
        segs.append((spec.open_min, spec.gap_min))
    if spec.open_max > spec.gap_max + 0.02:
        segs.append((spec.gap_max, spec.open_max))
    for idx, (a, b) in enumerate(segs):
        c = 0.5 * (a + b)
        hs = 0.5 * (b - a)
        if spec.axis == "h":
            pos_s = f"{c:.3f} {spec.wall_coord:.3f} 0.900"
            sz_s = f"{hs:.3f} 0.080 0.900"
        else:
            pos_s = f"{spec.wall_coord:.3f} {c:.3f} 0.900"
            sz_s = f"0.080 {hs:.3f} 0.900"
        ET.SubElement(
            wb, "geom", name=f"w_jamb_{tag}_{idx}", type="box",
            pos=pos_s, size=sz_s, material="jamb_walnut", contype="1", conaffinity="1",
        )
    # Overhead doorway transom bar (visual framing only; high above quadruped).
    mid = 0.5 * (spec.gap_min + spec.gap_max)
    half = 0.5 * (spec.gap_max - spec.gap_min) + 0.04
    if spec.axis == "h":
        pos_l, sz_l = f"{mid:.3f} {spec.wall_coord:.3f} 1.720", f"{half:.3f} 0.095 0.085"
    else:
        pos_l, sz_l = f"{spec.wall_coord:.3f} {mid:.3f} 1.720", f"0.095 {half:.3f} 0.085"
    ET.SubElement(
        wb, "geom", name=f"trim_lintel_{tag}", type="box",
        pos=pos_l, size=sz_l, material="jamb_walnut", contype="0", conaffinity="0",
    )


def _add_hinged_door(
    wb: ET.Element,
    body_name: str,
    joint_name: str,
    spec: PortalSpec,
    *,
    swing_sign: float,
    range_deg: tuple[float, float],
    mass: float,
    damping: float,
) -> None:
    leaf_w = max(0.95, (spec.gap_max - spec.gap_min) - 0.08)
    half_w = 0.5 * leaf_w
    z_mid = spec.door_z0 + 0.5 * spec.door_h
    hz = 0.5 * spec.door_h
    if spec.axis == "h":
        # Hinged on west jamb outer corner, swings north (+y) when angle > 0.
        bx, by = spec.gap_min + 0.035, spec.wall_coord + 0.085 * swing_sign
        gpos, gsz = f"{half_w:.3f} 0.000 {z_mid:.3f}", f"{half_w:.3f} 0.032 {hz:.3f}"
        hdl_pos = f"{leaf_w - 0.14:.3f} {-0.055 * swing_sign:.3f} 0.620"
        hdl_pos2 = f"{leaf_w - 0.14:.3f} {0.055 * swing_sign:.3f} 0.620"
    else:
        # Hinged on south jamb outer corner, swings east (+x) when angle < 0.
        bx, by = spec.wall_coord + 0.085 * swing_sign, spec.gap_min + 0.035
        gpos, gsz = f"0.000 {half_w:.3f} {z_mid:.3f}", f"0.032 {half_w:.3f} {hz:.3f}"
        hdl_pos = f"{-0.055 * swing_sign:.3f} {leaf_w - 0.14:.3f} 0.620"
        hdl_pos2 = f"{0.055 * swing_sign:.3f} {leaf_w - 0.14:.3f} 0.620"
    body = ET.SubElement(wb, "body", name=body_name, pos=f"{bx:.3f} {by:.3f} 0.000")
    ET.SubElement(
        body, "joint", name=joint_name, type="hinge", axis="0 0 1",
        limited="true", range=f"{math.radians(range_deg[0]):.4f} {math.radians(range_deg[1]):.4f}",
        damping=f"{damping:.3f}", armature="0.02",
    )
    ET.SubElement(
        body, "geom", name=f"{body_name}_panel", type="box", pos=gpos, size=gsz,
        mass=f"{mass:.3f}", material="door_teal", contype="1", conaffinity="1",
        condim="3", friction="0.45 0.01 0.005",
    )
    ET.SubElement(body, "geom", name=f"{body_name}_hf", type="sphere", pos=hdl_pos, size="0.030", material="mat_brass", contype="0", conaffinity="0")
    ET.SubElement(body, "geom", name=f"{body_name}_hb", type="sphere", pos=hdl_pos2, size="0.030", material="mat_brass", contype="0", conaffinity="0")


def _add_free_box(
    wb: ET.Element,
    asset: ET.Element,
    name: str,
    xy: tuple[float, float],
    half_xyz: tuple[float, float, float],
    mass: float,
    fric: float,
    mat: str,
    mesh_id: str | None,
    mesh_scale: float,
    mesh_yaw_deg: float,
    reg_m: set[str],
    reg_mat: set[str],
) -> None:
    b = ET.SubElement(wb, "body", name=name, pos=f"{xy[0]:.3f} {xy[1]:.3f} {half_xyz[2]:.3f}")
    ET.SubElement(b, "freejoint", name=f"{name}_fj")
    grp = "4" if (mesh_id and mesh_id in CC0_MANIFEST.get("models", {})) else "1"
    ET.SubElement(
        b, "geom", name=f"{name}_col", type="box",
        size=f"{half_xyz[0]:.3f} {half_xyz[1]:.3f} {half_xyz[2]:.3f}",
        mass=f"{mass:.3f}", material=mat, group=grp, contype="1", conaffinity="1",
        condim="3", friction=f"{fric:.3f} 0.02 0.005",
    )
    if mesh_id and mesh_id in CC0_MANIFEST.get("models", {}):
        register_cc0_model(
            asset, b, CC0_MANIFEST, mesh_id, 0.0, 0.0, -half_xyz[2],
            mesh_yaw_deg, mesh_scale, f"vis_{name}", reg_m, reg_mat,
        )


def static_obs_geom_ids(model: mujoco.MjModel) -> set[int]:
    """Return all static building wall, glass, furniture, and jamb collision geom IDs."""
    out: set[int] = set()
    for g in range(model.ngeom):
        if int(model.geom_bodyid[g]) != 0 or int(model.geom_contype[g]) <= 0:
            continue
        name = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").lower()
        if any(k in name for k in _NON_OBS_KW):
            continue
        if name.startswith("w_jamb_") or name.startswith("w_div_"):
            out.add(g)
            continue
        gtype = int(model.geom_type[g])
        cz = float(model.geom_pos[g, 2])
        if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
            z_top = cz + float(model.geom_size[g, 2])
        elif gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            z_top = cz + float(model.geom_size[g, 1])
        else:
            continue
        if z_top > 0.06:
            out.add(g)
    return out


class OfficeFloorPlanner:
    """Real 0.20 m 2D occupancy grid and 8-connected A* planner over office_floor_3000m2."""

    def __init__(self, xml_path: Path = OFFICE_XML, res: float = GRID_RES_M, inflate_m: float = INFLATE_R_M) -> None:
        self.res = res
        self.inflate_m = inflate_m
        self.w = int(round(OFFICE_BOUNDS[0] / res))
        self.h = int(round(OFFICE_BOUNDS[1] / res))
        self.raw = np.zeros((self.h, self.w), dtype=np.uint8)
        self.rects: list[dict[str, Any]] = []
        root = ET.parse(xml_path).getroot()
        wb = root.find("worldbody")
        assert wb is not None
        for g in wb.findall("geom"):
            name = g.get("name") or ""
            low = name.lower()
            if g.get("contype", "1") == "0" or any(k in low for k in _NON_OBS_KW):
                continue
            gt = g.get("type", "box")
            pos = [float(v) for v in (g.get("pos") or "0 0 0").split()]
            sz = [float(v) for v in (g.get("size") or "0.1 0.1 0.1").split()]
            if gt == "box":
                z0, z1 = pos[2] - sz[2], pos[2] + sz[2]
                if z0 >= 0.85 or z1 <= 0.06:
                    continue
                x0, x1 = pos[0] - sz[0], pos[0] + sz[0]
                y0, y1 = pos[1] - sz[1], pos[1] + sz[1]
            elif gt == "cylinder":
                z0, z1 = pos[2] - sz[1], pos[2] + sz[1]
                if z0 >= 0.85 or z1 <= 0.06:
                    continue
                x0, x1 = pos[0] - sz[0], pos[0] + sz[0]
                y0, y1 = pos[1] - sz[0], pos[1] + sz[0]
            else:
                continue
            self._mark_rect(self.raw, x0, y0, x1, y1)
            self.rects.append({"name": name, "x0": round(x0, 3), "y0": round(y0, 3), "x1": round(x1, 3), "y1": round(y1, 3)})
        rad = int(math.ceil(inflate_m / res))
        yy, xx = np.ogrid[-rad : rad + 1, -rad : rad + 1]
        self._disk = (xx * xx + yy * yy) * (res * res) <= inflate_m * inflate_m + 1e-6
        self.occ = binary_dilation(self.raw > 0, structure=self._disk)

    def _mark_rect(self, grid: np.ndarray, x0: float, y0: float, x1: float, y1: float) -> None:
        ix0 = max(0, int(math.floor(x0 / self.res)))
        ix1 = min(self.w - 1, int(math.ceil(x1 / self.res)))
        iy0 = max(0, int(math.floor(y0 / self.res)))
        iy1 = min(self.h - 1, int(math.ceil(y1 / self.res)))
        grid[iy0 : iy1 + 1, ix0 : ix1 + 1] = 1

    def _to_cell(self, xy: tuple[float, float]) -> tuple[int, int]:
        return (
            max(0, min(self.w - 1, int(round(xy[0] / self.res)))),
            max(0, min(self.h - 1, int(round(xy[1] / self.res)))),
        )

    def _nearest_free(self, grid: np.ndarray, cell: tuple[int, int]) -> tuple[int, int]:
        cx, cy = cell
        if not grid[cy, cx]:
            return cell
        for r in range(1, 8):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < self.w and 0 <= ny < self.h and not grid[ny, nx]:
                        return (nx, ny)
        return cell

    def _los_free(self, grid: np.ndarray, a: tuple[int, int], b: tuple[int, int]) -> bool:
        steps = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2
        if steps == 0:
            return not grid[a[1], a[0]]
        for k in range(steps + 1):
            t = k / steps
            ix = int(round(a[0] + t * (b[0] - a[0])))
            iy = int(round(a[1] + t * (b[1] - a[1])))
            if grid[iy, ix]:
                return False
        return True

    def _smooth(self, grid: np.ndarray, cells: list[tuple[int, int]]) -> list[tuple[float, float]]:
        if len(cells) <= 2:
            return [(c[0] * self.res, c[1] * self.res) for c in cells]
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._los_free(grid, cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return [(c[0] * self.res, c[1] * self.res) for c in out]

    def plan(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        blocked_boxes: list[tuple[float, float, float, float]] | None = None,
        extra_rects: list[tuple[float, float, float, float]] | None = None,
    ) -> tuple[list[tuple[float, float]], float] | None:
        """Run inflated 8-connected A* with LOS string-pulling; return (waypoints, length_m)."""
        if extra_rects or blocked_boxes:
            raw_mod = self.raw.copy()
            for r in extra_rects or ():
                self._mark_rect(raw_mod, *r)
            for b in blocked_boxes or ():
                self._mark_rect(raw_mod, *b)
            grid = binary_dilation(raw_mod > 0, structure=self._disk)
        else:
            grid = self.occ
        s = self._nearest_free(grid, self._to_cell(start_xy))
        g = self._nearest_free(grid, self._to_cell(goal_xy))
        if grid[s[1], s[0]] or grid[g[1], g[0]]:
            return None
        pq: list[tuple[float, float, int, int]] = [(math.hypot(g[0] - s[0], g[1] - s[1]), 0.0, s[0], s[1])]
        dist: dict[tuple[int, int], float] = {s: 0.0}
        prev: dict[tuple[int, int], tuple[int, int]] = {}
        nbrs = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.41421), (1, -1, 1.41421), (-1, 1, 1.41421), (1, 1, 1.41421))
        found = False
        while pq:
            _, d, x, y = heapq.heappop(pq)
            if (x, y) == g:
                found = True
                break
            if d > dist.get((x, y), 1e12) + 1e-6:
                continue
            for dx, dy, c in nbrs:
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.w and 0 <= ny < self.h and not grid[ny, nx]:
                    nd = d + c
                    if nd < dist.get((nx, ny), 1e12):
                        dist[(nx, ny)] = nd
                        prev[(nx, ny)] = (x, y)
                        heapq.heappush(pq, (nd + math.hypot(g[0] - nx, g[1] - ny), nd, nx, ny))
        if not found:
            return None
        chain = [g]
        while chain[-1] != s:
            chain.append(prev[chain[-1]])
        chain.reverse()
        wps = self._smooth(grid, chain)
        wps[0] = start_xy
        wps[-1] = goal_xy
        length = sum(math.hypot(wps[i][0] - wps[i - 1][0], wps[i][1] - wps[i - 1][1]) for i in range(1, len(wps)))
        return wps, length

    def plan_dual(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        portal_box: tuple[float, float, float, float],
        *,
        extra_rects: list[tuple[float, float, float, float]] | None = None,
    ) -> tuple[list[tuple[float, float]] | None, float | None, list[tuple[float, float]] | None, float | None]:
        """Compute both direct (through portal) and detour (portal blocked) real A* routes."""
        p_res = self.plan(start_xy, goal_xy, extra_rects=extra_rects)
        d_res = self.plan(start_xy, goal_xy, blocked_boxes=[portal_box], extra_rects=extra_rects)
        p_wps, p_len = p_res if p_res is not None else (None, None)
        d_wps, d_len = d_res if d_res is not None else (None, None)
        return p_wps, p_len, d_wps, d_len


def office_scenario_meta(sc: str, params: dict[str, Any]) -> dict[str, Any]:
    """Return canonical poses, yaw, portal boxes, and extra divider rects per office scenario."""
    iy = float(params["init_y"])
    gy = float(params["goal_y"])
    iyaw = float(params["init_yaw"])
    bj = float(params["box_y_jit"])
    if sc == "O1_ServerRoomDoor":
        return {
            "init_xy": (26.00 + iy, 34.20),
            "init_yaw": math.pi * 0.5 + iyaw,
            "goal_xy": (26.00 + gy, 44.00),
            "portal": (25.25, 36.25, 26.75, 36.75),
            "node_xy": (26.00, 36.50),
            "cap_s": 32.0,
            "portals": ["srv_s"],
            "extra_rects": [],
        }
    if sc == "O2_LibraryShortDetour":
        return {
            "init_xy": (16.40, 34.80 + iy),
            "init_yaw": math.pi + iyaw,
            "goal_xy": (12.30 + gy, 41.60),
            "portal": (11.55, 36.25, 13.05, 36.75),
            "box_xy": (12.30 + bj, 36.45),
            "node_xy": (12.30, 36.45),
            "cap_s": 42.0,
            "portals": ["exec_s_e"],
            "extra_rects": [],
        }
    if sc == "O3_LibraryBarricadeRevisit":
        return {
            "init_xy": (12.30 + iy, 34.50),
            "init_yaw": math.pi * 0.5 + iyaw,
            "goal_xy": (12.30 + gy, 41.60),
            "portal": (11.55, 36.25, 13.05, 36.75),
            "crate_xy": (12.30, 36.40),
            "node_xy": (12.30, 36.40),
            "cap_s": 50.0,
            "portals": ["exec_s_e"],
            "extra_rects": [],
        }
    if sc == "O4_NOCWarmCrossover":
        return {
            "init_xy": (39.75, 34.80 + iy),
            "init_yaw": math.pi + iyaw,
            "goal_xy": (36.60 + gy, 41.80),
            "portal": (35.85, 36.25, 37.35, 36.75),
            "box_xy": (36.60 + bj, 36.45),
            "node_xy": (36.60, 36.45),
            "cap_s": 42.0,
            "portals": ["noc_s"],
            "extra_rects": [],
        }
    if sc == "O5_BoardroomMidDetour":
        return {
            "init_xy": (18.35, 15.65 + iy),
            "init_yaw": iyaw,
            "goal_xy": (25.50 + gy, 10.40),
            "portal": (24.75, 13.25, 26.25, 13.75),
            "box_xy": (25.50 + bj, 13.45),
            "node_xy": (25.50, 13.45),
            "cap_s": 52.0,
            "portals": ["horizon_n"],
            "extra_rects": [],
        }
    if sc == "O6_BullpenZeroPrior":
        cy = float(params["chair_y"])
        # Open 8.8 m x 5.2 m Bullpen corridor strictly between Focus Desk (x<=24.05) and Huddle Table (x>=32.80).
        return {
            "init_xy": (25.00, 25.00 + iy),
            "init_yaw": iyaw,
            "goal_xy": (30.80, 25.00 + gy),
            "chair_xy": (27.10, 25.00 + cy),
            "hid_xy": (28.25, 25.00 + cy),
            "cap_s": 34.0,
            "portals": [],
            "extra_rects": [],
        }
    if sc == "O7_ShowroomNegControl":
        if params["neg_variant"] == "open_door":
            return {
                "init_xy": (42.00, 6.90 + iy),
                "init_yaw": iyaw,
                "goal_xy": (48.20, 10.20 + gy),
                "node_xy": (44.00, 6.90),
                "cap_s": 34.0,
                "portals": ["showroom_w"],
                "extra_rects": [],
            }
        return {
            "init_xy": (10.00, 8.80 + iy),
            "init_yaw": iyaw,
            "goal_xy": (17.80, 8.80 + gy),
            "box_xy": (14.40, 11.20),
            "node_xy": (14.40, 11.20),
            "cap_s": 30.0,
            "portals": [],
            "extra_rects": [],
        }
    # O8_GrandOfficeTour: 4-zone mission (~39.3 m A* optimal, ~55 m driven: Reception -> South Blvd -> Bullpen -> Server Room +0.12 m ramp).
    # Flush partition screens narrow the central Bullpen pod gaps (x=24.6..28.4) to 1.56 m portals.
    div_b1 = (24.55, 21.08, 25.72, 21.32)
    div_b2 = (27.28, 21.08, 28.45, 21.32)
    div_c1 = (24.55, 28.68, 25.72, 28.92)
    div_c2 = (27.28, 28.68, 28.45, 28.92)
    return {
        "init_xy": (13.20, 8.60 + iy),
        "init_yaw": iyaw,
        "goal_xy": (26.00 + gy, 44.00),
        "door1_xy": (16.00, 8.60),
        "door1_portal": (15.75, 7.85, 16.25, 9.35),
        "stage2_start": (26.50, 16.00),
        "box_xy": (26.50, 21.20),
        "box_portal": (25.70, 20.95, 27.30, 21.45),
        "stage3_start": (26.50, 25.00),
        "crate_xy": (26.50, 28.80),
        "crate_portal": (25.70, 28.55, 27.30, 29.05),
        "door2_xy": (26.00, 36.50),
        "door2_portal": (25.25, 36.25, 26.75, 36.75),
        "cap_s": 145.0,
        "portals": ["lobby_e", "srv_s"],
        "extra_rects": [div_b1, div_b2, div_c1, div_c2],
    }


def _rewrite_asset_paths(root: ET.Element) -> None:
    comp = root.find("compiler")
    if comp is None:
        comp = ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    comp.set("meshdir", str(ASSETS_DIR.resolve().as_posix()))
    comp.set("texturedir", str(OFFICE_DIR.resolve().as_posix()))


def _tune_visual_for_eval(root: ET.Element, *, fovy: float = 58.0, offw: int = 1280, offh: int = 720) -> None:
    vis = root.find("visual")
    if vis is None:
        vis = ET.SubElement(root, "visual")
    glob = vis.find("global")
    if glob is None:
        glob = ET.SubElement(vis, "global")
    glob.set("fovy", f"{fovy:.1f}")
    glob.set("offwidth", str(offw))
    glob.set("offheight", str(offh))
    mp = vis.find("map")
    if mp is None:
        mp = ET.SubElement(vis, "map")
    # Preserve crisp near-plane metric depth at 0.3..18 m across the 60x50 m office.
    mp.set("znear", "0.001")
    mp.set("zfar", "3.0")


def _ensure_mats(asset: ET.Element) -> None:
    existing = {m.get("name") for m in asset.findall("material")}
    for name, (rgba, spec, shin) in _STATIC_MATS.items():
        if name not in existing:
            ET.SubElement(asset, "material", name=name, rgba=rgba, specular=spec, shininess=shin)


def build_office_scenario_xml(
    sc: str,
    params: dict[str, Any],
    out_path: Path,
    *,
    is_warmup: bool = False,
) -> Path:
    """Build a standalone temporary XML overlay for one office_floor_3000m2 scenario."""
    tree = ET.parse(OFFICE_XML)
    root = tree.getroot()
    _rewrite_asset_paths(root)
    _tune_visual_for_eval(root)
    # Match RL control physics timestep (0.005 s, 4 substeps per 0.02 s tick or implicitfast).
    opt = root.find("option")
    if opt is not None:
        opt.set("timestep", "0.005")
        opt.set("integrator", "implicitfast")
    asset = root.find("asset")
    wb = root.find("worldbody")
    assert asset is not None and wb is not None
    _ensure_mats(asset)
    # Remove placeholder body so MuJoCoEngine places the quadruped cleanly.
    for b in list(wb.findall("body")):
        if b.get("name") == "robot_placeholder":
            wb.remove(b)

    meta = office_scenario_meta(sc, params)
    reg_m: set[str] = set()
    reg_mat: set[str] = set()

    for pname in meta["portals"]:
        spec = PORTALS[pname]
        _strip_static_leaves(wb, spec)
        _add_jambs(wb, spec, pname)

    for idx, (x0, y0, x1, y1) in enumerate(meta["extra_rects"]):
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        hx, hy = 0.5 * (x1 - x0), 0.5 * (y1 - y0)
        ET.SubElement(
            wb, "geom", name=f"w_div_o8_{idx}", type="box",
            pos=f"{cx:.3f} {cy:.3f} 0.580", size=f"{hx:.3f} {hy:.3f} 0.580",
            material="part_steel", contype="1", conaffinity="1",
        )

    dm = float(params["door_mass"])
    dd = float(params["door_damp"])
    bm = float(params["box_mass"])
    bf = float(params["box_fric"])
    cm = float(params["crate_mass"])
    cf = float(params["crate_fric"])

    if sc == "O1_ServerRoomDoor":
        _add_hinged_door(wb, "door_1", "door_hinge", PORTALS["srv_s"], swing_sign=1.0, range_deg=(0.0, 105.0), mass=dm, damping=dd)
    elif sc in ("O2_LibraryShortDetour", "O4_NOCWarmCrossover", "O5_BoardroomMidDetour"):
        bxy = (meta["box_xy"][0], meta["box_xy"][1])
        if is_warmup:
            bxy = (36.60, 36.45)
        _add_free_box(wb, asset, "light_box", bxy, (0.22, 0.26, 0.20), bm, bf, "box_card", "cardboard_box_01", 1.12, 0.0, reg_m, reg_mat)
    elif sc == "O3_LibraryBarricadeRevisit":
        _add_free_box(wb, asset, "heavy_crate", meta["crate_xy"], (0.34, 0.22, 0.32), cm, cf, "crate_heavy", "metal_tool_chest", 1.0, 0.0, reg_m, reg_mat)
    elif sc == "O6_BullpenZeroPrior":
        _add_free_box(wb, asset, "mid_chair", meta["chair_xy"], (0.22, 0.24, 0.46), 8.5, 0.90, "chair_slate", "dining_chair_02", 0.98, 90.0, reg_m, reg_mat)
        _add_free_box(wb, asset, "hidden_block", meta["hid_xy"], (0.22, 0.34, 0.32), 26.0, 1.05, "crate_heavy", "metal_tool_chest", 1.0, 90.0, reg_m, reg_mat)
    elif sc == "O7_ShowroomNegControl":
        if params["neg_variant"] == "open_door":
            _add_hinged_door(wb, "door_1", "door_hinge", PORTALS["showroom_w"], swing_sign=1.0, range_deg=(-105.0, 0.0), mass=dm, damping=dd)
        else:
            _add_free_box(wb, asset, "light_box", meta["box_xy"], (0.22, 0.26, 0.20), bm, bf, "box_card", "cardboard_box_01", 1.12, 0.0, reg_m, reg_mat)
    elif sc == "O8_GrandOfficeTour":
        _add_hinged_door(wb, "door_1", "door_hinge", PORTALS["lobby_e"], swing_sign=1.0, range_deg=(-105.0, 0.0), mass=dm, damping=dd)
        _add_hinged_door(wb, "door_2", "door_hinge_2", PORTALS["srv_s"], swing_sign=1.0, range_deg=(0.0, 105.0), mass=dm, damping=dd)
        _add_free_box(wb, asset, "light_box", meta["box_xy"], (0.22, 0.26, 0.20), bm, bf, "box_card", "cardboard_box_01", 1.12, 0.0, reg_m, reg_mat)
        _add_free_box(wb, asset, "heavy_crate", meta["crate_xy"], (0.34, 0.22, 0.32), cm, cf, "crate_heavy", "metal_tool_chest", 1.0, 0.0, reg_m, reg_mat)

    out_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return out_path


def reset_office_seed(
    sc: str,
    params: dict[str, Any],
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> None:
    """Update interactive body poses, masses, frictions, and door ajar angles in-place."""
    meta = office_scenario_meta(sc, params)

    def _set_free(bname: str, xy: tuple[float, float], hz: float, mass: float | None = None, fric: float | None = None) -> None:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
        if bid < 0:
            return
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{bname}_fj")
        if jid >= 0:
            adr = int(model.jnt_qposadr[jid])
            data.qpos[adr : adr + 7] = [xy[0], xy[1], hz, 1.0, 0.0, 0.0, 0.0]
            vadr = int(model.jnt_dofadr[jid])
            data.qvel[vadr : vadr + 6] = 0.0
        if mass is not None:
            model.body_mass[bid] = mass
        if fric is not None:
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{bname}_col")
            if gid >= 0:
                model.geom_friction[gid, 0] = fric

    def _set_door(jname: str, bname: str, deg: float, mass: float, damp: float) -> None:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        if jid >= 0:
            data.qpos[int(model.jnt_qposadr[jid])] = math.radians(deg)
            data.qvel[int(model.jnt_dofadr[jid])] = 0.0
            model.dof_damping[int(model.jnt_dofadr[jid])] = damp
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
        if bid >= 0:
            model.body_mass[bid] = mass

    dm, dd = float(params["door_mass"]), float(params["door_damp"])
    bm, bf = float(params["box_mass"]), float(params["box_fric"])
    cm, cf = float(params["crate_mass"]), float(params["crate_fric"])
    ddeg = float(params["door_deg"])

    if sc == "O1_ServerRoomDoor":
        _set_door("door_hinge", "door_1", ddeg, dm, dd)
    elif sc in ("O2_LibraryShortDetour", "O4_NOCWarmCrossover", "O5_BoardroomMidDetour"):
        _set_free("light_box", meta["box_xy"], 0.20, bm, bf)
    elif sc == "O3_LibraryBarricadeRevisit":
        _set_free("heavy_crate", meta["crate_xy"], 0.32, cm, cf)
    elif sc == "O6_BullpenZeroPrior":
        _set_free("mid_chair", meta["chair_xy"], 0.46)
        _set_free("hidden_block", meta["hid_xy"], 0.32)
    elif sc == "O7_ShowroomNegControl":
        if params["neg_variant"] == "open_door":
            _set_door("door_hinge", "door_1", -88.0, dm, dd)
        else:
            _set_free("light_box", meta["box_xy"], 0.20, bm, bf)
    elif sc == "O8_GrandOfficeTour":
        _set_door("door_hinge", "door_1", -ddeg, dm, dd)
        _set_door("door_hinge_2", "door_2", ddeg, dm, dd)
        _set_free("light_box", meta["box_xy"], 0.20, bm, bf)
        _set_free("heavy_crate", meta["crate_xy"], 0.32, cm, cf)
    mujoco.mj_forward(model, data)


def export_floorplan_rects(planner: OfficeFloorPlanner, out_path: Path | None = None) -> list[dict[str, Any]]:
    if out_path is not None:
        out_path.write_text(json.dumps(planner.rects), encoding="utf-8")
    return planner.rects
