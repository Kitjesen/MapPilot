#!/usr/bin/env python3
"""Generate the photorealistic 60m x 50m (3,000 m2) Grade-A corporate office MuJoCo 4.1 world.

Digital-Twin Realism Architecture:
- Real CC0 Poly Haven 3D meshes (potted plants, sofas, armchairs, coffee tables, bar stools,
  dining chairs, shelving, workshop tool carts, coffee cart, laptops, architect desk lamps,
  pendant lamps, books, vases, tea sets, picture frames, wall clocks, fire alarms, cameras)
  paired with custom smooth-curved .obj corporate tech meshes (Herman-Miller ergonomic swivel
  chairs, curved 34" ultrawide monitors, commercial dual-group espresso machine, beveled boat
  conference tables, floor multifunction copiers, and showroom quadruped display models).
- Full MuJoCo 4.1 PBR 3-layer materials (rgb + normal + orm) from real CC0 Poly Haven
  photography (terrazzo, travertine tiles, herringbone oak parquet, walnut & oak veneers,
  polished concrete, architectural plaster, marble, leather, and woven carpet tiles) with
  calibrated stone reflectance and soft RGBA Contact-AO grounding shadows under furniture.
- Strict physics/navigation safety isolation:
  * Structural walls, ramps, and main furniture collision proxies stay clean & fast (`contype="1"`).
  * Furniture hidden LiDAR/physics proxies live in `group="4"` (visible to Mid-360 LiDAR &
    same-source OctoMap, hidden from visual camera so sculpted 3D legs/bases render cleanly).
  * All detailed visual meshes & PBR props live in `group="2" contype="0" conaffinity="0"`
    (automatically stripped during headless physics-only runs by MuJoCoEngine).
"""

from __future__ import annotations

import json
import math
import random
import sys
from pathlib import Path
from typing import Any

PKG_DIR = Path(__file__).resolve().parent
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from build_office_meshes import build_all_custom_meshes  # noqa: E402
from generate_office_textures import generate_all_textures  # noqa: E402

XML_OUT = PKG_DIR / "physics" / "office_floor_3000m2.xml"
META_OUT = PKG_DIR / "layout_metadata.json"
TEX_DIR = PKG_DIR / "textures"
ASSETS_DIR = PKG_DIR / "assets"
MANIFEST_PATH = ASSETS_DIR / "assets_manifest.json"

FLOOR_W = 60.0
FLOOR_H = 50.0
WALL_H = 2.85
WALL_T = 0.16


class OfficeBuilder:
    def __init__(self, cc0_manifest: dict[str, Any]) -> None:
        self.cc0_models: dict[str, Any] = cc0_manifest.get("models", {})
        self.cc0_pbr: dict[str, Any] = cc0_manifest.get("pbr_textures", {})
        self.used_cc0_models: dict[str, tuple[float, float, float]] = {}  # mesh_key -> scale
        self.cc0_mesh_assets: list[str] = []
        self.cc0_tex_assets: list[str] = []
        self.cc0_mat_assets: list[str] = []
        self._registered_cc0_mats: set[str] = set()
        self._registered_cc0_meshes: set[str] = set()
        self.geoms: list[str] = []
        self.solid_boxes: list[tuple[str, float, float, float, float, float, float]] = []
        self.searchable_objects: list[dict[str, Any]] = []
        self._seq = 0
        self.rng = random.Random(20261217)

    _CC0_SEARCHABLE: dict[str, tuple[str, str]] = {
        "korean_fire_extinguisher_01": ("fire_extinguisher", "灭火器"),
        "classic_laptop": ("laptop", "笔记本电脑"),
        "plastic_thermos": ("thermos", "保温杯"),
        "vintage_electric_kettle": ("kettle", "电热水壶"),
        "metal_toolbox": ("toolbox", "手提工具箱"),
        "metal_tool_chest": ("tool_chest", "工具柜"),
        "retro_multimeter": ("multimeter", "万用表"),
        "industrial_microscope": ("microscope", "显微镜"),
        "screwdrivers_02": ("screwdrivers", "螺丝刀"),
        "cardboard_box_01": ("parcel_box", "快递纸箱"),
        "plastic_crate_02": ("plastic_crate", "周转箱"),
        "tea_set_01": ("tea_set", "茶具"),
        "ceramic_vase_01": ("vase", "花瓶"),
        "ceramic_vase_02": ("vase", "花瓶"),
        "ceramic_vase_03": ("vase", "花瓶"),
        "clipboard": ("clipboard", "文件夹"),
        "binder_notebook": ("notebook", "活页本"),
        "vintage_stapler": ("stapler", "订书机"),
        "stationery_supplies": ("stationery", "文具"),
        "book_encyclopedia_set_01": ("book_set", "书籍"),
        "WetFloorSign_01": ("wet_floor_sign", "小心地滑牌"),
        "hand_truck": ("hand_truck", "手推车"),
        "tool_cart": ("tool_cart", "移动工具车"),
        "industrial_storage_cart": ("storage_cart", "物料推车"),
        "CoffeeCart_01": ("coffee_cart", "咖啡餐车"),
        "standing_chalkboard_01": ("chalkboard", "黑板立牌"),
        "desk_lamp_arm_01": ("desk_lamp", "台灯"),
        "power_box_01": ("power_box", "配电箱"),
        "fire_alarm": ("fire_alarm", "火灾报警器"),
        "security_camera_01": ("security_camera", "安防摄像头"),
    }

    @staticmethod
    def zone_at(x: float, y: float) -> str:
        if 16.0 <= x < 19.5:
            return "west_avenue"
        if 40.5 <= x < 44.0:
            return "east_avenue"
        if y < 13.5:
            if x < 16.0:
                return "grand_reception"
            if x < 31.5:
                return "horizon_boardroom"
            if x < 40.5:
                return "nova_meeting" if y >= 6.8 else "atlas_meeting"
            return "robotics_showroom"
        if y < 17.5:
            return "south_boulevard"
        if y < 32.5:
            if x < 16.0:
                return "cafe_pantry"
            if x < 40.5:
                return "eng_bullpen"
            return "design_studio"
        if y < 36.5:
            return "north_boulevard"
        if x < 8.6:
            return "ceo_suite"
        if x < 16.0:
            return "exec_library"
        if x < 32.5:
            return "server_room"
        if x < 40.5:
            return "it_noc"
        return "mailroom_hub"

    def record_target(
        self,
        obj_id: str,
        category: str,
        label_zh: str,
        x: float,
        y: float,
        z: float,
        *,
        support: str | None = None,
        difficulty: str | None = None,
    ) -> None:
        sup = support or ("floor" if z < 0.16 else ("tabletop" if z < 1.15 else "shelf_or_wall"))
        diff = difficulty or ("easy" if sup == "floor" else ("medium" if sup == "tabletop" else "hard"))
        self.searchable_objects.append(
            {
                "id": obj_id,
                "category": category,
                "label_zh": label_zh,
                "zone": self.zone_at(x, y),
                "xyz": [round(float(x), 3), round(float(y), 3), round(float(z), 3)],
                "support": sup,
                "difficulty": diff,
            }
        )

    def _uid(self, prefix: str) -> str:
        self._seq += 1
        return f"{prefix}_{self._seq:04d}"

    def _ensure_cc0_model_assets(self, model_id: str, scale: tuple[float, float, float]) -> list[tuple[str, str]]:
        """Register scaled <mesh> and PBR <material> entries for a CC0 model once; return [(mesh_name, mat_name)]."""
        mdata = self.cc0_models.get(model_id)
        if not mdata:
            return []
        scale_tag = f"{int(round(scale[0] * 100))}_{int(round(scale[1] * 100))}_{int(round(scale[2] * 100))}"
        pairs: list[tuple[str, str]] = []
        for idx, part in enumerate(mdata["parts"]):
            mname = f"{part['mesh_name']}_s{scale_tag}"
            mat_name = f"mat_{part['mesh_name']}"
            if mname not in self._registered_cc0_meshes:
                self._registered_cc0_meshes.add(mname)
                self.cc0_mesh_assets.append(
                    f'    <mesh name="{mname}" file="{part["obj"]}" inertia="shell"'
                    f' scale="{scale[0]:.4f} {scale[1]:.4f} {scale[2]:.4f}"/>'
                )
            if mat_name not in self._registered_cc0_mats:
                self._registered_cc0_mats.add(mat_name)
                m = part["material"]
                rgba = m.get("base_rgba", [0.85, 0.85, 0.85, 1.0])
                metallic = float(m.get("metallic", 0.0))
                roughness = float(m.get("roughness", 0.65))
                layers: list[str] = []
                for role in ("rgb", "normal", "orm"):
                    if role in m:
                        tname = f"tex_{part['mesh_name']}_{role}"
                        self.cc0_tex_assets.append(
                            f'    <texture name="{tname}" type="2d" file="assets/{m[role]}"/>'
                        )
                        layers.append(f'<layer texture="{tname}" role="{role}"/>')
                if layers:
                    rgba_str = f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}"
                    if "rgb" in m:
                        # Keep true photographic albedo slightly calibrated to prevent blowout
                        rgba_str = f"0.94 0.94 0.94 {rgba[3]:.3f}"
                    self.cc0_mat_assets.append(
                        f'    <material name="{mat_name}" rgba="{rgba_str}"'
                        f' metallic="{metallic:.2f}" roughness="{roughness:.2f}">'
                        + "".join(layers)
                        + "</material>"
                    )
                else:
                    self.cc0_mat_assets.append(
                        f'    <material name="{mat_name}"'
                        f' rgba="{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}"'
                        f' metallic="{metallic:.2f}" roughness="{roughness:.2f}"/>'
                    )
            pairs.append((mname, mat_name))
        return pairs

    _CC0_ROUND_PROXIES: frozenset[str] = frozenset({
        "bar_chair_round_01",
        "coffee_table_round_01",
        "round_wooden_table_01",
        "korean_fire_extinguisher_01",
    })
    _CC0_SKIP_PROXY: frozenset[str] = frozenset({
        "modern_ceiling_lamp_01",
        "fire_alarm",
        "security_camera_01",
        "wall_clock",
        "hanging_picture_frame_01",
        "power_box_01",
        "calathea_orbifolia_01",
        "fern_02",
        "anthurium_botany_01",
        "throw_pillows_01",
    })

    def _has_solid_cover(self, x: float, y: float, z: float) -> bool:
        """Return True if an explicit solid collider already encloses (x, y, z)."""
        for _name, sx0, sy0, sx1, sy1, sz0, sz1 in self.solid_boxes:
            if (sx0 - 0.02) <= x <= (sx1 + 0.02) and (sy0 - 0.02) <= y <= (sy1 + 0.02):
                if sz0 <= z + 0.15 and sz1 >= z + 0.18:
                    return True
        return False

    def place_cc0(
        self,
        model_id: str,
        x: float,
        y: float,
        z: float = 0.0,
        *,
        yaw_deg: float = 0.0,
        scale: float | tuple[float, float, float] = 1.0,
        mat_override: str | None = None,
        ao_pad: tuple[float, float] | None = None,
        name_prefix: str | None = None,
        solid_proxy: bool = True,
    ) -> None:
        """Place a multi-part CC0 Poly Haven 3D mesh (visual group=2) grounded at (x, y, z)."""
        sc = (scale, scale, scale) if isinstance(scale, (int, float)) else scale
        pairs = self._ensure_cc0_model_assets(model_id, sc)
        if not pairs:
            return
        yaw_rad = math.radians(yaw_deg)
        euler_attr = f' euler="0 0 {yaw_rad:.5f}"' if abs(yaw_deg) > 1e-3 else ""
        pref = name_prefix or model_id
        if solid_proxy and z <= 0.20 and model_id not in self._CC0_SKIP_PROXY and not self._has_solid_cover(x, y, z):
            dims = self.cc0_models.get(model_id, {}).get("dims_xyz_m")
            if dims and len(dims) == 3:
                dx, dy, dz = float(dims[0]) * sc[0], float(dims[1]) * sc[1], float(dims[2]) * sc[2]
                if model_id in self._CC0_ROUND_PROXIES:
                    if model_id == "korean_fire_extinguisher_01":
                        rad = max(0.11, 0.44 * min(dx, dy))
                    else:
                        rad = max(0.14, 0.46 * max(dx, dy))
                    self.cyl(
                        self._uid(f"{pref}_col"), x, y, z, z + max(0.20, dz), rad,
                        "mullion_dark", solid=True, group=4,
                    )
                else:
                    xy_fill = 0.90 if "chair" in model_id else 0.95
                    hx = max(0.10, 0.5 * dx * xy_fill)
                    hy = max(0.10, 0.5 * dy * xy_fill)
                    hz = max(0.10, 0.5 * dz)
                    euler_p = (0.0, 0.0, yaw_rad) if abs(yaw_deg) > 1e-3 else None
                    self.box_center(
                        self._uid(f"{pref}_col"), (x, y, z + hz), (hx, hy, hz),
                        "mullion_dark", solid=True, euler=euler_p, group=4,
                    )
        first_id = ""
        for part_i, (mname, mat_name) in enumerate(pairs):
            use_mat = mat_override or mat_name
            gid = self._uid(pref)
            if part_i == 0:
                first_id = gid
            self.geoms.append(
                f'    <geom name="{gid}" type="mesh" mesh="{mname}"'
                f' pos="{x:.4f} {y:.4f} {z:.4f}"{euler_attr} material="{use_mat}"'
                f' group="2" contype="0" conaffinity="0"/>'
            )
        if first_id and model_id in self._CC0_SEARCHABLE:
            cat, lbl = self._CC0_SEARCHABLE[model_id]
            self.record_target(first_id, cat, lbl, x, y, z)
        if ao_pad is not None and z < 0.05:
            self.add_contact_ao(x, y, ao_pad[0], ao_pad[1], z=z + 0.0042, yaw_deg=yaw_deg)

    def place_mesh(
        self,
        mesh_name: str,
        x: float,
        y: float,
        z: float,
        material: str,
        *,
        yaw_deg: float = 0.0,
        pitch_deg: float = 0.0,
    ) -> None:
        euler_attr = ""
        if abs(yaw_deg) > 1e-3 or abs(pitch_deg) > 1e-3:
            euler_attr = f' euler="0 {math.radians(pitch_deg):.5f} {math.radians(yaw_deg):.5f}"'
        self.geoms.append(
            f'    <geom name="{self._uid(mesh_name)}" type="mesh" mesh="{mesh_name}"'
            f' pos="{x:.4f} {y:.4f} {z:.4f}"{euler_attr} material="{material}"'
            f' group="2" contype="0" conaffinity="0"/>'
        )

    def add_contact_ao(
        self,
        cx: float,
        cy: float,
        hx: float,
        hy: float,
        *,
        z: float = 0.0042,
        yaw_deg: float = 0.0,
    ) -> None:
        """MuJoCo 2D textures drop PNG alpha; rely on true directional shadow maps instead."""
        return

    def box(
        self,
        name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        z0: float,
        z1: float,
        material: str,
        *,
        solid: bool = True,
        euler: tuple[float, float, float] | None = None,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        cz = 0.5 * (z0 + z1)
        sx = 0.5 * abs(x1 - x0)
        sy = 0.5 * abs(y1 - y0)
        sz = 0.5 * abs(z1 - z0)
        if sx <= 1e-4 or sy <= 1e-4 or sz <= 1e-4:
            return
        self.box_center(name, (cx, cy, cz), (sx, sy, sz), material, solid=solid, euler=euler, condim=condim, group=group)

    def box_center(
        self,
        name: str,
        pos: tuple[float, float, float],
        size: tuple[float, float, float],
        material: str,
        *,
        solid: bool = True,
        euler: tuple[float, float, float] | None = None,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cx, cy, cz = pos
        sx, sy, sz = size
        euler_attr = f' euler="{euler[0]:.6f} {euler[1]:.6f} {euler[2]:.6f}"' if euler is not None else ""
        if solid:
            col = f'contype="1" conaffinity="1" condim="{condim}"'
            grp_attr = f' group="{group}"' if group is not None else ""
            if (cz + sz) > 0.14 and (cz - sz) < 1.8:
                if euler is None:
                    self.solid_boxes.append((name, cx - sx, cy - sy, cx + sx, cy + sy, cz - sz, cz + sz))
                elif abs(euler[0]) < 1e-4 and abs(euler[1]) < 1e-4:
                    c, s = abs(math.cos(euler[2])), abs(math.sin(euler[2]))
                    ax = sx * c + sy * s
                    ay = sx * s + sy * c
                    self.solid_boxes.append((name, cx - ax, cy - ay, cx + ax, cy + ay, cz - sz, cz + sz))
        else:
            g_id = 2 if group is None else group
            col = f'group="{g_id}" contype="0" conaffinity="0"'
            grp_attr = ""
        self.geoms.append(
            f'    <geom name="{name}" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f'{euler_attr} size="{sx:.4f} {sy:.4f} {sz:.4f}" material="{material}"{grp_attr} {col}/>'
        )

    def cyl(
        self,
        name: str,
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        radius: float,
        material: str,
        *,
        solid: bool = True,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cz = 0.5 * (z0 + z1)
        hz = 0.5 * abs(z1 - z0)
        if hz <= 1e-4 or radius <= 1e-4:
            return
        if solid:
            col = f'contype="1" conaffinity="1" condim="{condim}"'
            grp_attr = f' group="{group}"' if group is not None else ""
            if z1 > 0.14 and z0 < 1.8:
                self.solid_boxes.append((name, cx - radius, cy - radius, cx + radius, cy + radius, z0, z1))
        else:
            g_id = 2 if group is None else group
            col = f'group="{g_id}" contype="0" conaffinity="0"'
            grp_attr = ""
        self.geoms.append(
            f'    <geom name="{name}" type="cylinder" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f' size="{radius:.4f} {hz:.4f}" material="{material}"{grp_attr} {col}/>'
        )

    def capsule(
        self,
        name: str,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        radius: float,
        material: str,
        *,
        group: int = 2,
    ) -> None:
        if math.dist(p0, p1) <= 1e-4 or radius <= 1e-4:
            return
        self.geoms.append(
            f'    <geom name="{name}" type="capsule"'
            f' fromto="{p0[0]:.4f} {p0[1]:.4f} {p0[2]:.4f} {p1[0]:.4f} {p1[1]:.4f} {p1[2]:.4f}"'
            f' size="{radius:.4f}" material="{material}" group="{group}" contype="0" conaffinity="0"/>'
        )

    # -------------------------------------------------------------------------
    # Architectural Walls, Open Glass Door Leaves, Mullions & Structural Piers
    # -------------------------------------------------------------------------
    def wall_h(
        self,
        prefix: str,
        y: float,
        x0: float,
        x1: float,
        *,
        doors: list[tuple[float, float]] = (),
        glass: bool = False,
        door_swing_dir: float = 1.0,
        height: float = WALL_H,
        thick: float = WALL_T,
        mat: str | None = None,
    ) -> None:
        spans: list[tuple[float, float]] = []
        cur = x0
        for dx0, dx1 in sorted(doors):
            if dx0 > cur + 0.05:
                spans.append((cur, dx0))
            self.box(
                self._uid(f"{prefix}_lintel"),
                dx0, y - thick * 0.5, dx1, y + thick * 0.5, 2.30, height,
                "mullion_dark" if glass else "wall_plaster", solid=True,
            )
            for jx in (dx0, dx1):
                self.box(self._uid(f"{prefix}_jamb"), jx - 0.04, y - thick * 0.56, jx + 0.04, y + thick * 0.56, 0.0, 2.32, "mullion_dark", solid=False)
            self.box(self._uid(f"{prefix}_thresh"), dx0, y - 0.08, dx1, y + 0.08, -0.001, 0.004, "brass_trim", solid=False)
            self.box(self._uid(f"{prefix}_head"), dx0, y - thick * 0.56, dx1, y + thick * 0.56, 2.27, 2.33, "metal_steel", solid=False)
            # Architectural open glass double-door leaves parked cleanly open with stainless handles!
            if glass and (dx1 - dx0) >= 1.8:
                leaf_w = min(0.88, 0.34 * (dx1 - dx0))
                for side_x, inward_sign in ((dx0 + 0.06, 1.0), (dx1 - 0.06, -1.0)):
                    ly0 = y if door_swing_dir > 0 else y - leaf_w
                    ly1 = y + leaf_w if door_swing_dir > 0 else y
                    self.box(self._uid(f"{prefix}_dleaf"), side_x - 0.014, ly0, side_x + 0.014, ly1, 0.03, 2.24, "glass_wall", solid=True)
                    self.box(self._uid(f"{prefix}_dfr"), side_x - 0.022, ly0, side_x + 0.022, ly1, 0.03, 0.10, "mullion_dark", solid=False)
                    self.box(self._uid(f"{prefix}_dfrost"), side_x - 0.016, ly0 + 0.04, side_x + 0.016, ly1 - 0.04, 1.02, 1.38, "glass_frosted", solid=False)
                    # Brushed stainless long vertical pull handle
                    hy = ly1 - 0.14 if door_swing_dir > 0 else ly0 + 0.14
                    self.cyl(self._uid(f"{prefix}_hdl"), side_x + inward_sign * 0.045, hy, 0.88, 1.48, 0.014, "metal_chrome", solid=False)
            cur = max(cur, dx1)
        if cur < x1 - 0.05:
            spans.append((cur, x1))

        for sx0, sx1 in spans:
            if glass:
                self.box(self._uid(f"{prefix}_gl_base"), sx0, y - 0.055, sx1, y + 0.055, 0.0, 0.12, "mullion_dark", solid=True)
                self.box(self._uid(f"{prefix}_gl_pane"), sx0, y - 0.03, sx1, y + 0.03, 0.12, height - 0.10, "glass_wall", solid=True)
                self.box(self._uid(f"{prefix}_gl_frost"), sx0 + 0.03, y - 0.033, sx1 - 0.03, y + 0.033, 1.02, 1.38, "glass_frosted", solid=False)
                for hz in (0.98, 1.42):
                    self.box(self._uid(f"{prefix}_gl_ln"), sx0 + 0.03, y - 0.034, sx1 - 0.03, y + 0.034, hz, hz + 0.016, "glass_frosted", solid=False)
                self.box(self._uid(f"{prefix}_gl_top"), sx0, y - 0.055, sx1, y + 0.055, height - 0.10, height, "mullion_dark", solid=True)
                span_len = sx1 - sx0
                n_mul = max(1, int(round(span_len / 1.75)))
                for k in range(n_mul + 1):
                    mx = sx0 + (k / n_mul) * span_len
                    self.box(self._uid(f"{prefix}_mul"), mx - 0.035, y - 0.056, mx + 0.035, y + 0.056, 0.0, height, "mullion_dark", solid=False)
            else:
                self.box(self._uid(prefix), sx0, y - thick * 0.5, sx1, y + thick * 0.5, 0.0, height - 0.035, mat or "wall_plaster", solid=True)
                self.box(self._uid(f"{prefix}_base"), sx0, y - thick * 0.5 - 0.012, sx1, y + thick * 0.5 + 0.012, 0.0, 0.11, "walnut_wood", solid=False)
                self.box(self._uid(f"{prefix}_cap"), sx0, y - thick * 0.5 - 0.006, sx1, y + thick * 0.5 + 0.006, height - 0.035, height + 0.005, "wall_cap_slate", solid=False)

    def wall_v(
        self,
        prefix: str,
        x: float,
        y0: float,
        y1: float,
        *,
        doors: list[tuple[float, float]] = (),
        glass: bool = False,
        door_swing_dir: float = 1.0,
        height: float = WALL_H,
        thick: float = WALL_T,
        mat: str | None = None,
    ) -> None:
        spans: list[tuple[float, float]] = []
        cur = y0
        for dy0, dy1 in sorted(doors):
            if dy0 > cur + 0.05:
                spans.append((cur, dy0))
            self.box(
                self._uid(f"{prefix}_lintel"),
                x - thick * 0.5, dy0, x + thick * 0.5, dy1, 2.30, height,
                "mullion_dark" if glass else "wall_plaster", solid=True,
            )
            for jy in (dy0, dy1):
                self.box(self._uid(f"{prefix}_jamb"), x - thick * 0.56, jy - 0.04, x + thick * 0.56, jy + 0.04, 0.0, 2.32, "mullion_dark", solid=False)
            self.box(self._uid(f"{prefix}_thresh"), x - 0.08, dy0, x + 0.08, dy1, -0.001, 0.004, "brass_trim", solid=False)
            self.box(self._uid(f"{prefix}_head"), x - thick * 0.56, dy0, x + thick * 0.56, dy1, 2.27, 2.33, "metal_steel", solid=False)
            if glass and (dy1 - dy0) >= 1.8:
                leaf_w = min(0.88, 0.34 * (dy1 - dy0))
                for side_y, inward_sign in ((dy0 + 0.06, 1.0), (dy1 - 0.06, -1.0)):
                    lx0 = x if door_swing_dir > 0 else x - leaf_w
                    lx1 = x + leaf_w if door_swing_dir > 0 else x
                    self.box(self._uid(f"{prefix}_dleaf"), lx0, side_y - 0.014, lx1, side_y + 0.014, 0.03, 2.24, "glass_wall", solid=True)
                    self.box(self._uid(f"{prefix}_dfr"), lx0, side_y - 0.022, lx1, side_y + 0.022, 0.03, 0.10, "mullion_dark", solid=False)
                    self.box(self._uid(f"{prefix}_dfrost"), lx0 + 0.04, side_y - 0.016, lx1 - 0.04, side_y + 0.016, 1.02, 1.38, "glass_frosted", solid=False)
                    hx = lx1 - 0.14 if door_swing_dir > 0 else lx0 + 0.14
                    self.cyl(self._uid(f"{prefix}_hdl"), hx, side_y + inward_sign * 0.045, 0.88, 1.48, 0.014, "metal_chrome", solid=False)
            cur = max(cur, dy1)
        if cur < y1 - 0.05:
            spans.append((cur, y1))

        for sy0, sy1 in spans:
            if glass:
                self.box(self._uid(f"{prefix}_gl_base"), x - 0.055, sy0, x + 0.055, sy1, 0.0, 0.12, "mullion_dark", solid=True)
                self.box(self._uid(f"{prefix}_gl_pane"), x - 0.03, sy0, x + 0.03, sy1, 0.12, height - 0.10, "glass_wall", solid=True)
                self.box(self._uid(f"{prefix}_gl_frost"), x - 0.033, sy0 + 0.03, x + 0.033, sy1 - 0.03, 1.02, 1.38, "glass_frosted", solid=False)
                for hz in (0.98, 1.42):
                    self.box(self._uid(f"{prefix}_gl_ln"), x - 0.034, sy0 + 0.03, x + 0.034, sy1 - 0.03, hz, hz + 0.016, "glass_frosted", solid=False)
                self.box(self._uid(f"{prefix}_gl_top"), x - 0.055, sy0, x + 0.055, sy1, height - 0.10, height, "mullion_dark", solid=True)
                span_len = sy1 - sy0
                n_mul = max(1, int(round(span_len / 1.75)))
                for k in range(n_mul + 1):
                    my = sy0 + (k / n_mul) * span_len
                    self.box(self._uid(f"{prefix}_mul"), x - 0.056, my - 0.035, x + 0.056, my + 0.035, 0.0, height, "mullion_dark", solid=False)
            else:
                self.box(self._uid(prefix), x - thick * 0.5, sy0, x + thick * 0.5, sy1, 0.0, height - 0.035, mat or "wall_plaster", solid=True)
                self.box(self._uid(f"{prefix}_base"), x - thick * 0.5 - 0.012, sy0, x + thick * 0.5 + 0.012, sy1, 0.0, 0.11, "walnut_wood", solid=False)
                self.box(self._uid(f"{prefix}_cap"), x - thick * 0.5 - 0.006, sy0, x + thick * 0.5 + 0.006, sy1, height - 0.035, height + 0.005, "wall_cap_slate", solid=False)

    def add_column_pier(
        self,
        idx: int,
        cx: float,
        cy: float,
        *,
        fire_cabinet: bool = False,
        camera: bool = False,
        wayfinding: bool = False,
        extinguisher: bool = False,
    ) -> None:
        self.box(f"col_pier_{idx:02d}", cx - 0.24, cy - 0.24, cx + 0.24, cy + 0.24, 0.0, WALL_H + 0.09, "column_concrete", solid=True)
        self.box(f"col_plinth_{idx:02d}", cx - 0.258, cy - 0.258, cx + 0.258, cy + 0.258, 0.0, 0.24, "mullion_dark", solid=False)
        self.box(f"col_collar_{idx:02d}", cx - 0.252, cy - 0.252, cx + 0.252, cy + 0.252, WALL_H + 0.09, WALL_H + 0.14, "wall_cap_slate", solid=False)
        self.box(f"col_wood_x_{idx:02d}", cx - 0.248, cy - 0.13, cx + 0.248, cy + 0.13, 0.28, WALL_H + 0.05, "walnut_wood", solid=False)
        self.box(f"col_wood_y_{idx:02d}", cx - 0.13, cy - 0.248, cx + 0.13, cy + 0.248, 0.28, WALL_H + 0.05, "walnut_wood", solid=False)
        self.box(f"col_led_{idx:02d}", cx - 0.251, cy - 0.014, cx + 0.251, cy + 0.014, 0.34, WALL_H - 0.08, "led_warm", solid=False)
        # Architectural brushed-steel wall power outlet plate near base of every pier
        self.box(f"col_pwr_{idx:02d}", cx - 0.05, cy - 0.254, cx + 0.05, cy - 0.248, 0.34, 0.42, "metal_steel", solid=False)
        if fire_cabinet:
            self.place_cc0("fire_alarm", cx, cy - 0.255, 1.32, yaw_deg=180.0, scale=1.3)
        if camera:
            self.place_cc0("security_camera_01", cx, cy + 0.24, 2.52, yaw_deg=0.0, scale=0.65)
        if wayfinding:
            self.box(f"col_wf_bk_{idx:02d}", cx + 0.242, cy - 0.20, cx + 0.268, cy + 0.20, 1.24, 1.88, "mullion_dark", solid=False)
            self.box(f"col_wf_fg_{idx:02d}", cx + 0.268, cy - 0.185, cx + 0.276, cy + 0.185, 1.26, 1.86, "wayfinding_mat", solid=False)
        if extinguisher:
            self.place_cc0("korean_fire_extinguisher_01", cx - 0.36, cy, 0.0, yaw_deg=90.0, scale=0.92)

    # -------------------------------------------------------------------------
    # Real 3D Mesh Furniture, Plants & Architectural Assemblies
    # -------------------------------------------------------------------------
    def add_ergonomic_chair(
        self,
        prefix: str,
        cx: float,
        cy: float,
        facing_deg: float,
        *,
        solid: bool = True,
        organic_jitter: bool = True,
        mesh_mat: str = "chair_mesh_mat",
    ) -> None:
        """Herman-Miller curved ergonomic swivel chair (.obj) with organic human yaw/offset variation."""
        jx, jy, jyaw = 0.0, 0.0, 0.0
        if organic_jitter:
            jx = self.rng.uniform(-0.035, 0.035)
            jy = self.rng.uniform(-0.035, 0.035)
            jyaw = self.rng.uniform(-14.0, 14.0)
        px, py = cx + jx, cy + jy
        if solid:
            # Hidden collision/LiDAR proxy in group=4 covering legs through backrest height
            self.box(self._uid(f"{prefix}_ch"), px - 0.22, py - 0.21, px + 0.22, py + 0.21, 0.0, 0.88, "chair_charcoal", solid=True, group=4)
        ang = facing_deg + jyaw
        self.place_mesh("custom_ergo_chrome", px, py, 0.0, "metal_chrome", yaw_deg=ang)
        self.place_mesh("custom_ergo_frame", px, py, 0.0, "mullion_dark", yaw_deg=ang)
        self.place_mesh("custom_ergo_mesh", px, py, 0.0, mesh_mat, yaw_deg=ang)

    def add_potted_tree(
        self,
        name: str,
        cx: float,
        cy: float,
        r: float = 0.36,
        variant: int = 1,
        *,
        scale: float | None = None,
    ) -> None:
        """Real CC0 Poly Haven multi-leaf potted office plant (zero blocky sphere-trees!)."""
        # Hidden collision/LiDAR cylinder proxy (exact same clearance footprint!)
        self.cyl(f"{name}_pot", cx, cy, 0.0, 0.56, r, "planter_stone", solid=True, group=4)
        yaw = self.rng.uniform(0.0, 360.0)
        if variant == 1:
            sc = scale if scale is not None else 1.32
            self.place_cc0("potted_plant_01", cx, cy, 0.0, yaw_deg=yaw, scale=sc)
        else:
            sc = scale if scale is not None else 1.34
            self.place_cc0("potted_plant_02", cx, cy, 0.0, yaw_deg=yaw, scale=sc)

    def add_planter_box(self, name: str, cx: float, cy: float, hx: float = 0.65, hy: float = 0.22, idx: int = 1) -> None:
        """Architectural stone/walnut planter trough overflowing with real CC0 Calathea & Fern meshes."""
        self.box(f"{name}_box", cx - hx, cy - hy, cx + hx, cy + hy, 0.0, 0.68, "planter_stone", solid=True)
        self.box(f"{name}_wood", cx - hx - 0.008, cy - hy - 0.008, cx + hx + 0.008, cy + hy + 0.008, 0.14, 0.60, "walnut_wood", solid=False)
        self.box(f"{name}_rim", cx - hx - 0.015, cy - hy - 0.015, cx + hx + 0.015, cy + hy + 0.015, 0.66, 0.70, "mullion_dark", solid=False)
        self.box(f"{name}_soil", cx - hx + 0.04, cy - hy + 0.04, cx + hx - 0.04, cy + hy - 0.04, 0.64, 0.685, "soil_dark", solid=False)
        # Lush overflowing multi-leaf botanical foliage meshes
        if idx % 2 == 1:
            self.place_cc0("calathea_orbifolia_01", cx - 0.26, cy, 0.65, yaw_deg=15.0 + idx * 35.0, scale=(0.82, 0.44, 1.85))
            self.place_cc0("calathea_orbifolia_01", cx + 0.26, cy, 0.65, yaw_deg=140.0 + idx * 25.0, scale=(0.78, 0.44, 1.72))
        else:
            self.place_cc0("fern_02", cx - 0.26, cy, 0.65, yaw_deg=20.0 + idx * 40.0, scale=(0.78, 0.30, 1.55))
            self.place_cc0("calathea_orbifolia_01", cx + 0.26, cy, 0.65, yaw_deg=80.0 + idx * 30.0, scale=(0.78, 0.44, 1.78))

    def add_cc0_sofa(
        self,
        name: str,
        cx: float,
        cy: float,
        lx: float,
        ly: float,
        facing: str = "north",
        *,
        style: str = "sofa_03",
        pillows: bool = True,
    ) -> None:
        """Real sculpted Poly Haven CC0 plush sofa + throw pillows with hidden group=4 physics proxy."""
        hx, hy = 0.5 * lx, 0.5 * ly
        # Exact same collision footprint as before (group=4 hidden proxy!)
        self.box(f"{name}_base", cx - hx, cy - hy, cx + hx, cy + hy, 0.0, 0.44, "sofa_slate", solid=True, group=4)
        yaw_map = {"south": 0.0, "north": 180.0, "east": 90.0, "west": -90.0}
        yaw_deg = yaw_map.get(facing, 0.0)
        if style == "sofa_03":
            sc = (min(1.0, max(lx, ly) / 2.73), 0.94, 0.86)
        elif style == "sofa_02":
            sc = (min(1.15, max(lx, ly) / 1.81), 0.96, 1.02)
        else:
            sc = (min(1.15, max(lx, ly) / 1.57), 1.05, 1.00)
        self.place_cc0(style, cx, cy, 0.0, yaw_deg=yaw_deg, scale=sc)
        # Artfully placed real CC0 throw pillows nestled on sofa seat cushion
        if pillows:
            off_d = 0.08
            px, py = cx, cy
            if facing == "south":
                py += off_d
            elif facing == "north":
                py -= off_d
            elif facing == "east":
                px -= off_d
            else:
                px += off_d
            self.place_cc0("throw_pillows_01", px, py, 0.42, yaw_deg=yaw_deg + self.rng.uniform(-12, 12), scale=0.58)

    def add_workstation_pod(self, name: str, cx: float, cy: float, pod_idx: int) -> None:
        """4-seat R&D engineering workstation pod with curved 34\" ultrawide screens, CC0 lamps/plants & ergo chairs."""
        # Hidden collision hull matching exact v1 footprint
        self.box(f"{name}_body", cx - 1.60, cy - 0.72, cx + 1.60, cy + 0.72, 0.0, 0.72, "desk_frame", solid=True, group=4)
        self.add_contact_ao(cx, cy, 1.72, 0.86)
        # Sleek matte-dark steel A-frame trestles & under-desk cable spine
        for lx in (cx - 1.54, cx, cx + 1.54):
            self.box(self._uid(f"{name}_l1"), lx - 0.024, cy + 0.64, lx + 0.024, cy + 0.70, 0.0, 0.72, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_l2"), lx - 0.024, cy - 0.70, lx + 0.024, cy - 0.64, 0.0, 0.72, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_lb"), lx - 0.020, cy - 0.68, lx + 0.020, cy + 0.68, 0.06, 0.095, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_lt"), lx - 0.024, cy - 0.68, lx + 0.024, cy + 0.68, 0.67, 0.72, "desk_frame", solid=False)
        self.box(f"{name}_tray", cx - 1.52, cy - 0.09, cx + 1.52, cy + 0.09, 0.54, 0.70, "mullion_dark", solid=False)
        # 4 rolling matte-charcoal under-desk drawer pedestals + sleek cylindrical deskside waste bins
        for px in (cx - 1.32, cx + 1.32):
            for py in (cy - 0.45, cy + 0.45):
                self.box(self._uid(f"{name}_ped"), px - 0.18, py - 0.21, px + 0.18, py + 0.21, 0.04, 0.62, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_ph"), px - 0.12, py - 0.216, px + 0.12, py + 0.216, 0.46, 0.48, "metal_chrome", solid=False)
        for bx in (cx - 1.56, cx + 1.56):
            self.cyl(self._uid(f"{name}_bin"), bx, cy, 0.0, 0.34, 0.125, "chair_charcoal", solid=False)
            self.cyl(self._uid(f"{name}_binr"), bx, cy, 0.32, 0.345, 0.130, "metal_steel", solid=False)
        # Real Poly Haven oak-veneer desktop surface
        self.box(f"{name}_top", cx - 1.62, cy - 0.74, cx + 1.62, cy + 0.74, 0.72, 0.76, "oak_wood", solid=False)
        # Acoustic felt divider + aluminum top bar + lived-in colorful sticky-note clusters!
        self.box(f"{name}_div", cx - 1.55, cy - 0.028, cx + 1.55, cy + 0.028, 0.76, 1.16, "felt_blue", solid=True)
        self.box(f"{name}_divtop", cx - 1.56, cy - 0.034, cx + 1.56, cy + 0.034, 1.15, 1.18, "metal_steel", solid=False)
        note_mats = ("sticky_yellow", "sticky_coral", "sticky_mint", "pillow_cream")
        for sgn_n in (-1.0, 1.0):
            for ni, nx_off in enumerate((-1.28, -1.16, 0.18, 1.24)):
                nm = note_mats[(pod_idx + ni) % len(note_mats)]
                nz = 0.94 + (ni % 2) * 0.09
                self.box(self._uid(f"{name}_stky"), cx + nx_off - 0.042, cy + sgn_n * 0.029, cx + nx_off + 0.042, cy + sgn_n * 0.034, nz, nz + 0.075, nm, solid=False)

        seat_i = 0
        for dx in (-0.80, 0.80):
            for sgn in (-1.0, 1.0):
                seat_i += 1
                sx = cx + dx
                my = cy + sgn * 0.20
                facing_deg = 0.0 if sgn > 0 else 180.0
                # Curved 34" ultrawide developer monitor (.obj) alternating Code IDE & 3D CAD screens!
                scr_mat = "ide_code_mat" if (seat_i + pod_idx) % 2 == 0 else "ide_cad_mat"
                self.place_mesh("custom_mon_stand", sx, my, 0.76, "metal_steel", yaw_deg=facing_deg)
                self.place_mesh("custom_mon_body", sx, my, 0.76, "mullion_dark", yaw_deg=facing_deg)
                self.place_mesh("custom_mon_screen", sx, my, 0.76, scr_mat, yaw_deg=facing_deg)
                # Half of engineering desks feature an angled secondary vertical code monitor OR docked laptop!
                if (pod_idx + seat_i) % 2 == 0:
                    vx = sx + 0.44
                    vy = cy + sgn * 0.24
                    self.cyl(self._uid(f"{name}_vst"), vx, vy, 0.76, 1.02, 0.016, "metal_steel", solid=False)
                    self.box(self._uid(f"{name}_vbd"), vx - 0.15, vy - 0.018, vx + 0.15, vy + 0.018, 0.84, 1.26, "mullion_dark", solid=False, euler=(0.0, 0.0, math.radians(-22.0 * sgn)))
                    self.box(self._uid(f"{name}_vsc"), vx - 0.135, vy + sgn * 0.018, vx + 0.135, vy + sgn * 0.024, 0.86, 1.24, "ide_code_mat", solid=False, euler=(0.0, 0.0, math.radians(-22.0 * sgn)))
                else:
                    self.place_cc0("classic_laptop", sx + 0.46, cy + sgn * 0.34, 0.76, yaw_deg=facing_deg - 24.0 * sgn, scale=0.45)
                # Desk pad + slim keyboard + mouse + ceramic coffee mug
                ky = cy + sgn * 0.47
                self.box(self._uid(f"{name}_pad"), sx - 0.34, ky - 0.12, sx + 0.28, ky + 0.12, 0.76, 0.765, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_kbd"), sx - 0.20, ky - 0.055, sx + 0.10, ky + 0.055, 0.765, 0.782, "chair_charcoal", solid=False)
                self.box(self._uid(f"{name}_mse"), sx + 0.17, ky - 0.038, sx + 0.22, ky + 0.038, 0.765, 0.783, "metal_steel", solid=False)
                self.cyl(self._uid(f"{name}_mug"), sx - 0.46, cy + sgn * 0.50, 0.76, 0.85, 0.036, "ceramic_white" if seat_i % 2 else "accent_teal", solid=False)
                # Rich lived-in personal desk micro-clutter (CC0 lamps, flasks, clipboards, staplers, succulents, frames!)
                prop_k = (pod_idx * 4 + seat_i) % 6
                if prop_k == 0:
                    self.place_cc0("desk_lamp_arm_01", sx - 0.50, cy + sgn * 0.24, 0.76, yaw_deg=facing_deg - 35.0, scale=0.56)
                    self.place_cc0("plastic_thermos", sx + 0.34, cy + sgn * 0.52, 0.76, yaw_deg=seat_i * 40.0, scale=0.76)
                elif prop_k == 1:
                    self.place_cc0("potted_plant_04", sx - 0.52, cy + sgn * 0.26, 0.76, yaw_deg=seat_i * 75.0, scale=0.95)
                    self.place_cc0("clipboard", sx + 0.36, cy + sgn * 0.52, 0.76, yaw_deg=facing_deg + 16.0, scale=0.88)
                elif prop_k == 2:
                    self.place_cc0("stationery_supplies", sx - 0.48, cy + sgn * 0.26, 0.76, yaw_deg=facing_deg - 18.0, scale=0.85)
                    self.place_cc0("vintage_stapler", sx + 0.32, cy + sgn * 0.50, 0.76, yaw_deg=facing_deg + 25.0, scale=0.85)
                elif prop_k == 3:
                    self.place_cc0("standing_picture_frame_01", sx - 0.50, cy + sgn * 0.26, 0.76, yaw_deg=facing_deg + 22.0, scale=0.90)
                    self.place_cc0("plastic_thermos", sx + 0.36, cy + sgn * 0.50, 0.76, yaw_deg=seat_i * 55.0, scale=0.78)
                elif prop_k == 4:
                    self.place_cc0("binder_notebook", sx - 0.48, cy + sgn * 0.34, 0.76, yaw_deg=facing_deg + 14.0, scale=0.75)
                    self.place_cc0("desk_lamp_arm_01", sx - 0.54, cy + sgn * 0.20, 0.76, yaw_deg=facing_deg - 45.0, scale=0.54)
                else:
                    self.place_cc0("potted_plant_04", sx - 0.50, cy + sgn * 0.26, 0.76, yaw_deg=seat_i * 50.0, scale=0.92)
                    self.place_cc0("stationery_supplies", sx + 0.34, cy + sgn * 0.50, 0.76, yaw_deg=facing_deg + 12.0, scale=0.82)
                # Smooth-curved Herman-Miller ergonomic swivel chair with organic human angle jitter!
                cy_ch = cy + sgn * 0.96
                chair_face = 180.0 if sgn > 0 else 0.0
                self.add_ergonomic_chair(f"{name}_s{seat_i}", sx, cy_ch, facing_deg=chair_face, solid=True, organic_jitter=True)

    def add_conference_table(
        self,
        name: str,
        cx: float,
        cy: float,
        lx: float,
        ly: float,
        seats_per_side: int,
        *,
        mat: str = "walnut_wood",
        large: bool = False,
    ) -> None:
        """Sculpted boat-shaped conference table (.obj) with CC0 laptops, notepads, tea set & curved ergo chairs."""
        hx, hy = 0.5 * lx, 0.5 * ly
        # Hidden collision proxy (exact v1 footprint!)
        self.box(f"{name}_ped", cx - hx * 0.82, cy - hy * 0.76, cx + hx * 0.82, cy + hy * 0.76, 0.0, 0.72, "desk_frame", solid=True, group=4)
        self.box(f"{name}_top_col", cx - hx, cy - hy, cx + hx, cy + hy, 0.72, 0.76, mat, solid=True, group=4)
        self.add_contact_ao(cx, cy, hx + 0.18, hy + 0.18)

        # Render sculpted boat-shaped tabletop & tapered pedestals (.obj)
        top_mesh = "custom_boat_top_lg" if large else "custom_boat_top_md"
        leg_mesh = "custom_boat_legs_lg" if large else "custom_boat_legs_md"
        self.place_mesh(top_mesh, cx, cy, 0.0, mat)
        self.place_mesh(leg_mesh, cx, cy, 0.0, "mullion_dark")

        # Recessed brushed-steel AV cable box + conference speakerphone puck + translucent glass water carafe & tumblers
        self.box(f"{name}_avbox", cx - hx * 0.36, cy - 0.10, cx + hx * 0.36, cy + 0.10, 0.758, 0.768, "metal_steel", solid=False)
        self.cyl(f"{name}_spkr", cx, cy, 0.768, 0.805, 0.105, "mullion_dark", solid=False)
        self.cyl(f"{name}_spkr_l", cx, cy, 0.802, 0.812, 0.072, "led_cyan", solid=False)
        if large:
            self.cyl(f"{name}_carf", cx - 0.55, cy + 0.06, 0.76, 0.98, 0.048, "glass_wall", solid=False)
            self.cyl(f"{name}_carf_t", cx - 0.55, cy + 0.06, 0.96, 1.00, 0.032, "metal_chrome", solid=False)
            for gx_g in (cx - 0.72, cx - 0.40, cx + 0.44, cx + 0.62):
                self.cyl(self._uid(f"{name}_gls"), gx_g, cy - 0.06, 0.76, 0.85, 0.032, "glass_wall", solid=False)

        if seats_per_side > 0:
            step = lx / (seats_per_side + 0.65)
            start = cx - 0.5 * step * (seats_per_side - 1)
            scr_cycle = ("boardroom_deck_mat", "noc_fleet_kpi_mat", "ide_cad_mat", "noc_map_mat")
            for i in range(seats_per_side):
                sx = start + i * step
                for sgn in (-1.0, 1.0):
                    ny = cy + sgn * (hy - 0.28)
                    face = 180.0 if sgn > 0 else 0.0
                    # Crisp 3D conference props: CC0 laptops with LUMINOUS LIVE SCREENS, leather folios & ceramic mugs!
                    if (i + (0 if sgn < 0 else 1)) % 2 == 0:
                        jy_l = self.rng.uniform(-10, 10)
                        self.place_cc0("classic_laptop", sx, ny, 0.76, yaw_deg=face + jy_l, scale=0.52)
                        # Luminous live presentation/chart screen mounted cleanly onto open laptop lid!
                        ang_r = math.radians(face + jy_l)
                        lx_off = -math.sin(ang_r) * (-0.095)
                        ly_off = math.cos(ang_r) * (-0.095)
                        self.box_center(
                            self._uid(f"{name}_lscr"),
                            (sx + lx_off, ny + ly_off, 0.885),
                            (0.145, 0.004, 0.088),
                            scr_cycle[(i + (1 if sgn > 0 else 0)) % len(scr_cycle)],
                            solid=False,
                            euler=(math.radians(-14.0 if sgn < 0 else 14.0), 0.0, ang_r),
                        )
                        self.cyl(self._uid(f"{name}_mug"), sx + 0.24, ny - sgn * 0.04, 0.76, 0.855, 0.038, "ceramic_white", solid=False)
                    else:
                        # Sleek navy leather folio + crisp white paper sheet + ceramic mug
                        self.box(self._uid(f"{name}_fol"), sx - 0.13, ny - 0.10, sx + 0.13, ny + 0.10, 0.76, 0.774, "accent_navy", solid=False)
                        self.box(self._uid(f"{name}_pg"), sx - 0.11, ny - 0.085, sx + 0.11, ny + 0.085, 0.774, 0.782, "ceramic_white", solid=False)
                        self.cyl(self._uid(f"{name}_mug"), sx + 0.22, ny, 0.76, 0.855, 0.038, "ceramic_white", solid=False)
                    # Sculpted ergonomic chair with natural yaw jitter
                    sy = cy + sgn * (hy + 0.34)
                    self.add_ergonomic_chair(
                        f"{name}_c{i}",
                        sx,
                        sy,
                        facing_deg=face,
                        solid=True,
                        organic_jitter=True,
                        mesh_mat="leather_brown_mat" if large else "chair_mesh_mat",
                    )

    def add_server_rack(self, name: str, x0: float, y0: float, x1: float, y1: float, z_base: float, led_side: str) -> None:
        """Sculpted 42U data-center cabinet (.obj shell + corner rails, louvers & top exhaust fans)."""
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        # Hidden collision/LiDAR proxy (exact footprint preserved for physics & OctoMap)
        self.box(f"{name}_cab", x0, y0, x1, y1, z_base, z_base + 2.15, "rack_black", solid=True, group=4)
        self.place_mesh("custom_rack_shell", cx, cy, z_base, "rack_black")
        self.place_mesh("custom_rack_trim", cx, cy, z_base, "metal_steel")
        fx = x1 - 0.002 if led_side == "east" else x0 + 0.002
        out_sgn = 1.0 if led_side == "east" else -1.0
        self.box(f"{name}_front", fx - 0.014, y0 + 0.06, fx + 0.014, y1 - 0.06, z_base + 0.08, z_base + 2.06, "rack_front_mat", solid=False)
        # Slim vertical chrome pull handle & perforated door accent LED bars
        self.cyl(f"{name}_hdl", fx + out_sgn * 0.034, cy + 0.42 * out_sgn, z_base + 0.88, z_base + 1.28, 0.010, "metal_chrome", solid=False)
        for ey in (y0 + 0.045, y1 - 0.045):
            self.box(self._uid(f"{name}_bar"), fx - 0.008, ey - 0.010, fx + 0.008, ey + 0.010, z_base + 0.14, z_base + 2.00, "led_cyan", solid=False)

    def add_room_sign(self, name: str, cx: float, cy: float, cz: float, face_axis: str, mat: str) -> None:
        """Sleek brushed-bronze architectural doorway signage plaque."""
        if face_axis in ("+y", "-y"):
            sgn = 1.0 if face_axis == "+y" else -1.0
            self.box(f"{name}_bk", cx - 0.24, cy - 0.012, cx + 0.24, cy + 0.012, cz - 0.10, cz + 0.10, "mullion_dark", solid=False)
            self.box(f"{name}_fg", cx - 0.23, cy + sgn * 0.012, cx + 0.23, cy + sgn * 0.018, cz - 0.092, cz + 0.092, mat, solid=False)
        else:
            sgn = 1.0 if face_axis == "+x" else -1.0
            self.box(f"{name}_bk", cx - 0.012, cy - 0.24, cx + 0.012, cy + 0.24, cz - 0.10, cz + 0.10, "mullion_dark", solid=False)
            self.box(f"{name}_fg", cx + sgn * 0.012, cy - 0.23, cx + sgn * 0.018, cy + 0.23, cz - 0.092, cz + 0.092, mat, solid=False)

    def add_room_tablet(self, name: str, cx: float, cy: float, cz: float, face_axis: str, mat: str) -> None:
        """Wall-mounted conference room booking touchscreen tablet with glowing status bevel."""
        if face_axis in ("+y", "-y"):
            sgn = 1.0 if face_axis == "+y" else -1.0
            self.box(f"{name}_bk", cx - 0.16, cy - 0.014, cx + 0.16, cy + 0.014, cz - 0.10, cz + 0.10, "mullion_dark", solid=False)
            self.box(f"{name}_scr", cx - 0.15, cy + sgn * 0.014, cx + 0.15, cy + sgn * 0.022, cz - 0.092, cz + 0.092, mat, solid=False)
        else:
            sgn = 1.0 if face_axis == "+x" else -1.0
            self.box(f"{name}_bk", cx - 0.014, cy - 0.16, cx + 0.014, cy + 0.16, cz - 0.10, cz + 0.10, "mullion_dark", solid=False)
            self.box(f"{name}_scr", cx + sgn * 0.014, cy - 0.15, cx + sgn * 0.022, cy + 0.15, cz - 0.092, cz + 0.092, mat, solid=False)

    def add_floor_lamp(self, name: str, cx: float, cy: float) -> None:
        """Minimalist brushed-brass & glowing frosted-opal standing architectural floor lamp."""
        self.cyl(f"{name}_col", cx, cy, 0.0, 1.78, 0.18, "brass_trim", solid=True, group=4)
        self.cyl(f"{name}_base", cx, cy, 0.0, 0.032, 0.18, "brass_trim", solid=False)
        self.cyl(f"{name}_stem", cx, cy, 0.032, 1.56, 0.014, "brass_trim", solid=False)
        self.cyl(f"{name}_shade", cx, cy, 1.50, 1.78, 0.155, "pendant_opal_glow", solid=False)
        self.cyl(f"{name}_core", cx, cy, 1.56, 1.72, 0.08, "led_warm_bright", solid=False)

    def add_mobile_whiteboard(self, name: str, cx: float, cy: float, axis: str = "x") -> None:
        """Double-sided rolling anodized-aluminum agile Scrum whiteboard (readable from BOTH sides!)."""
        if axis == "x":
            self.box(f"{name}_col", cx - 0.72, cy - 0.26, cx + 0.72, cy + 0.26, 0.0, 1.86, "metal_steel", solid=True, group=4)
            self.box(f"{name}_fr", cx - 0.72, cy - 0.018, cx + 0.72, cy + 0.018, 0.80, 1.86, "metal_steel", solid=False)
            self.box(f"{name}_g1", cx - 0.68, cy - 0.024, cx + 0.68, cy - 0.018, 0.84, 1.82, "agile_whiteboard_mat", solid=False)
            self.box(f"{name}_g2", cx - 0.68, cy + 0.018, cx + 0.68, cy + 0.024, 0.84, 1.82, "agile_whiteboard_flip_mat", solid=False)
            for lx in (cx - 0.68, cx + 0.68):
                self.cyl(self._uid(f"{name}_lg"), lx, cy, 0.06, 1.86, 0.018, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_ft"), lx - 0.025, cy - 0.26, lx + 0.025, cy + 0.26, 0.03, 0.07, "mullion_dark", solid=False)
        else:
            self.box(f"{name}_col", cx - 0.26, cy - 0.72, cx + 0.26, cy + 0.72, 0.0, 1.86, "metal_steel", solid=True, group=4)
            self.box(f"{name}_fr", cx - 0.018, cy - 0.72, cx + 0.018, cy + 0.72, 0.80, 1.86, "metal_steel", solid=False)
            self.box(f"{name}_g1", cx + 0.018, cy - 0.68, cx + 0.024, cy + 0.68, 0.84, 1.82, "agile_whiteboard_mat", solid=False)
            self.box(f"{name}_g2", cx - 0.024, cy - 0.68, cx - 0.018, cy + 0.68, 0.84, 1.82, "agile_whiteboard_flip_mat", solid=False)
            for ly in (cy - 0.68, cy + 0.68):
                self.cyl(self._uid(f"{name}_lg"), cx, ly, 0.06, 1.86, 0.018, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_ft"), cx - 0.26, ly - 0.025, cx + 0.26, ly + 0.025, 0.03, 0.07, "mullion_dark", solid=False)

    def add_wall_display(
        self,
        name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        z0: float,
        z1: float,
        face_axis: str,
        *,
        screen_mat: str,
        with_soundbar: bool = False,
    ) -> None:
        self.box(f"{name}_bezel", x0, y0, x1, y1, z0, z1, "mullion_dark", solid=False)
        m = 0.05
        if face_axis == "+y":
            self.box(f"{name}_panel", x0 + m, y1, x1 - m, y1 + 0.010, z0 + m, z1 - m, screen_mat, solid=False)
            if with_soundbar:
                self.box(f"{name}_sbar", x0 + 0.40, y0, x1 - 0.40, y1 + 0.05, z0 - 0.11, z0 - 0.03, "rack_black", solid=False)
        elif face_axis == "-y":
            self.box(f"{name}_panel", x0 + m, y0 - 0.010, x1 - m, y0, z0 + m, z1 - m, screen_mat, solid=False)
            if with_soundbar:
                self.box(f"{name}_sbar", x0 + 0.40, y0 - 0.05, x1 - 0.40, y1, z0 - 0.11, z0 - 0.03, "rack_black", solid=False)
        elif face_axis == "+x":
            self.box(f"{name}_panel", x1, y0 + m, x1 + 0.010, y1 - m, z0 + m, z1 - m, screen_mat, solid=False)
        else:
            self.box(f"{name}_panel", x0 - 0.010, y0 + m, x0, y1 - m, z0 + m, z1 - m, screen_mat, solid=False)

    def add_framed_art(
        self,
        name: str,
        cx: float,
        cy: float,
        cz: float,
        w: float,
        h: float,
        face_axis: str,
        art_mat: str,
    ) -> None:
        """Sleek brass/charcoal-framed modern architectural gallery artwork."""
        hw, hh = 0.5 * w, 0.5 * h
        if face_axis in ("+y", "-y"):
            sgn = 1.0 if face_axis == "+y" else -1.0
            self.box(f"{name}_fr", cx - hw, cy - 0.025, cx + hw, cy + 0.025, cz - hh, cz + hh, "mullion_dark", solid=False)
            self.box(f"{name}_cn", cx - hw + 0.04, cy + sgn * 0.025, cx + hw - 0.04, cy + sgn * 0.032, cz - hh + 0.04, cz + hh - 0.04, art_mat, solid=False)
        else:
            sgn = 1.0 if face_axis == "+x" else -1.0
            self.box(f"{name}_fr", cx - 0.025, cy - hw, cx + 0.025, cy + hw, cz - hh, cz + hh, "mullion_dark", solid=False)
            self.box(f"{name}_cn", cx + sgn * 0.025, cy - hw + 0.04, cx + sgn * 0.032, cy + hw - 0.04, cz - hh + 0.04, cz + hh - 0.04, art_mat, solid=False)


def build_office() -> tuple[str, dict[str, Any]]:
    cc0_manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8")) if MANIFEST_PATH.is_file() else {}
    b = OfficeBuilder(cc0_manifest)

    # =========================================================================
    # 1. BASE ARCHITECTURAL FLOOR, TIGHT SLAB EDGE & PBR ZONE FLOORING
    # =========================================================================
    # Tight architectural floor-plate edge (keeps shadow-map bounds razor-sharp at 60.6m x 50.6m!)
    b.box("exterior_slab_edge", -0.30, -0.30, FLOOR_W + 0.30, FLOOR_H + 0.30, -0.22, -0.10, "terrace_dark", solid=False)
    b.box("ground_main", 0.0, 0.0, FLOOR_W, FLOOR_H, -0.10, 0.0, "floor_stone", solid=True)

    # Calibrated real-photo PBR zone inlays (group=2, contype=0 -> zero foot snag!)
    b.box("inlay_blvd_south", 0.3, 13.6, 59.7, 17.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_blvd_north", 0.3, 32.6, 59.7, 36.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_west", 16.1, 0.3, 19.4, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_east", 40.6, 0.3, 43.9, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    for by in (13.64, 17.36, 32.64, 36.36):
        b.box(b._uid("blvd_bdr"), 0.3, by - 0.04, 59.7, by + 0.04, -0.002, 0.003, "brass_trim", solid=False)
    for bx in (16.14, 19.36, 40.64, 43.86):
        b.box(b._uid("ave_bdr"), bx - 0.04, 0.3, bx + 0.04, 49.7, -0.002, 0.003, "brass_trim", solid=False)
    for ix, iy in ((17.75, 15.5), (42.25, 15.5), (17.75, 34.5), (42.25, 34.5)):
        b.cyl(b._uid("junc_r"), ix, iy, -0.001, 0.0032, 1.02, "mullion_dark", solid=False)
        b.cyl(b._uid("junc_i"), ix, iy, -0.001, 0.0038, 0.86, "floor_stone", solid=False)
        b.cyl(b._uid("junc_d"), ix, iy, -0.001, 0.0044, 0.20, "brass_trim", solid=False)

    b.box("inlay_lobby_rug", 1.5, 7.5, 7.3, 12.7, -0.002, 0.003, "carpet_warm", solid=False)
    b.box("inlay_boardroom_carpet", 20.0, 0.8, 31.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_meeting_carpet", 32.0, 0.8, 40.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_cafe_oak", 0.4, 17.7, 15.8, 32.3, -0.002, 0.003, "floor_oak", solid=False)
    b.box("inlay_bullpen_carpet", 19.8, 17.8, 40.2, 32.2, -0.002, 0.003, "carpet_bluegrey", solid=False)
    b.box("inlay_studio_floor", 44.3, 17.8, 59.5, 32.2, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_exec_parquet", 0.4, 36.7, 15.7, 49.5, -0.002, 0.0028, "floor_exec_walnut", solid=False)
    b.box("inlay_ceo_rug", 1.1, 37.8, 5.2, 42.1, -0.001, 0.0040, "carpet_warm", solid=False)
    b.box("inlay_lib_rug", 9.8, 43.4, 14.6, 47.4, -0.001, 0.0040, "carpet_warm", solid=False)
    b.box("inlay_showroom_track", 45.0, 1.4, 58.8, 12.6, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_noc_carpet", 32.8, 36.8, 40.2, 49.4, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_mailroom_floor", 44.3, 36.8, 59.5, 49.4, -0.002, 0.003, "floor_concrete", solid=False)

    # =========================================================================
    # 2. PERIMETER ENVELOPE & RECESSED 18F URBAN SKYLINE CURTAIN WALL (60m x 50m)
    # =========================================================================
    # Solid perimeter outer shell stops cleanly below top cap (zero coplanar shadow acne!)
    b.box("perim_south", 0.0, 0.0, FLOOR_W, 0.22, 0.0, WALL_H + 0.11, "wall_exterior", solid=True)
    b.box("perim_north", 0.0, FLOOR_H - 0.22, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.11, "wall_exterior", solid=True)
    b.box("perim_west", 0.0, 0.0, 0.22, FLOOR_H, 0.0, WALL_H + 0.11, "wall_exterior", solid=True)
    b.box("perim_east", FLOOR_W - 0.22, 0.0, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.11, "wall_exterior", solid=True)
    for pname, x0, y0, x1, y1 in (
        ("p_trim_s", 0.0, 0.0, FLOOR_W, 0.23),
        ("p_trim_n", 0.0, FLOOR_H - 0.23, FLOOR_W, FLOOR_H),
        ("p_trim_w", 0.0, 0.0, 0.23, FLOOR_H),
        ("p_trim_e", FLOOR_W - 0.23, 0.0, FLOOR_W, FLOOR_H),
    ):
        b.box(f"{pname}_top", x0, y0, x1, y1, WALL_H + 0.11, WALL_H + 0.15, "wall_cap_slate", solid=False)
    for pname, x0, y0, x1, y1 in (
        ("p_base_s", 0.22, 0.22, FLOOR_W - 0.22, 0.245),
        ("p_base_n", 0.22, FLOOR_H - 0.245, FLOOR_W - 0.22, FLOOR_H - 0.22),
        ("p_base_w", 0.22, 0.22, 0.245, FLOOR_H - 0.22),
        ("p_base_e", FLOOR_W - 0.245, 0.22, FLOOR_W - 0.22, FLOOR_H - 0.22),
    ):
        b.box(pname, x0, y0, x1, y1, 0.0, 0.11, "walnut_wood", solid=False)

    # Full-height 18th-floor curtain-wall window bays with sunlit urban skyscraper views & deep mullions!
    for x_m in range(4, 58, 5):
        for y_w, sgn in ((0.22, 1.0), (FLOOR_H - 0.22, -1.0)):
            # Skip South window directly behind Reception backdrop or Horizon Boardroom 98" display!
            if y_w < 1.0 and (6.5 <= x_m <= 12.0 or 22.0 <= x_m <= 29.0):
                continue
            # Skip North window directly behind IT NOC 6-screen video wall!
            if y_w > 45.0 and 32.5 <= x_m <= 40.5:
                continue
            # Recessed luminous 18F city skyline panorama + reflective low-iron inner pane + motorized solar roller blind!
            b.box(b._uid("win_h_sky"), x_m - 1.92, y_w, x_m + 1.92, y_w + sgn * 0.025, 0.64, 2.72, "city_skyline_mat", solid=False)
            b.box(b._uid("win_h_gl"), x_m - 1.92, y_w + sgn * 0.032, x_m + 1.92, y_w + sgn * 0.044, 0.64, 2.72, "window_sky", solid=False)
            # Translucent woven motorized roller blind lowered over top 22% + brushed-aluminum hem bar
            b.box(b._uid("win_h_bld"), x_m - 1.88, y_w + sgn * 0.056, x_m + 1.88, y_w + sgn * 0.064, 2.16, 2.72, "roller_blind_mat", solid=False)
            b.box(b._uid("win_h_hem"), x_m - 1.89, y_w + sgn * 0.050, x_m + 1.89, y_w + sgn * 0.072, 2.135, 2.162, "metal_steel", solid=False)
            b.box(b._uid("win_h_sill"), x_m - 1.98, y_w, x_m + 1.98, y_w + sgn * 0.14, 0.56, 0.64, "mullion_dark", solid=False)
            b.box(b._uid("win_h_hdr"), x_m - 1.98, y_w, x_m + 1.98, y_w + sgn * 0.12, 2.72, 2.82, "mullion_dark", solid=False)
            b.box(b._uid("win_h_tr"), x_m - 1.96, y_w, x_m + 1.96, y_w + sgn * 0.08, 2.10, 2.15, "mullion_dark", solid=False)
            for mx_off in (-1.94, 0.0, 1.94):
                b.box(b._uid("win_h_ml"), x_m + mx_off - 0.035, y_w, x_m + mx_off + 0.035, y_w + sgn * 0.10, 0.64, 2.72, "mullion_dark", solid=False)
    for y_m in range(11, 48, 5):
        # East facade curtain windows (skip behind showroom TV / studio pegboard)
        if not (21.0 <= y_m <= 28.0):
            b.box(b._uid("win_e_sky"), FLOOR_W - 0.245, y_m - 1.85, FLOOR_W - 0.22, y_m + 1.85, 0.64, 2.72, "city_skyline_mat", solid=False)
            b.box(b._uid("win_e_gl"), FLOOR_W - 0.264, y_m - 1.85, FLOOR_W - 0.252, y_m + 1.85, 0.64, 2.72, "window_sky", solid=False)
            b.box(b._uid("win_e_bld"), FLOOR_W - 0.284, y_m - 1.82, FLOOR_W - 0.276, y_m + 1.82, 2.16, 2.72, "roller_blind_mat", solid=False)
            b.box(b._uid("win_e_hem"), FLOOR_W - 0.292, y_m - 1.83, FLOOR_W - 0.270, y_m + 1.83, 2.135, 2.162, "metal_steel", solid=False)
            b.box(b._uid("win_e_sill"), FLOOR_W - 0.36, y_m - 1.90, FLOOR_W - 0.22, y_m + 1.90, 0.56, 0.64, "mullion_dark", solid=False)
            b.box(b._uid("win_e_hdr"), FLOOR_W - 0.34, y_m - 1.90, FLOOR_W - 0.22, y_m + 1.90, 2.72, 2.82, "mullion_dark", solid=False)
            b.box(b._uid("win_e_tr"), FLOOR_W - 0.30, y_m - 1.88, FLOOR_W - 0.22, y_m + 1.88, 2.10, 2.15, "mullion_dark", solid=False)
            for my_off in (-1.86, 0.0, 1.86):
                b.box(b._uid("win_e_ml"), FLOOR_W - 0.32, y_m + my_off - 0.035, FLOOR_W - 0.22, y_m + my_off + 0.035, 0.64, 2.72, "mullion_dark", solid=False)
        # West facade curtain windows (skip behind Café back counter y=20..30!)
        if y_m >= 38 or (14 <= y_m <= 18):
            b.box(b._uid("win_w_sky"), 0.22, y_m - 1.85, 0.245, y_m + 1.85, 0.64, 2.72, "city_skyline_mat", solid=False)
            b.box(b._uid("win_w_gl"), 0.252, y_m - 1.85, 0.264, y_m + 1.85, 0.64, 2.72, "window_sky", solid=False)
            b.box(b._uid("win_w_bld"), 0.276, y_m - 1.82, 0.284, y_m + 1.82, 2.16, 2.72, "roller_blind_mat", solid=False)
            b.box(b._uid("win_w_hem"), 0.270, y_m - 1.83, 0.292, y_m + 1.83, 2.135, 2.162, "metal_steel", solid=False)
            b.box(b._uid("win_w_sill"), 0.22, y_m - 1.90, 0.36, y_m + 1.90, 0.56, 0.64, "mullion_dark", solid=False)
            b.box(b._uid("win_w_hdr"), 0.22, y_m - 1.90, 0.34, y_m + 1.90, 2.72, 2.82, "mullion_dark", solid=False)
            b.box(b._uid("win_w_tr"), 0.22, y_m - 1.88, 0.30, y_m + 1.88, 2.10, 2.15, "mullion_dark", solid=False)
            for my_off in (-1.86, 0.0, 1.86):
                b.box(b._uid("win_w_ml"), 0.22, y_m + my_off - 0.035, 0.32, y_m + my_off + 0.035, 0.64, 2.72, "mullion_dark", solid=False)

    # =========================================================================
    # 3. 16 ARCHITECTURAL BOULEVARD COLUMNS (FIRE ALARMS, EXTINGUISHERS, WAYFINDING & CCTV)
    # =========================================================================
    col_coords = [
        (16.0, 13.5), (19.5, 13.5), (40.5, 13.5), (44.0, 13.5),
        (16.0, 17.5), (19.5, 17.5), (40.5, 17.5), (44.0, 17.5),
        (16.0, 32.5), (19.5, 32.5), (40.5, 32.5), (44.0, 32.5),
        (16.0, 36.5), (19.5, 36.5), (40.5, 36.5), (44.0, 36.5),
    ]
    for idx, (cx, cy) in enumerate(col_coords, 1):
        b.add_column_pier(
            idx, cx, cy,
            fire_cabinet=(idx in {2, 3, 10, 11}),
            camera=(idx in {1, 4, 13, 16}),
            wayfinding=(idx in {2, 6, 10, 14}),
            extinguisher=(idx in {5, 8, 12}),
        )

    # =========================================================================
    # 4. ZONE 1 (SW): GRAND RECEPTION, ELEVATOR CORE & HOME CHARGING BAY
    # =========================================================================
    b.wall_h("lobby_n", 13.5, 0.22, 16.0, doors=[(10.0, 14.2)], glass=False)
    b.wall_v("lobby_e", 16.0, 0.22, 13.5, doors=[(6.8, 10.4)], glass=True, door_swing_dir=-1.0)
    b.add_room_sign("sign_lobby", 9.45, 13.59, 1.54, "+y", "sign_lobby_mat")
    # Modern framed artwork & wall clock on Reception North Wall
    b.add_framed_art("lobby_art1", 4.5, 13.40, 1.65, 1.15, 1.45, "-y", "art_01_mat")
    b.place_mesh("custom_wall_clock_rim", 8.20, 13.318, 2.02, "metal_steel")
    b.place_mesh("custom_wall_clock_face", 8.20, 13.318, 2.02, "clock_dial_mat")
    b.record_target("lobby_clock_face", "wall_clock", "挂钟", 8.20, 13.32, 2.02, support="wall", difficulty="medium")

    # 3 Brushed-Steel Elevator Bays + Double-Beveled Stainless Portals + 18F LED Indicators
    for k, ey in enumerate((2.5, 5.2, 7.9), 1):
        b.box(f"elev_col_{k}", 0.22, ey - 1.02, 0.35, ey + 1.02, 0.0, 2.58, "marble_white", solid=True, group=4)
        b.box(f"elev_outer_{k}", 0.22, ey - 1.02, 0.30, ey + 1.02, 0.0, 2.58, "marble_white", solid=False)
        b.box(f"elev_frame_{k}", 0.26, ey - 0.88, 0.34, ey + 0.88, 0.0, 2.48, "mullion_dark", solid=False)
        b.box(f"elev_door_l_{k}", 0.29, ey - 0.74, 0.35, ey - 0.015, 0.0, 2.26, "metal_steel", solid=False)
        b.box(f"elev_door_r_{k}", 0.29, ey + 0.015, 0.35, ey + 0.74, 0.0, 2.26, "metal_steel", solid=False)
        b.box(f"elev_seam_{k}", 0.28, ey - 0.015, 0.345, ey + 0.015, 0.0, 2.26, "rack_black", solid=False)
        b.box(f"elev_hdr_bk_{k}", 0.30, ey - 0.28, 0.36, ey + 0.28, 2.30, 2.46, "mullion_dark", solid=False)
        b.box(f"elev_hdr_{k}", 0.355, ey - 0.25, 0.368, ey + 0.25, 2.32, 2.44, "elev_display_mat", solid=False)
        b.box(f"elev_btn_{k}", 0.26, ey + 1.06, 0.32, ey + 1.20, 1.02, 1.28, "metal_chrome", solid=False)
        b.box(f"elev_btn_l_{k}", 0.315, ey + 1.11, 0.328, ey + 1.15, 1.16, 1.20, "led_warm", solid=False)
        b.box(f"elev_btn_d_{k}", 0.315, ey + 1.11, 0.328, ey + 1.15, 1.09, 1.13, "led_cyan", solid=False)

    # Signature Walnut + Marble Reception Counter with LED toe-kick, CC0 ceramic vase, dual curved screens & pendant lamps!
    b.box("recep_desk_main", 7.4, 4.4, 11.4, 5.25, 0.0, 1.05, "walnut_wood", solid=True)
    b.add_contact_ao(9.4, 4.82, 2.15, 0.56)
    b.box("recep_toekick", 7.42, 5.24, 11.38, 5.28, 0.03, 0.08, "led_warm", solid=False)
    for sx in [7.6 + i * 0.24 for i in range(16)]:
        b.box(b._uid("recep_slat"), sx - 0.04, 5.25, sx + 0.04, 5.29, 0.12, 1.03, "oak_wood", solid=False)
    b.box("recep_desk_top", 7.35, 4.35, 11.45, 5.32, 1.05, 1.12, "marble_white", solid=False)
    b.box("recep_ledge", 8.20, 4.88, 10.60, 5.33, 1.12, 1.22, "marble_white", solid=False)
    for mx in (8.65, 10.05):
        b.place_mesh("custom_mon_stand", mx, 4.62, 1.12, "metal_steel", yaw_deg=180.0)
        b.place_mesh("custom_mon_body", mx, 4.62, 1.12, "mullion_dark", yaw_deg=180.0)
        b.place_mesh("custom_mon_screen", mx, 4.62, 1.12, "ide_code_mat", yaw_deg=180.0)
    b.place_cc0("ceramic_vase_03", 11.02, 4.82, 1.12, yaw_deg=25.0, scale=1.05)
    b.place_cc0("potted_plant_04", 7.75, 4.82, 1.12, yaw_deg=60.0, scale=1.05)
    # Visitor check-in iPad stand + guest sign-in clipboard + standing photo frame on Reception Counter!
    b.box("recep_ipad_st", 9.22, 5.05, 9.48, 5.20, 1.22, 1.25, "metal_steel", solid=False)
    b.box("recep_ipad_bd", 9.24, 5.08, 9.46, 5.12, 1.25, 1.43, "mullion_dark", solid=False, euler=(math.radians(24.0), 0.0, 0.0))
    b.box("recep_ipad_sc", 9.26, 5.12, 9.44, 5.135, 1.27, 1.41, "lobby_dir_mat", solid=False, euler=(math.radians(24.0), 0.0, 0.0))
    b.place_cc0("clipboard", 8.20, 4.72, 1.12, yaw_deg=165.0, scale=0.92)
    b.place_cc0("standing_picture_frame_01", 10.65, 4.62, 1.12, yaw_deg=195.0, scale=1.0)
    b.add_ergonomic_chair("recep_ch", 9.4, 3.85, facing_deg=0.0)
    # Brushed-Stainless Optical Security Speed-Gate Turnstiles flanking Lobby East glass portal (2.48m wide VIP/Robot lane!)
    for ty_sg in (7.08, 10.08):
        b.box(b._uid("sg_body"), 15.10, ty_sg - 0.14, 16.05, ty_sg + 0.14, 0.0, 0.96, "metal_steel", solid=True)
        b.box(b._uid("sg_top"), 15.08, ty_sg - 0.15, 16.07, ty_sg + 0.15, 0.96, 1.00, "rack_black", solid=False)
        b.box(b._uid("sg_rfid"), 15.12, ty_sg - 0.08, 15.32, ty_sg + 0.08, 1.00, 1.015, "led_cyan", solid=False)
        b.box(b._uid("sg_led"), 15.06, ty_sg - 0.05, 15.10, ty_sg + 0.05, 0.72, 0.86, "dock_green", solid=False)
    b.box("sg_floor_lane", 15.10, 8.48, 16.05, 8.68, -0.001, 0.004, "dock_green", solid=False)
    # 2 Glowing Opal-Glass Designer Pendant Lamps anchored cleanly to ceiling slab (z=2.98)
    b.box("ceil_recep_track", 7.8, 5.12, 11.0, 5.18, 2.94, 2.99, "mullion_dark", solid=False)
    for rx_r in (8.0, 10.8):
        b.cyl(f"ceil_recep_rod_{rx_r:.0f}", rx_r, 5.15, 2.94, 3.00, 0.014, "metal_steel", solid=False)
        b.place_cc0("modern_ceiling_lamp_01", rx_r, 5.15, 2.39, scale=0.62, mat_override="pendant_opal_glow", name_prefix="ceil_pendant")
        b.cyl(f"ceil_rec_bulb_{rx_r:.0f}", rx_r, 5.15, 2.385, 2.45, 0.085, "led_warm_bright", solid=False)

    # High-Contrast Backlit Architectural Feature Wall ("LINGTU · AUTONOMOUS ROBOTICS")
    b.box("recep_backdrop", 7.7, 2.05, 11.1, 2.35, 0.0, 2.60, "walnut_wood", solid=True)
    b.add_contact_ao(9.4, 2.20, 1.85, 0.30)
    b.box("recep_logo_plaque", 7.95, 2.35, 10.85, 2.39, 1.15, 2.38, "logo_wall_mat", solid=False)
    b.box("recep_halo_l", 7.67, 2.15, 7.71, 2.26, 0.15, 2.52, "led_warm", solid=False)
    b.box("recep_halo_r", 11.09, 2.15, 11.13, 2.26, 0.15, 2.52, "led_warm", solid=False)

    # Visitor Lounge (NW corner): REAL CC0 Sofa_03 + Sofa_01 + Mid-Century Chair + Modern Coffee Table + Tea Set!
    b.add_cc0_sofa("lobby_sofa_n", 4.6, 11.7, 2.7, 0.90, facing="south", style="sofa_03")
    b.add_cc0_sofa("lobby_sofa_w", 2.2, 9.5, 0.85, 1.65, facing="east", style="Sofa_01")
    b.box("lobby_coffee_tbl", 4.2, 9.4, 5.5, 10.2, 0.0, 0.42, "oak_wood", solid=True, group=4)
    b.place_cc0("modern_coffee_table_01", 4.85, 9.80, 0.0, yaw_deg=90.0, scale=1.08, ao_pad=(0.72, 0.42))
    b.place_cc0("tea_set_01", 5.05, 9.82, 0.42, yaw_deg=18.0, scale=0.52)
    b.place_cc0("book_encyclopedia_set_01", 4.46, 9.78, 0.42, yaw_deg=12.0, scale=0.72)
    # Designer Mid-Century accent lounge chair + side table + brass floor lamp!
    b.place_cc0("mid_century_lounge_chair", 6.35, 8.75, 0.0, yaw_deg=-135.0, scale=0.76)
    b.place_cc0("side_table_01", 6.55, 10.05, 0.0, yaw_deg=15.0, scale=0.92)
    b.place_cc0("ceramic_vase_02", 6.55, 10.05, 0.51, yaw_deg=0.0, scale=0.95)
    b.add_floor_lamp("lobby_flamp", 2.15, 11.85)

    # Monumental 2.1m real CC0 multi-leaf potted trees in Grand Reception Lobby (including hero tree framing Shot 1!)
    b.add_potted_tree("lobby_plant_1", 1.2, 12.2, 0.38, variant=1, scale=1.55)
    b.add_potted_tree("lobby_plant_2", 14.9, 1.2, 0.38, variant=1, scale=1.55)
    b.add_potted_tree("lobby_plant_3", 6.2, 1.4, 0.34, variant=2, scale=1.42)
    b.add_potted_tree("lobby_plant_hero", 6.1, 3.2, 0.34, variant=1, scale=1.50)

    # Subtle stone-and-brass architectural plaza border + Lobby wooden bench + 18F Directory Kiosk
    b.box("lobby_inlay_out", 7.8, 6.2, 14.9, 12.2, -0.002, 0.0028, "brass_trim", solid=False)
    b.box("lobby_inlay_in", 7.90, 6.30, 14.80, 12.10, -0.002, 0.0034, "floor_stone", solid=False)
    b.box("lobby_bench_b", 7.3, 12.78, 9.3, 13.34, 0.0, 0.38, "mullion_dark", solid=True)
    b.box("lobby_bench_t", 7.25, 12.74, 9.35, 13.36, 0.38, 0.45, "oak_wood", solid=False)
    b.add_contact_ao(8.3, 13.05, 1.15, 0.38)
    b.box("lobby_kiosk_b", 12.5, 4.10, 13.3, 4.55, 0.0, 0.08, "mullion_dark", solid=True)
    b.box("lobby_kiosk_p", 12.55, 4.24, 13.25, 4.42, 0.08, 1.98, "mullion_dark", solid=True)
    b.box("lobby_kiosk_s", 12.60, 4.42, 13.20, 4.44, 0.56, 1.88, "lobby_dir_mat", solid=False)
    b.add_contact_ao(12.9, 4.32, 0.48, 0.30)

    # Home Charging Dock Pad at (4.0, 4.5) + sleek wall charger
    b.cyl("home_dock_ring", 4.0, 4.5, 0.0, 0.008, 0.74, "mullion_dark", solid=False)
    b.cyl("home_dock_pad", 4.0, 4.5, 0.0, 0.014, 0.65, "dock_green", solid=False)
    b.cyl("home_dock_core", 4.0, 4.5, 0.0, 0.017, 0.44, "mullion_dark", solid=False)
    b.box("home_dock_pillar", 3.65, 0.25, 4.35, 0.58, 0.0, 0.95, "mullion_dark", solid=True)
    b.box("home_dock_led", 3.74, 0.57, 4.26, 0.60, 0.68, 0.84, "dock_green", solid=False)

    # =========================================================================
    # 5. ZONE 2 (SC): HORIZON GLASS BOARDROOM + ATLAS & NOVA MEETING ROOMS
    # =========================================================================
    b.wall_h("horizon_n", 13.5, 19.5, 31.5, doors=[(24.2, 26.8)], glass=True, door_swing_dir=-1.0)
    b.wall_v("horizon_w", 19.5, 0.22, 13.5, doors=[(5.8, 8.2)], glass=True, door_swing_dir=1.0)
    b.wall_v("horizon_e", 31.5, 0.22, 13.5, doors=[], glass=False)
    b.add_conference_table("horizon_tbl", 25.5, 6.2, 5.4, 1.8, seats_per_side=4, mat="walnut_wood", large=True)
    # 3 Raised Glowing Opal Designer Pendants anchored flush into ceiling (ZERO overlap with 98" display!)
    b.box("ceil_horizon_track", 23.2, 6.52, 27.8, 6.58, 2.94, 2.99, "mullion_dark", solid=False)
    for px in (23.7, 25.5, 27.3):
        b.cyl(f"ceil_hor_rod_{px:.1f}", px, 6.55, 2.94, 3.00, 0.014, "metal_steel", solid=False)
        b.place_cc0("modern_ceiling_lamp_01", px, 6.55, 2.485, scale=0.52, mat_override="pendant_opal_glow", name_prefix="ceil_pendant")
        b.cyl(f"ceil_hor_bulb_{px:.1f}", px, 6.55, 2.480, 2.54, 0.074, "led_warm_bright", solid=False)
    b.add_room_sign("sign_horizon", 23.55, 13.59, 1.54, "+y", "sign_horizon_mat")
    b.add_room_tablet("tab_horizon", 23.92, 13.59, 1.24, "+y", "tablet_horizon_mat")
    # 98-inch 4K Presentation Deck + Real CC0 Wooden Credenza + Kettle/Vase Coffee Service + Walnut Acoustic Slats
    b.box("horizon_cred", 23.0, 0.28, 28.0, 0.82, 0.0, 0.72, "walnut_wood", solid=True, group=4)
    b.box("horizon_cred_led", 23.1, 0.28, 27.9, 0.34, 0.02, 0.05, "led_warm", solid=False)
    b.place_cc0("modern_wooden_cabinet", 24.3, 0.56, 0.0, yaw_deg=0.0, scale=0.96)
    b.place_cc0("modern_wooden_cabinet", 26.7, 0.56, 0.0, yaw_deg=0.0, scale=0.96)
    b.place_cc0("ceramic_vase_02", 23.4, 0.56, 0.65, scale=0.95)
    b.place_cc0("vintage_electric_kettle", 26.2, 0.56, 0.65, yaw_deg=25.0, scale=0.82)
    b.place_cc0("tea_set_01", 27.4, 0.56, 0.65, yaw_deg=10.0, scale=0.52)
    b.add_wall_display("horizon_tv", 23.5, 0.24, 27.5, 0.34, 1.02, 2.34, "+y", screen_mat="boardroom_deck_mat", with_soundbar=True)
    # Dual-lens PTZ video-conferencing camera mounted centered above 98" display
    b.box("horizon_ptz_b", 25.32, 0.30, 25.68, 0.44, 2.36, 2.46, "rack_black", solid=False)
    b.cyl("horizon_ptz_l", 25.50, 0.44, 2.39, 2.44, 0.032, "metal_chrome", solid=False)
    for sx in (21.4, 21.7, 22.0, 22.3, 22.6, 22.9, 28.1, 28.4, 28.7, 29.0, 29.3, 29.6):
        b.box(b._uid("hor_slat"), sx - 0.05, 0.22, sx + 0.05, 0.28, 0.12, 2.74, "walnut_wood", solid=False)
    b.box("horizon_wb", 31.36, 4.2, 31.42, 8.4, 0.95, 2.15, "marble_white", solid=False)
    b.box("horizon_wb_tr", 31.32, 4.2, 31.42, 8.4, 0.91, 0.95, "metal_steel", solid=False)
    b.add_framed_art("horizon_art", 31.38, 10.6, 1.60, 1.05, 1.35, "-x", "art_02_mat")
    b.add_potted_tree("horizon_plant", 20.5, 1.2, 0.35, variant=1)
    b.add_potted_tree("horizon_plant2", 30.4, 1.2, 0.35, variant=2)

    # Atlas (South) & Nova (North) Meeting Rooms
    b.wall_h("atlas_nova_div", 6.8, 31.5, 40.5, doors=[], glass=False)
    b.wall_h("nova_n", 13.5, 31.5, 40.5, doors=[(34.8, 37.2)], glass=True, door_swing_dir=-1.0)
    b.add_room_sign("sign_nova", 33.85, 13.59, 1.54, "+y", "sign_nova_mat")
    b.add_room_tablet("tab_nova", 34.45, 13.59, 1.32, "+y", "tablet_nova_mat")
    b.wall_v("atlas_nova_e", 40.5, 0.22, 13.5, doors=[(2.4, 4.6)], glass=True, door_swing_dir=-1.0)
    b.add_conference_table("atlas_tbl", 35.4, 3.5, 3.2, 1.3, seats_per_side=3, mat="oak_wood", large=False)
    b.add_conference_table("nova_tbl", 36.0, 9.6, 3.2, 1.3, seats_per_side=3, mat="oak_wood", large=False)
    b.add_wall_display("atlas_tv", 31.58, 2.5, 31.66, 4.5, 1.08, 2.10, "+x", screen_mat="noc_map_mat")
    b.add_wall_display("nova_tv", 31.58, 8.6, 31.66, 10.6, 1.08, 2.10, "+x", screen_mat="noc_cloud3d_mat")
    b.add_potted_tree("atlas_plant", 32.4, 1.0, 0.30, variant=2)
    b.add_potted_tree("nova_plant", 39.5, 7.8, 0.30, variant=2)

    # =========================================================================
    # 6. ZONE 3 (SE): ROBOTICS SHOWROOM & FAST-CHARGE LAB (CURED EMPTY FLOOR!)
    # =========================================================================
    b.wall_h("showroom_n", 13.5, 44.0, 59.78, doors=[(48.0, 51.2)], glass=True, door_swing_dir=-1.0)
    b.wall_v("showroom_w", 44.0, 0.22, 13.5, doors=[(5.6, 8.2)], glass=True, door_swing_dir=1.0)
    b.add_room_sign("sign_showroom", 47.35, 13.59, 1.54, "+y", "sign_showroom_mat")

    # Central Robotics Demo Zone: refined museum-grade slatted oak demo stage + traction deck + stanchion ropes!
    b.box("showroom_arena_o", 46.8, 4.4, 52.0, 10.2, -0.002, 0.0032, "brass_trim", solid=False)
    b.box("showroom_arena_i", 46.90, 4.50, 51.90, 10.10, -0.002, 0.0040, "carpet_slate", solid=False)
    # Slatted oak & brushed stainless mobility test stage + angled demonstration ramp (x=47.8..51.0, y=5.8..8.8)
    b.box("showroom_stage_b", 48.0, 6.0, 50.8, 8.6, 0.0, 0.16, "mullion_dark", solid=True)
    b.box("showroom_stage_t", 47.96, 5.96, 50.84, 8.64, 0.16, 0.20, "oak_wood", solid=False)
    for slat_y in (6.2, 6.6, 7.0, 7.4, 7.8, 8.2):
        b.box(b._uid("stage_slat"), 48.08, slat_y - 0.03, 50.72, slat_y + 0.03, 0.20, 0.212, "walnut_wood", solid=False)
    # Subtle warm perimeter toe-kick glow & brushed-steel museum stanchions hugging the stage with solid collision proxies
    b.box("showroom_stage_led", 47.94, 5.94, 50.86, 8.66, 0.01, 0.035, "led_warm", solid=False)
    stanchions = [(47.7, 5.7), (49.4, 5.7), (51.1, 5.7), (47.7, 8.9), (49.4, 8.9), (51.1, 8.9)]
    for sx_s, sy_s in stanchions:
        b.cyl(b._uid("stanch_b"), sx_s, sy_s, 0.0, 0.025, 0.14, "metal_steel", solid=True)
        b.cyl(b._uid("stanch_p"), sx_s, sy_s, 0.025, 0.90, 0.018, "metal_chrome", solid=True)
    for (p0, p1) in [((47.7, 5.7, 0.80), (49.4, 5.7, 0.80)), ((49.4, 5.7, 0.80), (51.1, 5.7, 0.80)),
                     ((47.7, 8.9, 0.80), (49.4, 8.9, 0.80)), ((49.4, 8.9, 0.80), (51.1, 8.9, 0.80))]:
        b.capsule(b._uid("stanch_rp"), p0, p1, 0.014, "mullion_dark")
    b.box("stanch_guard_n", 47.65, 8.84, 51.15, 8.96, 0.0, 0.88, "mullion_dark", solid=True, group=4)
    b.box("stanch_guard_s", 47.65, 5.64, 51.15, 5.76, 0.0, 0.88, "mullion_dark", solid=True, group=4)
    b.place_mesh("custom_exhibit_chassis", 49.4, 7.3, 0.21, "accent_navy", yaw_deg=32.0)
    b.place_mesh("custom_exhibit_accent", 49.4, 7.3, 0.21, "metal_chrome", yaw_deg=32.0)
    # Information podium neatly offset to corner of demo stage (ZERO occlusion of centerpiece ThunderV4 robot!)
    b.box("showroom_podium", 51.05, 5.65, 51.45, 6.25, 0.0, 1.02, "walnut_wood", solid=True)
    b.place_cc0("classic_laptop", 51.25, 5.95, 1.02, yaw_deg=110.0, scale=0.48)
    # 3 Illuminated Exhibition Plinths with SCULPTED QUADRUPED EXHIBIT .obj models!
    plinths = [
        ("plinth_1", 46.2, 1.5, 48.0, 2.7, 25.0),
        ("plinth_2", 50.8, 1.5, 52.6, 2.7, -15.0),
        ("plinth_3", 56.8, 9.6, 58.6, 11.4, -130.0),
    ]
    for pname, x0, y0, x1, y1, yaw_ex in plinths:
        b.box(pname, x0, y0, x1, y1, 0.0, 0.68, "mullion_dark", solid=True)
        b.box(f"{pname}_led", x0 - 0.015, y0 - 0.015, x1 + 0.015, y1 + 0.015, 0.02, 0.05, "led_warm", solid=False)
        b.box(f"{pname}_top", x0 - 0.02, y0 - 0.02, x1 + 0.02, y1 + 0.02, 0.68, 0.72, "marble_white", solid=False)
        pcx, pcy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        b.place_mesh("custom_exhibit_chassis", pcx, pcy, 0.72, "accent_navy", yaw_deg=yaw_ex)
        b.place_mesh("custom_exhibit_accent", pcx, pcy, 0.72, "metal_chrome", yaw_deg=yaw_ex)

    # 2 Museum-Grade Glass-Hooded LiDAR & Actuator Component Display Cases + Info Totem (framed inside Tile 3!)
    for idx_dc, (dcx, dcy) in enumerate(((46.2, 6.2), (54.8, 11.0)), 1):
        b.box(f"show_case_b_{idx_dc}", dcx - 0.48, dcy - 0.48, dcx + 0.48, dcy + 0.48, 0.0, 0.88, "walnut_wood", solid=True)
        b.box(f"show_case_t_{idx_dc}", dcx - 0.50, dcy - 0.50, dcx + 0.50, dcy + 0.50, 0.88, 0.92, "marble_white", solid=False)
        b.box(f"show_case_g_{idx_dc}", dcx - 0.44, dcy - 0.44, dcx + 0.44, dcy + 0.44, 0.92, 1.56, "glass_wall", solid=False)
        b.cyl(f"show_case_m_{idx_dc}", dcx, dcy, 0.92, 1.24, 0.16, "metal_chrome", solid=False)
        b.cyl(f"show_case_r_{idx_dc}", dcx, dcy, 1.24, 1.32, 0.12, "accent_navy", solid=False)
    # Illuminated vertical Showroom Info Totem Kiosk flanking the demo stage (3.7m clear of showroom_dock!)
    b.box("show_totem_b", 52.0, 4.35, 52.65, 4.75, 0.0, 0.08, "mullion_dark", solid=True)
    b.box("show_totem_p", 52.06, 4.46, 52.59, 4.64, 0.08, 1.92, "mullion_dark", solid=True)
    b.box("show_totem_s", 52.10, 4.64, 52.55, 4.66, 0.62, 1.82, "lobby_dir_mat", solid=False)

    # Visitor Observation Lounge + Architectural Leather Bench + Designer Side Table framed cleanly inside Showroom
    b.place_cc0("mid_century_lounge_chair", 45.4, 10.6, 0.0, yaw_deg=-45.0, scale=0.75)
    b.place_cc0("coffee_table_round_01", 46.3, 11.6, 0.0, scale=0.68)
    b.place_cc0("potted_plant_04", 46.3, 11.6, 0.34, scale=1.0)
    b.box("show_bench_l", 47.4, 10.65, 49.4, 11.25, 0.0, 0.36, "mullion_dark", solid=True)
    b.box("show_bench_t", 47.35, 10.62, 49.45, 11.28, 0.36, 0.44, "leather_brown_mat", solid=False)
    b.place_cc0("modern_arm_chair_01", 52.2, 11.9, 0.0, yaw_deg=180.0, scale=0.82)
    b.place_cc0("side_table_01", 52.85, 12.1, 0.0, yaw_deg=0.0, scale=0.88)
    b.place_cc0("ceramic_vase_03", 52.85, 12.1, 0.49, scale=0.85)
    b.place_cc0("modern_arm_chair_01", 53.5, 11.9, 0.0, yaw_deg=195.0, scale=0.82)
    # Overhead brushed-aluminum Exhibition Lighting Truss + Aimed Spotlight Cans over Showroom Demo Stage!
    for tx_tr in (47.4, 51.4):
        b.box(b._uid("ceil_shtr_y"), tx_tr - 0.04, 5.2, tx_tr + 0.04, 9.4, 2.74, 2.82, "metal_steel", solid=False)
    for ty_tr in (5.2, 9.4):
        b.box(b._uid("ceil_shtr_x"), 47.4, ty_tr - 0.04, 51.4, ty_tr + 0.04, 2.74, 2.82, "metal_steel", solid=False)
    for spx, spy in ((47.8, 5.5), (49.4, 5.5), (51.0, 5.5), (47.8, 9.1), (49.4, 9.1), (51.0, 9.1)):
        b.cyl(b._uid("ceil_shcan"), spx, spy, 2.60, 2.76, 0.055, "mullion_dark", solid=False)
        b.cyl(b._uid("ceil_shglw"), spx, spy, 2.58, 2.61, 0.046, "led_warm_bright", solid=False)

    # Distinct ThunderV4 Spec Wall + Real CC0 Metal Tool Chest + Workshop Cart + Refined Fast-Charge Hub
    b.add_wall_display("showroom_tv", 59.68, 1.8, 59.76, 5.2, 1.00, 2.38, "-x", screen_mat="showroom_wall_mat")
    b.box("showroom_cab", 58.9, 5.6, 59.7, 8.6, 0.0, 1.65, "metal_steel", solid=True, group=4)
    b.place_cc0("tool_cart", 59.15, 6.4, 0.0, yaw_deg=-90.0, scale=0.88)
    b.place_cc0("metal_tool_chest", 59.22, 7.9, 0.0, yaw_deg=-90.0, scale=1.25)
    b.box("showroom_bay_frm", 55.65, 3.35, 57.35, 5.05, 0.0, 0.005, "brass_trim", solid=False)
    b.box("showroom_bay_in", 55.74, 3.44, 57.26, 4.96, 0.0, 0.007, "carpet_slate", solid=False)
    b.cyl("showroom_dock_pad", 56.5, 4.2, 0.0, 0.015, 0.62, "dock_green", solid=False)
    b.add_potted_tree("showroom_plant", 45.0, 12.4, 0.36, variant=1, scale=1.42)
    b.add_potted_tree("showroom_plant2", 54.6, 1.3, 0.34, variant=2, scale=1.35)
    b.add_potted_tree("showroom_plant3", 58.5, 12.2, 0.34, variant=1, scale=1.42)

    # =========================================================================
    # 7. ZONE 4 (MW): CAFE, ESPRESSO BAR & COLLABORATIVE TOWN-HALL PANTRY
    # =========================================================================
    b.wall_h("cafe_s", 17.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True, door_swing_dir=1.0)
    b.wall_h("cafe_n", 32.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True, door_swing_dir=-1.0)
    b.wall_v("cafe_e", 16.0, 17.5, 32.5, doors=[(23.0, 27.0)], glass=True, door_swing_dir=-1.0)

    # Back Espresso & Pantry Counter with SCULPTED ESPRESSO MACHINE, Subway Tile, Floating Shelves, Pastries & Cooler!
    b.add_room_sign("sign_cafe", 6.55, 17.41, 1.54, "-y", "sign_cafe_mat")
    b.box("cafe_counter", 0.30, 20.0, 1.45, 29.8, 0.0, 0.94, "walnut_wood", solid=True)
    b.box("cafe_counter_top", 0.28, 19.95, 1.50, 29.85, 0.94, 1.00, "marble_white", solid=False)
    # Warm-white glazed subway tile backsplash + 2 floating walnut shelves stocked with cups & bean jars
    b.box("cafe_backsplash", 0.26, 20.0, 0.34, 29.8, 1.00, 1.98, "cafe_subway_tile_mat", solid=False)
    b.box("cafe_wshelf_led", 0.30, 26.85, 0.54, 29.35, 1.515, 1.54, "led_warm", solid=False)
    for sh_i, sh_z in enumerate((1.54, 1.90), 1):
        b.box(f"cafe_wshelf_{sh_i}", 0.28, 26.8, 0.62, 29.4, sh_z, sh_z + 0.04, "walnut_wood", solid=False)
        for cy_mug in (27.1, 27.45, 27.8, 28.25, 28.65, 29.05):
            mat_m = "ceramic_white" if (int(cy_mug * 10) + sh_i) % 2 == 0 else "pastry_gold"
            b.cyl(b._uid("cafe_jar"), 0.46, cy_mug, sh_z + 0.04, sh_z + 0.19, 0.058, mat_m, solid=False)
    # Sculpted curved stainless dual-group espresso machine + Commercial Coffee Grinder + Pour-Over Kettle + Syrup Bottles + Bar Sink!
    b.place_mesh("custom_espresso_body", 0.88, 24.85, 1.00, "mullion_dark", yaw_deg=0.0)
    b.place_mesh("custom_espresso_chrome", 0.88, 24.85, 1.00, "metal_chrome", yaw_deg=0.0)
    # Stacked white porcelain espresso cups on top warmer rail of espresso machine
    for cy_c in (24.55, 24.75, 24.95, 25.15):
        b.cyl(b._uid("esp_cup"), 0.84, cy_c, 1.48, 1.56, 0.036, "ceramic_white", solid=False)
    # Commercial Mazzer-style Espresso Bean Grinder with clear hopper & dark roasted coffee beans
    b.box("cafe_grinder_b", 0.72, 25.44, 1.02, 25.68, 1.00, 1.34, "mullion_dark", solid=False)
    b.cyl("cafe_grinder_h", 0.87, 25.56, 1.34, 1.54, 0.095, "glass_wall", solid=False)
    b.cyl("cafe_grinder_bn", 0.87, 25.56, 1.35, 1.48, 0.078, "soil_dark", solid=False)
    # 3 Flavored Artisan Coffee Syrup Bottles (caramel, vanilla, hazelnut pumps) + Pour-Over Electric Kettle!
    for sy_b, smat in ((25.88, "pastry_gold"), (25.98, "accent_teal"), (26.08, "sticky_coral")):
        b.cyl(b._uid("syrup_b"), 0.56, sy_b, 1.00, 1.24, 0.036, smat, solid=False)
        b.cyl(b._uid("syrup_p"), 0.56, sy_b, 1.24, 1.31, 0.010, "ceramic_white", solid=False)
    b.place_cc0("vintage_electric_kettle", 0.92, 26.02, 1.00, yaw_deg=70.0, scale=0.82)
    b.place_cc0("tea_set_01", 0.90, 26.68, 1.00, yaw_deg=90.0, scale=0.58)
    b.place_cc0("ceramic_vase_02", 0.88, 27.55, 1.00, scale=0.92)
    # Recessed Stainless Under-Counter Bar Sink + Curved Chrome Gooseneck Faucet (y=28.2..29.1)
    b.box("cafe_sink_basin", 0.62, 28.20, 1.22, 28.95, 0.985, 1.005, "metal_steel", solid=False)
    b.cyl("cafe_faucet_p", 0.54, 28.58, 1.00, 1.32, 0.016, "metal_chrome", solid=False)
    b.capsule("cafe_faucet_n", (0.54, 28.58, 1.32), (0.74, 28.58, 1.26), 0.014, "metal_chrome")
    # Trailing botanical foliage cascading off the upper floating walnut shelf!
    b.place_cc0("fern_02", 0.48, 29.15, 1.94, yaw_deg=45.0, scale=(0.45, 0.28, 0.95))
    b.place_cc0("potted_plant_04", 0.48, 27.15, 1.94, yaw_deg=15.0, scale=0.95)
    # Illuminated Glass Pastry Showcase with 2 internal shelves & sculpted golden croissants/muffins (.obj)!
    b.box("cafe_pastry_b", 0.58, 22.3, 1.38, 23.7, 1.00, 1.12, "mullion_dark", solid=False)
    b.box("cafe_pastry_sh1", 0.64, 22.36, 1.32, 23.64, 1.12, 1.135, "marble_white", solid=False)
    b.box("cafe_pastry_sh2", 0.66, 22.38, 1.28, 23.62, 1.36, 1.375, "glass_wall", solid=False)
    b.box("cafe_pastry_led", 0.72, 22.42, 0.80, 23.58, 1.59, 1.615, "led_warm", solid=False)
    b.place_mesh("custom_cafe_pastries", 0.98, 23.00, 1.135, "pastry_gold", yaw_deg=0.0)
    b.box("cafe_pastry_g", 0.60, 22.32, 1.36, 23.68, 1.12, 1.62, "glass_wall", solid=False)
    # Commercial Double-Door Brushed-Stainless + Illuminated Glass Beverage Cooler (stocked with glowing drink shelves!)
    b.box("cafe_fridge_lbody", 0.30, 20.05, 1.34, 20.75, 0.0, 2.22, "mullion_dark", solid=False)
    b.box("cafe_fridge_rback", 0.30, 20.75, 0.92, 21.45, 0.0, 2.22, "mullion_dark", solid=False)
    b.box("cafe_fridge_rside", 0.30, 21.40, 1.38, 21.46, 0.0, 2.22, "mullion_dark", solid=False)
    b.box("cafe_fridge_rbot", 0.90, 20.75, 1.38, 21.42, 0.0, 0.14, "mullion_dark", solid=False)
    b.box("cafe_fridge_dl", 1.34, 20.08, 1.40, 20.73, 0.06, 2.02, "metal_steel", solid=False)
    b.cyl("cafe_fridge_hl", 1.43, 20.68, 0.95, 1.65, 0.014, "metal_chrome", solid=False)
    # Right glass beverage display compartment with bright cool-white backlight & 4 rows of chilled drinks!
    b.box("cafe_fridge_in", 0.92, 20.77, 0.96, 21.39, 0.14, 2.00, "led_daylight", solid=False)
    for sh_z in (0.46, 0.86, 1.26, 1.66):
        b.box(b._uid("fr_sh"), 0.96, 20.78, 1.32, 21.38, sh_z, sh_z + 0.02, "metal_steel", solid=False)
        for dy_b, bmat in ((20.88, "accent_teal"), (21.02, "pastry_gold"), (21.16, "dock_green"), (21.30, "accent_navy")):
            b.cyl(b._uid("fr_btl"), 1.15, dy_b, sh_z + 0.02, sh_z + 0.25, 0.036, bmat, solid=False)
    b.box("cafe_fridge_gl", 1.35, 20.77, 1.39, 21.41, 0.06, 2.02, "glass_wall", solid=False)
    b.cyl("cafe_fridge_hr", 1.43, 20.82, 0.95, 1.65, 0.014, "metal_chrome", solid=False)
    b.box("cafe_fridge_hd", 1.34, 20.08, 1.41, 21.44, 2.03, 2.22, "rack_black", solid=False)
    b.box("cafe_fridge_led", 1.40, 20.92, 1.42, 21.26, 2.08, 2.16, "led_cyan", solid=False)
    # Crisp readable Specialty Roastery Menu Chalkboard framed in walnut
    b.box("cafe_menu_fr", 0.25, 23.45, 0.32, 26.65, 1.96, 2.70, "walnut_wood", solid=False)
    b.box("cafe_menu", 0.32, 23.51, 0.34, 26.59, 2.02, 2.64, "cafe_menu_mat", solid=False)

    # Serving Marble Island Bar + Kraft Coffee Bean Bags + Napkin Caddy + Pour-Over Carafe + 4 Bar Stools!
    b.box("cafe_island", 3.4, 23.0, 4.5, 27.0, 0.0, 0.96, "walnut_wood", solid=True)
    b.box("cafe_island_top", 3.35, 22.95, 4.62, 27.05, 0.96, 1.02, "marble_white", solid=False)
    b.box("cafe_isl_kick", 4.48, 23.04, 4.52, 26.96, 0.03, 0.08, "led_warm", solid=False)
    # Specialty café island storytelling props (kraft bean bags, wooden napkin box, glass pour-over server & ceramic mugs)
    b.box("cafe_isl_nap", 3.85, 23.38, 4.06, 23.56, 1.02, 1.13, "walnut_wood", solid=False)
    b.box("cafe_isl_bag1", 3.82, 26.25, 3.96, 26.42, 1.02, 1.24, "pastry_gold", solid=False)
    b.box("cafe_isl_bag2", 3.92, 26.46, 4.06, 26.62, 1.02, 1.22, "oak_wood", solid=False)
    b.cyl("cafe_isl_srv", 3.95, 24.85, 1.02, 1.18, 0.055, "glass_wall", solid=False)
    b.cyl("cafe_isl_m1", 4.18, 24.45, 1.02, 1.11, 0.036, "ceramic_white", solid=False)
    b.cyl("cafe_isl_m2", 4.15, 25.55, 1.02, 1.11, 0.036, "accent_teal", solid=False)
    for sy_st in (23.6, 24.55, 25.45, 26.4):
        b.place_cc0("bar_chair_round_01", 4.86, sy_st, 0.0, yaw_deg=b.rng.uniform(0, 360), scale=0.98)
    b.box("ceil_cafe_track", 3.92, 23.4, 3.98, 26.6, 2.94, 2.99, "mullion_dark", solid=False)
    for py_l in (23.8, 25.0, 26.2):
        b.cyl(f"ceil_cafe_rod_{py_l:.1f}", 3.95, py_l, 2.94, 3.00, 0.014, "metal_steel", solid=False)
        b.place_cc0("modern_ceiling_lamp_01", 3.95, py_l, 2.39, scale=0.62, mat_override="pendant_opal_glow", name_prefix="ceil_pendant")
        b.cyl(f"ceil_caf_bulb_{py_l:.1f}", 3.95, py_l, 2.385, 2.45, 0.085, "led_warm_bright", solid=False)

    # Real CC0 CoffeeCart_01 + Standing Menu Chalkboard + Cozy Banquette Sofa Lounge + Condiment Credenza!
    b.place_cc0("CoffeeCart_01", 3.6, 31.55, 0.0, yaw_deg=0.0, scale=0.68)
    b.place_cc0("standing_chalkboard_01", 6.2, 18.4, 0.0, yaw_deg=25.0, scale=0.88)
    b.add_cc0_sofa("cafe_banquette", 3.6, 18.45, 2.5, 0.85, facing="north", style="sofa_03")
    b.place_cc0("modern_coffee_table_01", 3.6, 19.65, 0.0, yaw_deg=90.0, scale=0.92)
    b.place_cc0("WetFloorSign_01", 15.1, 22.2, 0.0, yaw_deg=-25.0, scale=0.95)
    b.place_cc0("modern_wooden_cabinet", 15.45, 28.4, 0.0, yaw_deg=-90.0, scale=0.88)
    b.place_cc0("ceramic_vase_01", 15.45, 28.0, 0.60, scale=0.80)

    # Low Walnut Botanical Divider Planter in Mid-Café + 8 Cozy Bistro Tables (clean foreground sightline to Island Bar!)
    b.add_planter_box("cafe_mid_planter", 8.2, 22.7, hx=0.72, hy=0.22, idx=3)
    for k, (tx, ty) in enumerate(
        [(6.8, 20.8), (9.8, 20.3), (13.0, 20.6), (6.8, 27.6), (11.8, 23.2), (6.8, 29.8), (9.8, 29.7), (13.0, 29.4)], 1
    ):
        b.cyl(f"bistro_base_{k}", tx, ty, 0.0, 0.72, 0.44, "desk_frame", solid=True, group=4)
        b.cyl(f"bistro_top_{k}", tx, ty, 0.72, 0.76, 0.56, "oak_wood", solid=True, group=4)
        b.place_cc0("round_wooden_table_01", tx, ty, 0.0, scale=(0.82, 0.82, 0.75))
        if k in (4, 5):
            b.place_cc0("classic_laptop", tx - 0.10, ty + 0.06, 0.755, yaw_deg=k * 35.0, scale=0.46)
            b.cyl(f"bistro_mug_{k}", tx + 0.18, ty - 0.08, 0.755, 0.845, 0.036, "ceramic_white", solid=False)
        else:
            b.place_cc0("tea_set_01", tx, ty, 0.755, yaw_deg=k * 55.0, scale=0.44)
        b.place_cc0("dining_chair_02", tx - 0.72, ty, 0.0, yaw_deg=90.0 + b.rng.uniform(-12, 12), scale=0.96)
        b.place_cc0("dining_chair_02", tx + 0.72, ty, 0.0, yaw_deg=-90.0 + b.rng.uniform(-12, 12), scale=0.96)
    b.add_potted_tree("cafe_plant_1", 14.8, 18.7, 0.36, variant=1, scale=1.42)
    b.add_potted_tree("cafe_plant_2", 14.8, 31.3, 0.36, variant=2, scale=1.38)

    # =========================================================================
    # 8. ZONE 5 (MC): OPEN ENGINEERING BULLPEN (6 WORKSTATION PODS + PHONE BOOTH)
    # =========================================================================
    for k, (px, py) in enumerate(
        [(20.4, 18.2), (26.6, 18.2), (33.4, 18.2), (39.6, 18.2),
         (20.4, 31.8), (26.6, 31.8), (33.4, 31.8), (39.6, 31.8)], 1
    ):
        b.add_planter_box(f"bp_planter_{k}", px, py, hx=0.65, hy=0.22, idx=k)

    pod_idx = 0
    for r_idx, py in enumerate((21.2, 28.8), 1):
        for c_idx, px in enumerate((23.0, 30.0, 37.0), 1):
            pod_idx += 1
            b.add_workstation_pod(f"pod_r{r_idx}c{c_idx}", px, py, pod_idx)

    # Acoustic Glass & Walnut Phone Booth on North Bullpen edge + 2 Mobile Agile Whiteboards!
    b.box("bp_booth_bk", 29.35, 31.85, 30.65, 32.02, 0.0, 2.24, "walnut_wood", solid=True)
    b.box("bp_booth_l", 29.35, 30.85, 29.48, 31.95, 0.0, 2.24, "walnut_wood", solid=True)
    b.box("bp_booth_r", 30.52, 30.85, 30.65, 31.95, 0.0, 2.24, "walnut_wood", solid=True)
    b.box("bp_booth_top", 29.35, 30.85, 30.65, 32.02, 2.20, 2.28, "mullion_dark", solid=False)
    b.box("bp_booth_gl", 29.50, 30.85, 30.50, 30.89, 0.04, 2.18, "glass_wall", solid=True)
    b.box("bp_booth_sh", 29.50, 31.42, 30.50, 31.84, 0.96, 1.00, "oak_wood", solid=False)
    b.box("bp_booth_led", 29.60, 31.20, 30.40, 31.55, 2.16, 2.19, "led_warm", solid=False)
    b.place_cc0("bar_chair_round_01", 30.0, 31.22, 0.0, yaw_deg=180.0, scale=0.92)
    b.add_mobile_whiteboard("bp_wb_1", 26.5, 21.2, axis="y")
    b.add_mobile_whiteboard("bp_wb_2", 33.5, 28.8, axis="y")
    # Collaborative Oak Stand-Up Engineering Huddle Table in Mid-East Bullpen (2.8m clear of eng_bullpen POI!)
    b.box("bp_huddle_b", 32.85, 24.48, 34.85, 25.52, 0.0, 0.98, "desk_frame", solid=True, group=4)
    for hlx in (32.95, 34.75):
        for hly in (24.55, 25.45):
            b.box(b._uid("bp_hl"), hlx - 0.025, hly - 0.025, hlx + 0.025, hly + 0.025, 0.0, 0.98, "desk_frame", solid=False)
    b.box("bp_huddle_t", 32.80, 24.42, 34.90, 25.58, 0.98, 1.03, "oak_wood", solid=False)
    b.place_cc0("classic_laptop", 33.45, 25.05, 1.03, yaw_deg=25.0, scale=0.52)
    b.place_cc0("binder_notebook", 34.25, 24.92, 1.03, yaw_deg=-18.0, scale=0.90)
    b.cyl("bp_hud_mug", 33.95, 25.25, 1.03, 1.12, 0.036, "ceramic_white", solid=False)
    for hsx in (33.35, 34.35):
        b.place_cc0("bar_chair_round_01", hsx, 24.10, 0.0, yaw_deg=15.0, scale=0.96)
        b.place_cc0("bar_chair_round_01", hsx, 25.90, 0.0, yaw_deg=195.0, scale=0.96)
    # Compact 2-Seat West Focus Desk Pod in Mid-West Bullpen (6.0m clear of eng_bullpen POI!)
    b.box("bp_midw_b", 22.0, 24.48, 24.0, 25.52, 0.0, 0.72, "desk_frame", solid=True, group=4)
    b.box("bp_midw_t", 21.95, 24.42, 24.05, 25.58, 0.72, 0.76, "oak_wood", solid=False)
    b.box("bp_midw_div", 22.02, 24.97, 23.98, 25.03, 0.76, 1.12, "felt_blue", solid=False)
    for msgn in (-1.0, 1.0):
        b.place_mesh("custom_mon_stand", 23.0, 25.0 + msgn * 0.16, 0.76, "metal_steel", yaw_deg=0.0 if msgn > 0 else 180.0)
        b.place_mesh("custom_mon_body", 23.0, 25.0 + msgn * 0.16, 0.76, "mullion_dark", yaw_deg=0.0 if msgn > 0 else 180.0)
        b.place_mesh("custom_mon_screen", 23.0, 25.0 + msgn * 0.16, 0.76, "ide_code_mat" if msgn > 0 else "ide_cad_mat", yaw_deg=0.0 if msgn > 0 else 180.0)
        b.add_ergonomic_chair("bp_mw_c", 23.0, 25.0 + msgn * 0.88, facing_deg=180.0 if msgn > 0 else 0.0)

    # =========================================================================
    # 9. ZONE 6 (ME): HARDWARE PROTOTYPING STUDIO (100% INDUSTRIAL LAB — ZERO SOFA!)
    # =========================================================================
    b.wall_h("studio_s", 17.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True, door_swing_dir=1.0)
    b.wall_h("studio_n", 32.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True, door_swing_dir=-1.0)
    b.wall_v("studio_w", 44.0, 17.5, 32.5, doors=[(23.6, 26.4)], glass=True, door_swing_dir=1.0)
    b.add_room_sign("sign_studio", 49.75, 32.59, 1.54, "+y", "sign_studio_mat")
    b.add_room_tablet("tab_studio", 50.12, 32.59, 1.24, "+y", "tablet_studio_mat")

    # Central ESD Hardware Workbench Island + 80/20 Aluminum Quadruped Gait-Test Gantry + Optical Microscope!
    b.box("studio_island_base", 48.2, 22.8, 51.4, 24.1, 0.0, 0.84, "desk_frame", solid=True)
    b.box("studio_island_top", 48.1, 22.7, 51.5, 24.2, 0.84, 0.89, "oak_wood", solid=True)
    b.box("studio_esd_mat", 48.35, 22.85, 51.25, 24.05, 0.89, 0.90, "esd_green", solid=False)
    # Sleek brushed-aluminum 80/20 overhead test gantry + warm LED workbench task bar spanning the island!
    for gx in (48.22, 51.38):
        b.box(b._uid("st_gant_p"), gx - 0.025, 23.42, gx + 0.025, 23.48, 0.89, 2.08, "metal_steel", solid=False)
    b.box("st_gant_top", 48.20, 23.41, 51.40, 23.49, 2.04, 2.10, "metal_steel", solid=False)
    b.box("st_gant_led", 48.45, 23.43, 51.15, 23.47, 2.025, 2.042, "led_daylight", solid=False)
    b.place_cc0("classic_laptop", 48.75, 23.45, 0.90, yaw_deg=165.0, scale=0.55)
    b.place_cc0("industrial_microscope", 49.45, 23.58, 0.90, yaw_deg=-25.0, scale=0.92)
    b.place_cc0("screwdrivers_02", 49.85, 23.20, 0.90, yaw_deg=35.0, scale=1.0)
    b.place_cc0("desk_lamp_arm_01", 48.35, 23.85, 0.90, yaw_deg=-40.0, scale=0.65)
    b.place_cc0("plastic_thermos", 51.15, 23.85, 0.90, yaw_deg=15.0, scale=0.80)
    # Glowing green-waveform benchtop oscilloscope + power strip + component organizer tray right on ESD island!
    b.box("st_is_osc_b", 48.35, 23.02, 48.72, 23.36, 0.90, 1.14, "mullion_dark", solid=False)
    b.box("st_is_osc_s", 48.33, 23.07, 48.355, 23.31, 0.96, 1.11, "noc_fleet_kpi_mat", solid=False)
    b.box("st_is_pstrip", 49.05, 23.94, 49.65, 24.02, 0.90, 0.93, "ceramic_white", solid=False)
    b.box("st_is_tray", 49.75, 23.75, 50.15, 24.00, 0.90, 0.95, "accent_navy", solid=False)
    b.place_mesh("custom_exhibit_chassis", 50.52, 23.42, 0.90, "accent_navy", yaw_deg=15.0)
    b.place_mesh("custom_exhibit_accent", 50.52, 23.42, 0.90, "metal_chrome", yaw_deg=15.0)
    b.add_ergonomic_chair("studio_ch1", 49.0, 22.25, facing_deg=0.0)
    b.add_ergonomic_chair("studio_ch2", 50.5, 22.25, facing_deg=0.0)

    # East Fabrication Bench + Wall Tool Pegboard + 6-Spool Filament Rack + 3D Printers + Real CC0 Multimeter & Toolbox!
    b.box("studio_ebench", 58.2, 19.6, 59.7, 30.4, 0.0, 0.88, "metal_steel", solid=True)
    b.box("studio_eb_top", 58.15, 19.55, 59.72, 30.45, 0.88, 0.92, "oak_wood", solid=False)
    b.box("studio_peg_fr", 59.68, 22.8, 59.76, 26.6, 1.18, 2.22, "mullion_dark", solid=False)
    b.box("studio_peg_bd", 59.66, 22.86, 59.68, 26.54, 1.24, 2.16, "studio_pegboard_mat", solid=False)
    # 6-Spool colorful 3D-printer filament wall rack above South 3D printer
    b.box("studio_fil_bar", 59.54, 26.75, 59.72, 29.15, 1.88, 1.94, "metal_steel", solid=False)
    for fi, (fy_sp, fmat) in enumerate(zip(
        (27.0, 27.38, 27.76, 28.14, 28.52, 28.90),
        ("accent_teal", "sticky_coral", "safety_yellow", "accent_navy", "dock_green", "ceramic_white"),
    )):
        b.cyl(f"studio_spool_{fi}", 59.56, fy_sp, 1.94, 2.04, 0.11, fmat, solid=False)
    for k, py_pr in enumerate((21.6, 28.0), 1):
        b.box(f"studio_printer_{k}", 58.4, py_pr - 0.45, 59.3, py_pr + 0.45, 0.92, 1.66, "mullion_dark", solid=False)
        b.box(f"studio_pr_win_{k}", 58.38, py_pr - 0.34, 58.42, py_pr + 0.34, 1.04, 1.54, "glass_wall", solid=False)
        b.box(f"studio_pr_glow_{k}", 58.48, py_pr - 0.28, 59.18, py_pr + 0.28, 1.06, 1.50, "led_warm", solid=False)
        b.cyl(f"studio_pr_spl_{k}", 58.85, py_pr, 1.66, 1.76, 0.14, "accent_teal", solid=False)
    b.place_cc0("metal_tool_chest", 58.95, 24.4, 0.92, yaw_deg=-90.0, scale=0.95)
    b.place_cc0("retro_multimeter", 58.85, 23.45, 0.92, yaw_deg=-80.0, scale=0.95)
    b.place_cc0("metal_toolbox", 58.90, 29.45, 0.92, yaw_deg=-90.0, scale=0.95)
    b.place_cc0("classic_laptop", 58.85, 25.8, 0.92, yaw_deg=-90.0, scale=0.55)
    b.place_cc0("desk_lamp_arm_01", 59.15, 26.5, 0.92, yaw_deg=-115.0, scale=0.65)
    b.place_cc0("power_box_01", 59.56, 20.1, 1.48, yaw_deg=-90.0, scale=0.90)
    b.place_cc0("korean_fire_extinguisher_01", 59.25, 18.6, 0.0, yaw_deg=-90.0, scale=0.92)
    # 2 Rolling Tool Carts + Industrial Storage Cart + 2 Steel Parts Shelves stocked with cartons & plastic crates
    b.place_cc0("tool_cart", 56.6, 21.2, 0.0, yaw_deg=-15.0, scale=0.88)
    b.place_cc0("industrial_storage_cart", 46.6, 20.6, 0.0, yaw_deg=72.0, scale=0.72)
    for sh_x in (54.4, 56.8):
        b.place_cc0("steel_frame_shelves_01", sh_x, 18.55, 0.0, yaw_deg=0.0, scale=0.105)
        b.place_cc0("plastic_crate_02", sh_x - 0.24, 18.55, 0.56, yaw_deg=4.0, scale=0.88)
        b.place_cc0("cardboard_box_01", sh_x + 0.22, 18.55, 1.12, yaw_deg=-12.0, scale=0.74)

    # 2nd & 3rd ESD Electronics & Firmware Workbenches (replacing mismatched living-room sofa!)
    b.box("studio_wb2_base", 53.9, 27.65, 56.7, 28.75, 0.0, 0.84, "desk_frame", solid=True)
    b.box("studio_wb2_top", 53.82, 27.58, 56.78, 28.82, 0.84, 0.89, "oak_wood", solid=False)
    b.box("studio_wb2_esd", 54.05, 27.72, 56.55, 28.68, 0.89, 0.90, "esd_green", solid=False)
    b.place_mesh("custom_mon_stand", 54.7, 28.45, 0.90, "metal_steel", yaw_deg=180.0)
    b.place_mesh("custom_mon_body", 54.7, 28.45, 0.90, "mullion_dark", yaw_deg=180.0)
    b.place_mesh("custom_mon_screen", 54.7, 28.45, 0.90, "ide_cad_mat", yaw_deg=180.0)
    b.place_cc0("classic_laptop", 55.9, 28.25, 0.90, yaw_deg=160.0, scale=0.52)
    b.place_cc0("desk_lamp_arm_01", 56.45, 28.55, 0.90, yaw_deg=-130.0, scale=0.62)
    b.add_ergonomic_chair("studio_wb2_c1", 54.7, 27.15, facing_deg=0.0)
    b.add_ergonomic_chair("studio_wb2_c2", 55.9, 27.15, facing_deg=0.0)

    # 3rd Soldering & Oscilloscope ESD Bench along North-East Glass Wall
    b.box("studio_wb3_base", 53.7, 30.85, 56.9, 31.85, 0.0, 0.84, "desk_frame", solid=True)
    b.box("studio_wb3_top", 53.62, 30.78, 56.98, 31.92, 0.84, 0.89, "oak_wood", solid=False)
    b.box("studio_wb3_esd", 53.85, 30.92, 56.75, 31.78, 0.89, 0.90, "esd_green", solid=False)
    b.place_mesh("custom_mon_stand", 54.5, 31.50, 0.90, "metal_steel", yaw_deg=180.0)
    b.place_mesh("custom_mon_body", 54.5, 31.50, 0.90, "mullion_dark", yaw_deg=180.0)
    b.place_mesh("custom_mon_screen", 54.5, 31.50, 0.90, "noc_fleet_kpi_mat", yaw_deg=180.0)
    b.box("studio_osc_body", 55.55, 31.22, 56.25, 31.68, 0.90, 1.24, "metal_steel", solid=False)
    b.box("studio_osc_scr", 55.62, 31.20, 56.18, 31.22, 0.96, 1.18, "noc_cloud3d_mat", solid=False)
    b.place_cc0("bar_chair_round_01", 54.6, 30.35, 0.0, yaw_deg=0.0, scale=0.92)
    b.place_cc0("bar_chair_round_01", 55.9, 30.35, 0.0, yaw_deg=12.0, scale=0.92)
    # Engineering Critique Zone + Rolling Mobile Oscilloscope Test Cart & 2nd Circuit Whiteboard (clean Shot 8 framing!)
    b.add_mobile_whiteboard("studio_wb_mob", 47.0, 29.2, axis="x")
    b.add_mobile_whiteboard("studio_wb_mid", 51.4, 27.6, axis="x")
    # Mobile 2-tier Oscilloscope & Power-Supply Testing Cart (3.2m South of design_studio POI!)
    b.box("studio_ocart_b", 53.35, 21.65, 54.25, 22.35, 0.06, 0.84, "mullion_dark", solid=True, group=4)
    for clx in (53.40, 54.20):
        for cly in (21.70, 22.30):
            b.cyl(b._uid("oc_lg"), clx, cly, 0.04, 0.84, 0.018, "metal_steel", solid=False)
    b.box("studio_ocart_s1", 53.35, 21.65, 54.25, 22.35, 0.24, 0.28, "metal_steel", solid=False)
    b.box("studio_ocart_s2", 53.35, 21.65, 54.25, 22.35, 0.82, 0.86, "oak_wood", solid=False)
    b.box("studio_ocart_osc", 53.50, 21.82, 54.10, 22.18, 0.86, 1.24, "mullion_dark", solid=False)
    b.box("studio_ocart_scr", 53.55, 22.18, 54.05, 22.20, 0.94, 1.18, "noc_fleet_kpi_mat", solid=False)
    b.box("studio_ocart_psu", 53.50, 21.78, 54.05, 22.18, 0.28, 0.48, "metal_steel", solid=False)
    b.box("studio_ref_tbl", 45.4, 30.6, 48.2, 31.6, 0.0, 0.76, "oak_wood", solid=True)
    b.place_cc0("binder_notebook", 46.2, 31.1, 0.76, yaw_deg=14.0, scale=0.90)
    b.place_cc0("stationery_supplies", 47.2, 31.1, 0.76, yaw_deg=-18.0, scale=0.95)
    b.add_potted_tree("studio_plant", 45.2, 18.8, 0.36, variant=1)
    b.add_potted_tree("studio_plant3", 57.9, 31.2, 0.34, variant=2)

    # =========================================================================
    # 10. ZONE 7 (NW): EXECUTIVE CEO SUITE & QUIET LIBRARY / FOCUS WING
    # =========================================================================
    b.wall_h("exec_s", 36.5, 0.22, 16.0, doors=[(4.0, 6.2), (11.1, 13.5)], glass=True, door_swing_dir=1.0)
    b.wall_v("exec_div", 8.6, 36.5, 49.78, doors=[], glass=False)
    b.wall_v("exec_e", 16.0, 36.5, 49.78, doors=[(41.4, 43.8)], glass=True, door_swing_dir=-1.0)
    b.add_room_sign("sign_library", 10.50, 36.41, 1.54, "-y", "sign_library_mat")

    # CEO Suite: Executive Walnut Desk + Curved Monitor + CC0 Lamp + 2 Guest Armchairs + Credenza + Lounge!
    b.box("ceo_desk", 2.8, 45.2, 5.8, 46.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.box("ceo_return", 5.0, 43.8, 5.8, 45.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.add_contact_ao(4.3, 45.5, 1.65, 0.75)
    b.place_mesh("custom_mon_stand", 4.1, 45.52, 0.76, "metal_steel", yaw_deg=0.0)
    b.place_mesh("custom_mon_body", 4.1, 45.52, 0.76, "mullion_dark", yaw_deg=0.0)
    b.place_mesh("custom_mon_screen", 4.1, 45.52, 0.76, "boardroom_deck_mat", yaw_deg=0.0)
    b.place_cc0("desk_lamp_arm_01", 3.15, 45.82, 0.76, yaw_deg=45.0, scale=0.62)
    b.place_cc0("standing_picture_frame_01", 5.35, 45.82, 0.76, yaw_deg=-25.0, scale=1.0)
    b.place_cc0("book_encyclopedia_set_01", 5.38, 44.5, 0.76, yaw_deg=90.0, scale=0.80)
    b.add_ergonomic_chair("ceo_ch", 4.1, 46.85, facing_deg=180.0, mesh_mat="leather_brown_mat")
    # 2 Guest executive armchairs facing CEO desk
    b.place_cc0("modern_arm_chair_01", 3.4, 44.15, 0.0, yaw_deg=15.0, scale=0.82)
    b.place_cc0("modern_arm_chair_01", 4.5, 44.15, 0.0, yaw_deg=-15.0, scale=0.82)
    # Credenza + Modern Art + Sleek Sofa_02 Lounge + Standing Brass Floor Lamp + Coffee Service!
    b.box("ceo_credenza", 1.8, 48.9, 6.8, 49.65, 0.0, 0.82, "walnut_wood", solid=True, group=4)
    b.box("ceo_cred_led", 1.9, 48.88, 6.7, 48.94, 0.02, 0.05, "led_warm", solid=False)
    b.place_cc0("modern_wooden_cabinet", 3.0, 49.30, 0.0, yaw_deg=180.0, scale=0.96)
    b.place_cc0("modern_wooden_cabinet", 5.6, 49.30, 0.0, yaw_deg=180.0, scale=0.96)
    b.place_cc0("ceramic_vase_02", 2.4, 49.28, 0.65, scale=0.98)
    b.place_cc0("vintage_electric_kettle", 5.95, 49.28, 0.65, yaw_deg=155.0, scale=0.84)
    b.add_framed_art("ceo_art", 4.3, 49.64, 1.72, 2.20, 1.25, "-y", "art_01_mat")
    b.add_cc0_sofa("ceo_sofa", 2.0, 39.8, 0.90, 2.1, facing="east", style="sofa_02")
    b.add_floor_lamp("ceo_flamp", 1.55, 41.35)
    b.place_cc0("coffee_table_round_01", 3.65, 39.8, 0.0, scale=0.72)
    b.place_cc0("tea_set_01", 3.65, 39.8, 0.36, scale=0.46)
    b.place_cc0("mid_century_lounge_chair", 4.65, 38.6, 0.0, yaw_deg=-130.0, scale=0.76)
    b.place_cc0("side_table_01", 5.45, 39.3, 0.0, yaw_deg=20.0, scale=0.90)
    b.place_cc0("ceramic_vase_03", 5.45, 39.3, 0.50, scale=0.90)
    b.add_framed_art("ceo_art2", 8.50, 42.2, 1.65, 1.15, 1.40, "-x", "art_02_mat")
    b.add_potted_tree("ceo_plant", 7.4, 48.4, 0.36, variant=1, scale=1.42)

    # Quiet Library / Focus Room: 4 Real CC0 Wooden Book Shelves + Encyclopedia Sets + Reading Table + Lounge Nook!
    b.box("lib_shelf", 9.6, 48.9, 15.0, 49.65, 0.0, 2.10, "walnut_wood", solid=True, group=4)
    b.box("lib_shelf_led_l", 9.54, 49.54, 9.59, 49.62, 0.35, 2.02, "led_warm", solid=False)
    b.box("lib_shelf_led_r", 15.01, 49.54, 15.06, 49.62, 0.35, 2.02, "led_warm", solid=False)
    for lx_sh in (10.2, 11.4, 12.6, 13.8):
        b.place_cc0("wooden_display_shelves_01", lx_sh, 49.32, 0.0, yaw_deg=90.0, scale=(1.05, 1.05, 1.25), ao_pad=(0.56, 0.28))
        b.place_cc0("book_encyclopedia_set_01", lx_sh, 49.28, 0.56, yaw_deg=0.0, scale=0.95)
        b.place_cc0("book_encyclopedia_set_01", lx_sh, 49.28, 1.08, yaw_deg=180.0, scale=0.90)
    b.box("lib_table", 10.6, 44.8, 13.8, 46.0, 0.0, 0.76, "oak_wood", solid=True)
    b.add_contact_ao(12.2, 45.4, 1.72, 0.72)
    for lx in (11.5, 12.9):
        b.place_cc0("desk_lamp_arm_01", lx, 45.4, 0.76, yaw_deg=35.0, scale=0.60)
        b.add_ergonomic_chair(f"lib_chn_{lx:.0f}", lx, 46.42, facing_deg=180.0)
        b.add_ergonomic_chair(f"lib_chs_{lx:.0f}", lx, 44.38, facing_deg=0.0)
    b.place_cc0("mid_century_lounge_chair", 10.0, 39.2, 0.0, yaw_deg=45.0, scale=0.76, ao_pad=(0.45, 0.45))
    b.add_framed_art("lib_art", 8.70, 43.2, 1.65, 1.15, 1.40, "+x", "art_03_mat")
    b.add_potted_tree("lib_plant", 9.6, 37.7, 0.34, variant=2)

    # =========================================================================
    # 11. ZONE 8 (NC): RAISED-FLOOR SERVER ROOM (+0.12 m + RAMP) & IT NOC
    # =========================================================================
    b.wall_h("srv_s", 36.5, 19.5, 32.5, doors=[(24.8, 27.2)], glass=False)
    b.wall_v("srv_w", 19.5, 36.5, 49.78, doors=[], glass=False)
    b.wall_v("srv_e", 32.5, 36.5, 49.78, doors=[], glass=False)
    # Wall-mounted RFID badge security reader + Room Plaque beside Server Room doorway
    b.add_room_sign("sign_server", 24.05, 36.41, 1.54, "-y", "sign_server_mat")
    b.box("srv_rfid_box", 24.42, 36.37, 24.56, 36.42, 1.14, 1.32, "mullion_dark", solid=False)
    b.box("srv_rfid_led", 24.45, 36.36, 24.53, 36.37, 1.26, 1.29, "dock_green", solid=False)

    b.box("srv_raised_floor", 19.62, 39.0, 32.38, 49.70, 0.0, 0.12, "floor_server", solid=True)
    ramp_rx = math.atan2(0.12, 2.0)
    ramp_hz = 0.06
    ramp_cz = 0.06 - ramp_hz * math.cos(ramp_rx)
    b.box_center(
        "srv_ramp",
        pos=(26.0, 38.0, ramp_cz),
        size=(1.40, 1.005, ramp_hz),
        material="ramp_metal",
        solid=True,
        euler=(ramp_rx, 0.0, 0.0),
    )
    b.box("srv_ramp_tact_bot", 24.65, 36.82, 27.35, 36.98, 0.0, 0.004, "safety_yellow", solid=False)
    b.box("srv_ramp_tact_top", 24.65, 39.02, 27.35, 39.20, 0.12, 0.124, "safety_yellow", solid=False)
    for rx_rail in (24.62, 27.38):
        for ry_post, rz_base in ((37.05, 0.067), (38.00, 0.12), (38.95, 0.12)):
            b.cyl(b._uid("ramp_post"), rx_rail, ry_post, rz_base, rz_base + 0.92, 0.022, "metal_chrome", solid=True)
            b.cyl(b._uid("ramp_flange"), rx_rail, ry_post, rz_base, rz_base + 0.014, 0.056, "metal_chrome", solid=False)
            b.cyl(b._uid("ramp_collar"), rx_rail, ry_post, rz_base + 0.014, rz_base + 0.032, 0.032, "metal_steel", solid=False)
        b.capsule(b._uid("ramp_rail_t"), (rx_rail, 37.05, 0.92), (rx_rail, 38.95, 1.04), 0.024, "metal_chrome")
        b.capsule(b._uid("ramp_rail_m"), (rx_rail, 37.05, 0.50), (rx_rail, 38.95, 0.62), 0.016, "metal_chrome")

    b.box("srv_apron_w", 19.62, 36.62, 24.55, 39.0, 0.0, 0.85, "mullion_dark", solid=True)
    b.box("srv_apron_e", 27.45, 36.62, 32.38, 39.0, 0.0, 0.85, "mullion_dark", solid=True)

    for idx, ry0 in enumerate((40.2, 42.4, 44.6, 46.8), 1):
        b.add_server_rack(f"rack_w{idx}", 21.8, ry0, 23.8, ry0 + 1.5, 0.12, led_side="east")
        b.add_server_rack(f"rack_e{idx}", 28.2, ry0, 30.2, ry0 + 1.5, 0.12, led_side="west")
    # True Open Ladder-Rung Overhead Metal Cable Trays with Fiber Conduit Bundles (ZERO solid blue slabs!)
    for tx_tr in (22.8, 29.2):
        b.box(b._uid("srv_tr_rl"), tx_tr - 0.30, 39.6, tx_tr - 0.25, 49.0, 2.46, 2.54, "metal_steel", solid=False)
        b.box(b._uid("srv_tr_rr"), tx_tr + 0.25, 39.6, tx_tr + 0.30, 49.0, 2.46, 2.54, "metal_steel", solid=False)
        for ry_rg in [39.8 + k * 0.45 for k in range(21)]:
            b.box(b._uid("srv_tr_rg"), tx_tr - 0.26, ry_rg - 0.018, tx_tr + 0.26, ry_rg + 0.018, 2.47, 2.50, "metal_steel", solid=False)
        # Bundled blue fiber-optic & amber power conduit runs resting cleanly on the ladder rungs
        b.cyl(b._uid("srv_cbl_b"), tx_tr - 0.10, 44.3, 2.51, 2.53, 0.035, "accent_navy", solid=False)
        b.box(b._uid("srv_cbl_1"), tx_tr - 0.16, 39.7, tx_tr - 0.04, 48.9, 2.50, 2.545, "accent_navy", solid=False)
        b.box(b._uid("srv_cbl_2"), tx_tr + 0.06, 39.7, tx_tr + 0.14, 48.9, 2.50, 2.535, "safety_yellow", solid=False)
        # Vertical threaded hanger rods anchoring cable ladders to ceiling slab
        for hy_rod in (40.2, 43.2, 46.2, 48.6):
            for rx_off in (-0.28, 0.28):
                b.cyl(b._uid("ceil_srv_rod"), tx_tr + rx_off, hy_rod, 2.54, 3.00, 0.010, "metal_steel", solid=False)
    # Frosted Glass Cold-Aisle Containment Header Spanning Central Server Aisle (z=2.26..2.52)
    for ay_arch in (40.2, 43.0, 45.8, 48.4):
        b.box(b._uid("srv_aisle_b"), 23.80, ay_arch - 0.035, 28.20, ay_arch + 0.035, 2.26, 2.33, "metal_steel", solid=False)
    b.box("srv_aisle_gl", 23.85, 40.2, 28.15, 48.4, 2.33, 2.355, "glass_wall", solid=False)
    b.box("srv_aisle_tr", 25.92, 40.3, 26.08, 48.3, 2.30, 2.335, "mullion_dark", solid=False)
    b.box("srv_aisle_led", 25.96, 40.35, 26.04, 48.25, 2.292, 2.305, "led_daylight", solid=False)
    b.box("srv_crac", 24.2, 49.00, 27.8, 49.68, 0.12, 2.28, "metal_steel", solid=True)
    b.box("srv_crac_vent", 24.45, 48.98, 27.55, 49.00, 0.22, 1.02, "crac_louver_mat", solid=False)
    b.box("srv_crac_scr_fr", 24.48, 48.96, 27.52, 49.00, 1.12, 2.16, "mullion_dark", solid=False)
    b.box("srv_crac_scr", 24.55, 48.94, 27.45, 48.96, 1.18, 2.10, "dcim_wall_mat", solid=False)
    # Tier-4 Data-Center MEP Realism: Red Fire-Suppression Pipe Manifold, PDU Breaker Box, Extinguisher & Parked KVM Crash-Cart!
    for fpx in (19.95, 32.05):
        b.capsule(b._uid("srv_fpipe"), (fpx, 39.6, 2.66), (fpx, 49.3, 2.66), 0.036, "fire_pipe_red")
    b.place_cc0("power_box_01", 19.80, 40.5, 1.45, yaw_deg=90.0, scale=0.95)
    b.place_cc0("korean_fire_extinguisher_01", 24.20, 39.55, 0.12, yaw_deg=0.0, scale=0.92)
    b.place_cc0("tool_cart", 20.55, 47.2, 0.12, yaw_deg=90.0, scale=0.82)
    b.place_cc0("classic_laptop", 20.55, 47.2, 0.94, yaw_deg=90.0, scale=0.48)
    b.place_cc0("retro_multimeter", 20.55, 47.55, 0.94, yaw_deg=70.0, scale=0.85)

    # IT NOC Operations Room: 6-PANEL VIDEO WALL + Illuminated World-Clock Strip + Dual-Tier 6-Monitor Console!
    b.wall_h("noc_s", 36.5, 32.5, 40.5, doors=[(35.4, 37.8)], glass=True, door_swing_dir=1.0)
    b.wall_v("noc_e", 40.5, 36.5, 49.78, doors=[(41.5, 43.7)], glass=True, door_swing_dir=-1.0)
    b.add_room_sign("sign_noc", 34.80, 36.41, 1.54, "-y", "sign_noc_mat")
    b.box("noc_console", 34.1, 44.95, 39.1, 46.05, 0.0, 0.76, "desk_frame", solid=True)
    b.box("noc_cons_top", 34.06, 44.92, 39.14, 46.08, 0.76, 0.80, "mullion_dark", solid=False)
    b.box("noc_cons_riser", 34.15, 45.65, 39.05, 46.05, 0.80, 0.90, "rack_black", solid=False)
    b.box("noc_cons_led", 34.12, 44.90, 39.08, 44.93, 0.71, 0.74, "led_cyan", solid=False)
    noc_desk_screens = ["noc_map_mat", "ide_code_mat", "noc_cloud3d_mat", "ide_cad_mat", "noc_alerts_mat", "noc_fleet_kpi_mat"]
    for k, mx in enumerate((34.95, 36.60, 38.25), 0):
        for s_i, (dx_m, yaw_m) in enumerate(((-0.34, 168.0), (0.34, 192.0))):
            scr = noc_desk_screens[k * 2 + s_i]
            b.place_mesh("custom_mon_stand", mx + dx_m, 45.82, 0.90, "metal_steel", yaw_deg=yaw_m)
            b.place_mesh("custom_mon_body", mx + dx_m, 45.82, 0.90, "mullion_dark", yaw_deg=yaw_m)
            b.place_mesh("custom_mon_screen", mx + dx_m, 45.82, 0.90, scr, yaw_deg=yaw_m)
        b.box(b._uid("noc_kbd"), mx - 0.22, 45.18, mx + 0.14, 45.32, 0.80, 0.818, "chair_charcoal", solid=False)
        b.cyl(b._uid("noc_mug"), mx + 0.28, 45.22, 0.80, 0.89, 0.036, "ceramic_white", solid=False)
        b.add_ergonomic_chair(f"noc_ch_{k+1}", mx, 44.38, facing_deg=0.0)
    b.place_cc0("plastic_thermos", 34.35, 45.24, 0.80, scale=0.78)
    b.place_cc0("clipboard", 38.75, 45.22, 0.80, yaw_deg=12.0, scale=0.90)
    # Illuminated 4-City Global Operations World-Clock Strip above the 3x2 NOC Video Wall!
    b.box("noc_clocks_fr", 34.4, 49.55, 38.8, 49.70, 2.58, 2.86, "mullion_dark", solid=False)
    b.box("noc_clocks_sc", 34.46, 49.53, 38.74, 49.55, 2.61, 2.83, "world_clocks_mat", solid=False)
    # 3x2 Bezel-Framed Operations Video Wall with 6 UNIQUE PANELS!
    noc_mats = [
        ["noc_map_mat", "noc_cloud3d_mat", "noc_cameras_mat"],
        ["noc_fleet_kpi_mat", "noc_alerts_mat", "noc_power_heat_mat"],
    ]
    b.box("noc_wall_frame", 33.6, 49.56, 39.6, 49.72, 0.95, 2.55, "mullion_dark", solid=False)
    for row in range(2):
        for col in range(3):
            sx0 = 33.72 + col * 1.94
            sz0 = 1.04 + (1 - row) * 0.74
            b.box(f"noc_tile_{col}_{row}", sx0, 49.54, sx0 + 1.86, 49.56, sz0, sz0 + 0.68, noc_mats[row][col], solid=False)

    # =========================================================================
    # 12. ZONE 9 (NE): HR, PRINT HUB & MAILROOM (FULL WORKFLOW DENSITY!)
    # =========================================================================
    b.wall_h("mail_s", 36.5, 44.0, 59.78, doors=[(49.6, 52.4)], glass=True, door_swing_dir=1.0)
    b.wall_v("mail_w", 44.0, 36.5, 49.78, doors=[(41.2, 43.6)], glass=True, door_swing_dir=1.0)
    b.add_room_sign("sign_mail", 49.00, 36.41, 1.54, "-y", "sign_mail_mat")

    # Central Oak Print-Finishing & Binding Island (2.7m North of mailroom_hub POI — zero empty void!)
    b.box("mail_fin_base", 48.45, 45.35, 51.55, 46.35, 0.0, 0.84, "desk_frame", solid=True)
    b.box("mail_fin_top", 48.38, 45.28, 51.62, 46.42, 0.84, 0.89, "oak_wood", solid=False)
    # Stacked crisp white A4 paper reams + paper guillotine + binders + stationery + architect lamp
    for rx_p in (48.72, 49.06, 49.40):
        b.box(b._uid("mail_paper"), rx_p - 0.13, 45.55, rx_p + 0.13, 45.88, 0.89, 1.06, "ceramic_white", solid=False)
    b.box("mail_trimmer_b", 49.85, 45.55, 50.35, 46.10, 0.89, 0.93, "mullion_dark", solid=False)
    b.box("mail_trimmer_a", 50.32, 45.55, 50.38, 46.12, 0.93, 0.98, "metal_chrome", solid=False)
    b.place_cc0("binder_notebook", 50.72, 45.82, 0.89, yaw_deg=15.0, scale=0.95)
    b.place_cc0("stationery_supplies", 51.20, 45.75, 0.89, yaw_deg=-22.0, scale=0.95)
    b.place_cc0("desk_lamp_arm_01", 48.62, 46.18, 0.89, yaw_deg=35.0, scale=0.60)
    b.add_ergonomic_chair("mail_fin_ch", 50.0, 44.78, facing_deg=0.0)

    # 3-Bin Architectural Paper/Plastic/General Recycling & Shredder Station along West Mailroom Glass Wall
    for idx_bin, (by_b, bmat) in enumerate(((44.3, "accent_navy"), (45.05, "safety_yellow"), (45.8, "mullion_dark")), 1):
        b.box(f"mail_bin_{idx_bin}", 44.32, by_b - 0.28, 44.92, by_b + 0.28, 0.0, 0.84, "metal_steel", solid=True)
        b.box(f"mail_bin_l_{idx_bin}", 44.32, by_b - 0.28, 44.94, by_b + 0.28, 0.84, 0.89, bmat, solid=False)
        b.box(f"mail_bin_s_{idx_bin}", 44.52, by_b - 0.14, 44.74, by_b + 0.14, 0.89, 0.90, "rack_black", solid=False)

    # Sorting table with real CC0 parcels, laptop, digital parcel scale, clipboard, stapler & crate!
    b.box("mail_sort_tbl", 54.0, 41.2, 56.6, 43.0, 0.0, 0.82, "oak_wood", solid=True)
    b.place_cc0("classic_laptop", 54.5, 41.7, 0.82, yaw_deg=15.0, scale=0.52)
    b.box("mail_scale_b", 54.35, 42.20, 54.82, 42.65, 0.82, 0.87, "metal_steel", solid=False)
    b.box("mail_scale_d", 54.38, 42.15, 54.78, 42.22, 0.87, 0.92, "mullion_dark", solid=False)
    b.place_cc0("cardboard_box_01", 55.5, 41.8, 0.82, yaw_deg=18.0, scale=0.88)
    b.place_cc0("plastic_crate_02", 56.05, 42.45, 0.82, yaw_deg=-14.0, scale=0.86)
    b.place_cc0("clipboard", 55.05, 42.55, 0.82, yaw_deg=-10.0, scale=0.92)
    b.place_cc0("vintage_stapler", 54.95, 41.55, 0.82, yaw_deg=25.0, scale=0.90)
    # Wall-mounted 4x6 Walnut Employee Mail Cubby Pigeonholes + Industrial Hand-Truck Dolly + Extinguisher!
    b.box("mail_cubby_fr", 59.56, 44.75, 59.75, 47.25, 1.10, 2.28, "walnut_wood", solid=False)
    b.box("mail_cubby_bd", 59.54, 44.82, 59.57, 47.18, 1.15, 2.22, "mail_cubbies_mat", solid=False)
    b.place_cc0("hand_truck", 50.2, 48.95, 0.0, yaw_deg=170.0, scale=0.90)
    b.place_cc0("korean_fire_extinguisher_01", 49.0, 49.25, 0.0, yaw_deg=180.0, scale=0.92)
    # East Parcel Cubby Bench for outgoing courier pickups
    b.box("mail_ecubby", 58.35, 44.6, 59.55, 47.4, 0.0, 0.86, "walnut_wood", solid=True)
    b.place_cc0("cardboard_box_01", 58.95, 45.3, 0.86, yaw_deg=10.0, scale=0.86)
    b.place_cc0("cardboard_box_01", 58.95, 46.5, 0.86, yaw_deg=-14.0, scale=0.82)
    # 2 Sculpted Multifunction Floor Copiers (.obj)
    b.box("mail_copier", 45.2, 48.3, 48.2, 49.6, 0.0, 1.15, "metal_steel", solid=True, group=4)
    for cx_c in (46.0, 47.4):
        b.place_mesh("custom_copier_body", cx_c, 48.95, 0.0, "ceramic_white", yaw_deg=0.0)
        b.place_mesh("custom_copier_dark", cx_c, 48.95, 0.0, "mullion_dark", yaw_deg=0.0)
    # Real CC0 Steel Parcel Shelving x3 loaded with realistic CC0 Cardboard Delivery Boxes!
    b.box("mail_shelving", 51.0, 48.8, 58.6, 49.65, 0.0, 2.05, "walnut_wood", solid=True, group=4)
    for sx_sh in (52.0, 54.5, 57.0):
        b.place_cc0("steel_frame_shelves_01", sx_sh, 49.25, 0.0, yaw_deg=0.0, scale=(0.14, 0.11, 0.105))
        for sh_z in (0.14, 0.68, 1.24):
            b.place_cc0("cardboard_box_01", sx_sh - 0.38, 49.22, sh_z, yaw_deg=b.rng.uniform(-16, 16), scale=0.84)
            b.place_cc0("cardboard_box_01", sx_sh + 0.32, 49.22, sh_z, yaw_deg=b.rng.uniform(-16, 16), scale=0.76)
    # Extra parcel cart + Mid-Right Express Sorting Rack & Turnover Crates + Consultation Huddle Corner (zero bare void!)
    b.place_cc0("tool_cart", 55.6, 38.6, 0.0, yaw_deg=82.0, scale=0.86)
    b.place_cc0("cardboard_box_01", 55.6, 38.6, 0.84, yaw_deg=12.0, scale=0.80)
    b.place_cc0("industrial_storage_cart", 54.4, 45.6, 0.0, yaw_deg=12.0, scale=0.76)
    b.place_cc0("plastic_crate_02", 54.15, 45.6, 0.72, yaw_deg=5.0, scale=0.86)
    b.place_cc0("plastic_crate_02", 54.72, 45.6, 0.72, yaw_deg=-8.0, scale=0.86)
    b.place_cc0("cardboard_box_01", 54.42, 45.6, 1.15, yaw_deg=14.0, scale=0.78)
    b.place_cc0("round_wooden_table_01", 46.8, 39.2, 0.0, scale=(0.82, 0.82, 0.75))
    b.place_cc0("dining_chair_02", 46.05, 39.2, 0.0, yaw_deg=85.0, scale=0.96)
    b.place_cc0("dining_chair_02", 47.55, 39.2, 0.0, yaw_deg=-80.0, scale=0.96)
    b.place_mesh("custom_wall_clock_rim", 50.0, 49.628, 2.08, "metal_steel")
    b.place_mesh("custom_wall_clock_face", 50.0, 49.628, 2.08, "clock_dial_mat")
    b.record_target("noc_wall_clock_face", "wall_clock", "挂钟", 50.0, 49.63, 2.08, support="wall", difficulty="medium")
    b.add_potted_tree("mail_plant", 58.5, 37.8, 0.36, variant=1)
    b.add_potted_tree("mail_plant2", 45.2, 47.2, 0.34, variant=2)

    # =========================================================================
    # 13. FULL SUSPENDED ARCHITECTURAL CEILING SYSTEM (ceil_* — ON IN EYE-LEVEL!)
    # =========================================================================
    # Suspended acoustic tile ceiling slab (z=2.98..3.04m) hidden on overhead doll-house cutaways
    b.box("ceil_slab_main", 0.22, 0.22, FLOOR_W - 0.22, FLOOR_H - 0.22, 2.98, 3.04, "ceiling_acoustic_mat", solid=False)
    # Signature Walnut Acoustic Ceiling Slat Clouds over Reception, Horizon Boardroom & Café Island!
    for sx_sl in [7.0 + i * 0.36 for i in range(14)]:
        b.box(b._uid("ceil_cloud_rec"), sx_sl - 0.04, 3.8, sx_sl + 0.04, 7.2, 2.86, 2.95, "walnut_wood", solid=False)
    for sx_sl in [22.6 + i * 0.38 for i in range(16)]:
        b.box(b._uid("ceil_cloud_hor"), sx_sl - 0.04, 4.7, sx_sl + 0.04, 7.9, 2.86, 2.95, "walnut_wood", solid=False)
    for sy_sl in [22.6 + i * 0.38 for i in range(13)]:
        b.box(b._uid("ceil_cloud_caf"), 2.8, sy_sl - 0.04, 5.2, sy_sl + 0.04, 2.86, 2.95, "walnut_wood", solid=False)
    # Recessed Architectural Linear LED Light Bars along South/North Boulevards & West/East Avenues
    for by_l in (15.5, 34.5):
        for lx_l in range(3, 58, 4):
            b.box(b._uid("ceil_led_tr"), lx_l - 1.25, by_l - 0.14, lx_l + 1.25, by_l + 0.14, 2.95, 2.98, "mullion_dark", solid=False)
            b.box(b._uid("ceil_led_gl"), lx_l - 1.18, by_l - 0.09, lx_l + 1.18, by_l + 0.09, 2.942, 2.955, "led_daylight", solid=False)
    for bx_l in (17.75, 42.25):
        for ly_l in range(3, 48, 4):
            b.box(b._uid("ceil_led_tr"), bx_l - 0.14, ly_l - 1.15, bx_l + 0.14, ly_l + 1.15, 2.95, 2.98, "mullion_dark", solid=False)
            b.box(b._uid("ceil_led_gl"), bx_l - 0.09, ly_l - 1.08, bx_l + 0.09, ly_l + 1.08, 2.942, 2.955, "led_daylight", solid=False)
    # Bullpen Suspended Linear Architectural LED Bars anchored cleanly to ceiling slab (z=2.66..2.98)
    for py_bp in (21.2, 25.0, 28.8):
        for px_bp in (23.0, 30.0, 37.0):
            b.box(b._uid("ceil_bp_bar"), px_bp - 1.55, py_bp - 0.06, px_bp + 1.55, py_bp + 0.06, 2.66, 2.71, "mullion_dark", solid=False)
            b.box(b._uid("ceil_bp_led"), px_bp - 1.48, py_bp - 0.04, px_bp + 1.48, py_bp + 0.04, 2.648, 2.662, "led_daylight", solid=False)
            for rx_off in (-1.20, 1.20):
                b.cyl(b._uid("ceil_bp_rod"), px_bp + rx_off, py_bp, 2.71, 2.98, 0.008, "metal_steel", solid=False)
    # Recessed Room Troffers (Lobby, Cafe, Showroom, Studio, Exec Wing, Server Room, NOC, Mailroom)
    room_troffers = [
        (4.5, 9.8, 1.6, 0.32), (12.2, 9.2, 1.8, 0.32), (25.5, 10.6, 2.2, 0.28),
        (36.0, 3.6, 1.8, 0.32), (36.0, 9.6, 1.8, 0.32),
        (49.4, 7.3, 2.4, 0.36), (55.5, 4.5, 1.8, 0.32),
        (8.8, 20.6, 1.8, 0.32), (8.8, 25.0, 2.0, 0.32), (8.8, 29.4, 1.8, 0.32),
        (49.8, 23.4, 2.0, 0.32), (55.2, 28.2, 2.0, 0.32), (55.2, 21.6, 1.8, 0.32),
        (4.3, 45.4, 1.8, 0.32), (4.0, 39.8, 1.6, 0.32), (12.2, 45.4, 1.8, 0.32),
        (36.6, 44.0, 2.2, 0.30), (50.0, 45.8, 2.0, 0.32), (54.8, 42.0, 2.0, 0.32),
    ]
    for tx_t, ty_t, tw_t, th_t in room_troffers:
        b.box(b._uid("ceil_trf_f"), tx_t - 0.5 * tw_t, ty_t - 0.5 * th_t, tx_t + 0.5 * tw_t, ty_t + 0.5 * th_t, 2.95, 2.98, "mullion_dark", solid=False)
        b.box(b._uid("ceil_trf_l"), tx_t - 0.5 * tw_t + 0.05, ty_t - 0.5 * th_t + 0.04, tx_t + 0.5 * tw_t - 0.05, ty_t + 0.5 * th_t - 0.04, 2.942, 2.955, "led_daylight", solid=False)
    # Building MEP Ceiling Realism: HVAC Linear Air-Conditioning Slot Diffusers, Fire Sprinklers, Wi-Fi 6E APs & EXIT Signs!
    for by_h in (14.4, 16.6, 33.4, 35.6):
        for lx_h in range(5, 56, 6):
            b.box(b._uid("ceil_hvac"), lx_h - 0.90, by_h - 0.045, lx_h + 0.90, by_h + 0.045, 2.955, 2.98, "rack_black", solid=False)
    for sx_sp in range(5, 56, 7):
        for sy_sp in (6, 15, 25, 35, 44):
            b.cyl(b._uid("ceil_sprk"), float(sx_sp), float(sy_sp), 2.94, 2.98, 0.028, "metal_chrome", solid=False)
    for wx_ap, wy_ap in ((11.0, 15.5), (30.0, 15.5), (49.0, 15.5), (30.0, 34.5)):
        b.cyl(b._uid("ceil_wifi_b"), wx_ap, wy_ap, 2.935, 2.98, 0.11, "ceramic_white", solid=False)
        b.cyl(b._uid("ceil_wifi_l"), wx_ap, wy_ap, 2.930, 2.938, 0.045, "led_cyan", solid=False)
    # Illuminated Emerald Commercial Building EXIT Hanging Signs (double-sided -> readable left-to-right from BOTH sides!)
    for ex_x, ex_y in ((17.75, 15.5), (23.2, 15.5), (42.25, 15.5), (17.75, 34.5), (42.25, 34.5)):
        b.box(b._uid("ceil_exit_f"), ex_x - 0.020, ex_y - 0.28, ex_x + 0.020, ex_y + 0.28, 2.50, 2.70, "mullion_dark", solid=False)
        b.box(b._uid("ceil_exit_p1"), ex_x + 0.020, ex_y - 0.26, ex_x + 0.028, ex_y + 0.26, 2.515, 2.685, "exit_sign_mat", solid=False)
        b.box(b._uid("ceil_exit_p2"), ex_x - 0.028, ex_y - 0.26, ex_x - 0.020, ex_y + 0.26, 2.515, 2.685, "exit_sign_flip_mat", solid=False)
        b.cyl(b._uid("ceil_exit_r1"), ex_x, ex_y - 0.19, 2.70, 2.98, 0.008, "metal_steel", solid=False)
        b.cyl(b._uid("ceil_exit_r2"), ex_x, ex_y + 0.19, 2.70, 2.98, 0.008, "metal_steel", solid=False)
    # Recessed Warm Architectural Downlight Canisters along Lobby, Boardroom & Café perimeter coves
    for dlx, dly in (
        (2.4, 5.2), (2.4, 7.9), (5.5, 4.2), (13.2, 4.2),
        (21.2, 3.0), (29.8, 3.0), (21.2, 10.5), (29.8, 10.5),
        (2.2, 22.0), (2.2, 25.0), (2.2, 28.0), (13.5, 25.0),
    ):
        b.cyl(b._uid("ceil_can_r"), dlx, dly, 2.955, 2.98, 0.085, "mullion_dark", solid=False)
        b.cyl(b._uid("ceil_can_l"), dlx, dly, 2.948, 2.96, 0.062, "led_warm_bright", solid=False)

    # Single-source MEP fixtures in XML (AC square diffusers, smoke detectors, wall switches & rack_e1 LEDs)
    for i, (dx, dy) in enumerate((
        (6.4, 9.2), (12.2, 9.2), (9.0, 23.0), (14.2, 23.0),
        (24.0, 25.0), (31.0, 25.0), (26.0, 41.0), (26.0, 46.0),
        (50.0, 7.6), (55.0, 10.5),
    )):
        b.box(f"ceil_diff_fr_{i}", dx - 0.29, dy - 0.29, dx + 0.29, dy + 0.29, 2.968, 2.982, "ceramic_white", solid=False)
        b.box(f"ceil_diff_sl_{i}", dx - 0.23, dy - 0.23, dx + 0.23, dy + 0.23, 2.964, 2.972, "rack_black", solid=False)
        b.box(f"ceil_diff_cr_{i}", dx - 0.14, dy - 0.14, dx + 0.14, dy + 0.14, 2.961, 2.968, "ceramic_white", solid=False)
        b.cyl(f"ceil_smoke_{i}", dx + 1.1, dy - 0.8, 2.950, 2.982, 0.068, "ceramic_white", solid=False)

    b.box("sw_srv_1805", 24.035, 36.41, 24.125, 36.43, 1.172, 1.308, "ceramic_white", solid=False)
    b.box("sw_lobby_w", 0.22, 10.605, 0.24, 10.695, 1.172, 1.308, "ceramic_white", solid=False)
    b.box("out_lobby_w", 0.22, 10.588, 0.24, 10.712, 0.298, 0.382, "ceramic_white", solid=False)
    for lx in (28.36, 28.58, 29.82, 30.04):
        b.box(f"rack_e1_trim_{lx:.2f}", lx - 0.018, 40.189, lx + 0.018, 40.201, 0.21, 2.17, "metal_steel", solid=False)
    for i, (lx, lz, lm) in enumerate((
        (28.44, 1.88, "led_status_green"), (28.49, 1.88, "led_status_green"),
        (28.44, 1.82, "led_status_amber"), (28.49, 1.82, "led_status_green"),
    )):
        b.box(f"rack_e1_led_{i}", lx - 0.012, 40.182, lx + 0.012, 40.194, lz - 0.009, lz + 0.009, lm, solid=False)

    # =========================================================================
    # 14. SEARCHABLE EXPLORATION & OBJECT-SEARCH TARGETS (REAL XML + METADATA!)
    # =========================================================================
    # First-aid kits (red + white cross)
    for idx, (fx, fy, fz, fyaw) in enumerate((
        (1.22, 29.15, 1.00, 90.0),
        (59.56, 20.85, 1.48, 90.0),
        (54.25, 42.82, 0.82, 180.0),
    ), 1):
        b.place_mesh("custom_first_aid_body", fx, fy, fz, "med_red", yaw_deg=fyaw)
        b.place_mesh("custom_first_aid_cross", fx, fy, fz, "reflective_white", yaw_deg=fyaw)
        b.record_target(f"first_aid_{idx}", "first_aid_kit", "急救箱", fx, fy, fz)

    # Safety traffic cones (orange + white reflective bands, solid floor obstacles!)
    for idx, (cx, cy, cz) in enumerate((
        (14.55, 21.55, 0.0),
        (15.40, 21.25, 0.0),
        (22.65, 35.65, 0.0),
        (47.55, 21.85, 0.0),
    ), 1):
        b.box(f"cone_col_{idx}", cx - 0.16, cy - 0.16, cx + 0.16, cy + 0.16, cz, cz + 0.56, "safety_orange", solid=True, group=4)
        b.place_mesh("custom_traffic_cone_body", cx, cy, cz, "safety_orange")
        b.place_mesh("custom_traffic_cone_stripe", cx, cy, cz, "reflective_white")
        b.record_target(f"traffic_cone_{idx}", "traffic_cone", "安全锥桶", cx, cy, cz, support="floor", difficulty="easy")

    # Yellow safety hard hats
    for idx, (hx, hy, hz, hyaw) in enumerate((
        (59.15, 6.40, 0.86, 35.0),
        (50.90, 23.05, 0.90, -40.0),
    ), 1):
        b.place_mesh("custom_hard_hat_shell", hx, hy, hz, "hard_hat_yellow", yaw_deg=hyaw)
        b.record_target(f"hard_hat_{idx}", "hard_hat", "安全帽", hx, hy, hz, support="tabletop", difficulty="medium")

    # Commuter backpacks tucked beside lounge chairs & desks (classic lost-and-found ObjectNav!)
    for idx, (bx, by, bz, byaw, bmat) in enumerate((
        (6.02, 9.72, 0.0, -35.0, "accent_navy"),
        (11.15, 20.05, 0.0, 25.0, "rack_black"),
        (29.02, 31.35, 0.0, -15.0, "accent_teal"),
        (10.75, 38.75, 0.0, 55.0, "leather_brown_mat"),
    ), 1):
        b.box(f"backpack_col_{idx}", bx - 0.14, by - 0.16, bx + 0.14, by + 0.16, bz, bz + 0.44, bmat, solid=True, group=4)
        b.place_mesh("custom_backpack_body", bx, by, bz, bmat, yaw_deg=byaw)
        b.place_mesh("custom_backpack_trim", bx, by, bz, "mullion_dark", yaw_deg=byaw)
        b.record_target(f"backpack_{idx}", "backpack", "双肩包", bx, by, bz, support="floor", difficulty="medium")

    # Industrial cable reels (orange spool + steel frame)
    for idx, (rx, ry, rz, ryaw) in enumerate((
        (20.65, 40.65, 0.12, 22.0),
        (57.75, 23.15, 0.0, -68.0),
    ), 1):
        b.box(f"cable_reel_col_{idx}", rx - 0.16, ry - 0.18, rx + 0.16, ry + 0.18, rz, rz + 0.40, "safety_orange", solid=True, group=4)
        b.place_mesh("custom_cable_reel_drum", rx, ry, rz, "safety_orange", yaw_deg=ryaw)
        b.place_mesh("custom_cable_reel_frame", rx, ry, rz, "mullion_dark", yaw_deg=ryaw)
        b.record_target(f"cable_reel_{idx}", "cable_reel", "绕线盘", rx, ry, rz, support="floor", difficulty="easy")

    # Cylindrical matte-charcoal office waste bins (solid, tucked against furniture edges)
    for idx, (wx, wy, wz) in enumerate((
        (7.02, 4.78, 0.0),
        (1.85, 20.15, 0.0),
        (20.90, 21.20, 0.0),
        (39.10, 28.80, 0.0),
        (20.60, 12.60, 0.0),
        (57.75, 28.10, 0.0),
    ), 1):
        b.cyl(f"waste_bin_{idx}", wx, wy, wz, wz + 0.34, 0.145, "chair_charcoal", solid=True)
        b.cyl(f"waste_bin_rim_{idx}", wx, wy, wz + 0.33, wz + 0.355, 0.152, "metal_steel", solid=False)
        b.record_target(f"waste_bin_{idx}", "waste_bin", "垃圾桶", wx, wy, wz, support="floor", difficulty="medium")

    # Extra inspection fire extinguishers & forgotten tabletop lost-and-found items
    b.place_cc0("korean_fire_extinguisher_01", 15.35, 12.65, 0.0, yaw_deg=180.0, scale=0.92)
    b.place_cc0("korean_fire_extinguisher_01", 1.25, 18.05, 0.0, yaw_deg=90.0, scale=0.92)
    b.place_cc0("plastic_thermos", 24.75, 6.15, 0.76, yaw_deg=15.0, scale=0.80)
    b.place_cc0("clipboard", 25.95, 6.35, 0.76, yaw_deg=-24.0, scale=0.92)

    # Additional exploration props across rooms & occluded nooks (floor items get tight solid proxies)
    for idx, (fx, fy, fz, fyaw, sup, diff) in enumerate((
        (7.55, 4.55, 1.12, 180.0, "tabletop", "hard"),
        (31.38, 12.15, 1.38, 180.0, "shelf_or_wall", "hard"),
        (29.31, 31.40, 1.38, 90.0, "shelf_or_wall", "hard"),
        (24.10, 38.45, 0.85, 0.0, "tabletop", "medium"),
        (32.62, 42.00, 1.38, 90.0, "shelf_or_wall", "hard"),
    ), 4):
        b.place_mesh("custom_first_aid_body", fx, fy, fz, "med_red", yaw_deg=fyaw)
        b.place_mesh("custom_first_aid_cross", fx, fy, fz, "reflective_white", yaw_deg=fyaw)
        b.record_target(f"first_aid_{idx}", "first_aid_kit", "急救箱", fx, fy, fz, support=sup, difficulty=diff)

    for idx, (bx, by, bz, byaw, bmat, sup, diff) in enumerate((
        (2.88, 11.48, 0.0, 40.0, "accent_teal", "floor", "hard"),
        (23.35, 5.55, 0.0, 15.0, "accent_navy", "floor", "hard"),
        (34.85, 9.15, 0.0, 30.0, "rack_black", "floor", "hard"),
        (47.85, 10.95, 0.44, -15.0, "accent_teal", "tabletop", "medium"),
        (5.05, 18.55, 0.0, 35.0, "accent_navy", "floor", "medium"),
        (22.15, 24.55, 0.0, -20.0, "leather_brown_mat", "floor", "hard"),
        (33.82, 45.50, 0.0, 10.0, "accent_navy", "floor", "hard"),
        (44.62, 43.80, 0.0, 20.0, "rack_black", "floor", "hard"),
    ), 5):
        if sup == "floor":
            b.box(f"backpack_col_{idx}", bx - 0.14, by - 0.16, bx + 0.14, by + 0.16, bz, bz + 0.44, bmat, solid=True, group=4)
        b.place_mesh("custom_backpack_body", bx, by, bz, bmat, yaw_deg=byaw)
        b.place_mesh("custom_backpack_trim", bx, by, bz, "mullion_dark", yaw_deg=byaw)
        b.record_target(f"backpack_{idx}", "backpack", "双肩包", bx, by, bz, support=sup, difficulty=diff)

    for idx, (hx, hy, hz, hyaw) in enumerate((
        (54.25, 28.45, 0.90, -20.0),
        (29.10, 38.45, 0.85, -30.0),
        (20.55, 46.88, 0.94, 20.0),
    ), 3):
        b.place_mesh("custom_hard_hat_shell", hx, hy, hz, "hard_hat_yellow", yaw_deg=hyaw)
        b.record_target(f"hard_hat_{idx}", "hard_hat", "安全帽", hx, hy, hz, support="tabletop", difficulty="medium")

    for idx, (cx, cy, cz) in enumerate((
        (55.82, 3.52, 0.0),
        (57.18, 3.52, 0.0),
        (48.55, 49.15, 0.0),
    ), 5):
        b.box(f"cone_col_{idx}", cx - 0.16, cy - 0.16, cx + 0.16, cy + 0.16, cz, cz + 0.56, "safety_orange", solid=True, group=4)
        b.place_mesh("custom_traffic_cone_body", cx, cy, cz, "safety_orange")
        b.place_mesh("custom_traffic_cone_stripe", cx, cy, cz, "reflective_white")
        b.record_target(f"traffic_cone_{idx}", "traffic_cone", "安全锥桶", cx, cy, cz, support="floor", difficulty="medium")

    for idx, (rx, ry, rz, ryaw) in enumerate((
        (57.65, 4.85, 0.0, 20.0),
        (58.35, 30.65, 0.0, 45.0),
    ), 3):
        b.box(f"cable_reel_col_{idx}", rx - 0.16, ry - 0.18, rx + 0.16, ry + 0.18, rz, rz + 0.40, "safety_orange", solid=True, group=4)
        b.place_mesh("custom_cable_reel_drum", rx, ry, rz, "safety_orange", yaw_deg=ryaw)
        b.place_mesh("custom_cable_reel_frame", rx, ry, rz, "mullion_dark", yaw_deg=ryaw)
        b.record_target(f"cable_reel_{idx}", "cable_reel", "绕线盘", rx, ry, rz, support="floor", difficulty="hard")

    for idx, (wx, wy, wz) in enumerate((
        (36.75, 3.10, 0.0),
        (13.65, 44.95, 0.0),
        (39.32, 45.50, 0.0),
    ), 7):
        b.cyl(f"waste_bin_{idx}", wx, wy, wz, wz + 0.34, 0.145, "chair_charcoal", solid=True)
        b.cyl(f"waste_bin_rim_{idx}", wx, wy, wz + 0.33, wz + 0.355, 0.152, "metal_steel", solid=False)
        b.record_target(f"waste_bin_{idx}", "waste_bin", "垃圾桶", wx, wy, wz, support="floor", difficulty="hard")

    for model_id, px, py, pz, pyaw, pscale in (
        ("plastic_thermos", 5.28, 9.65, 0.42, 12.0, 0.80),
        ("binder_notebook", 4.72, 10.02, 0.42, -8.0, 0.85),
        ("vintage_stapler", 9.55, 4.60, 1.12, 180.0, 0.88),
        ("binder_notebook", 23.95, 6.48, 0.76, 10.0, 0.92),
        ("stationery_supplies", 26.55, 5.95, 0.76, 15.0, 0.90),
        ("korean_fire_extinguisher_01", 30.85, 12.85, 0.0, 180.0, 0.92),
        ("plastic_thermos", 34.15, 3.72, 0.76, -15.0, 0.80),
        ("binder_notebook", 35.85, 3.20, 0.76, 18.0, 0.90),
        ("tea_set_01", 36.55, 3.78, 0.76, 30.0, 0.44),
        ("plastic_thermos", 34.72, 9.82, 0.76, 20.0, 0.80),
        ("clipboard", 36.38, 9.25, 0.76, -14.0, 0.90),
        ("vintage_electric_kettle", 37.18, 9.80, 0.76, 160.0, 0.80),
        ("clipboard", 51.25, 5.72, 1.02, 95.0, 0.88),
        ("plastic_thermos", 48.75, 10.95, 0.44, -20.0, 0.80),
        ("retro_multimeter", 59.18, 6.12, 0.86, -85.0, 0.90),
        ("korean_fire_extinguisher_01", 59.25, 8.85, 0.0, -90.0, 0.92),
        ("plastic_thermos", 1.12, 26.35, 1.00, 35.0, 0.80),
        ("vintage_electric_kettle", 1.08, 24.10, 1.00, 80.0, 0.82),
        ("plastic_thermos", 3.75, 24.30, 1.02, 15.0, 0.80),
        ("tea_set_01", 4.08, 25.22, 1.02, 40.0, 0.48),
        ("vintage_electric_kettle", 3.78, 25.85, 1.02, 110.0, 0.82),
        ("tea_set_01", 3.65, 19.65, 0.36, 22.0, 0.44),
        ("binder_notebook", 3.35, 19.62, 0.36, 10.0, 0.82),
        ("plastic_thermos", 33.85, 24.72, 1.03, -25.0, 0.80),
        ("tea_set_01", 34.50, 25.25, 1.03, 18.0, 0.44),
        ("classic_laptop", 22.45, 24.72, 0.76, 180.0, 0.50),
        ("plastic_thermos", 23.45, 24.68, 0.76, 15.0, 0.80),
        ("binder_notebook", 22.55, 25.28, 0.76, -12.0, 0.90),
        ("clipboard", 23.55, 25.28, 0.76, 10.0, 0.90),
        ("retro_multimeter", 55.25, 28.05, 0.90, 150.0, 0.90),
        ("screwdrivers_02", 56.15, 27.88, 0.90, 25.0, 0.95),
        ("plastic_thermos", 54.18, 27.95, 0.90, 10.0, 0.80),
        ("metal_toolbox", 56.60, 31.42, 0.90, 180.0, 0.90),
        ("clipboard", 55.05, 31.12, 0.90, -15.0, 0.90),
        ("classic_laptop", 45.75, 31.10, 0.76, 20.0, 0.50),
        ("plastic_thermos", 47.75, 30.92, 0.76, -20.0, 0.80),
        ("plastic_crate_02", 54.65, 18.55, 0.05, 8.0, 0.86),
        ("cardboard_box_01", 56.55, 18.55, 0.05, -10.0, 0.74),
        ("classic_laptop", 3.55, 45.55, 0.76, 15.0, 0.50),
        ("plastic_thermos", 4.82, 45.60, 0.76, -20.0, 0.80),
        ("clipboard", 3.35, 45.32, 0.76, 12.0, 0.90),
        ("classic_laptop", 11.05, 45.22, 0.76, 15.0, 0.50),
        ("book_encyclopedia_set_01", 12.20, 45.45, 0.76, 0.0, 0.82),
        ("binder_notebook", 13.35, 45.25, 0.76, -15.0, 0.90),
        ("plastic_thermos", 12.35, 45.05, 0.76, 25.0, 0.80),
        ("tea_set_01", 11.20, 45.72, 0.76, 40.0, 0.46),
        ("vintage_electric_kettle", 13.30, 45.72, 0.76, 165.0, 0.80),
        ("clipboard", 23.55, 38.45, 0.85, 15.0, 0.90),
        ("metal_toolbox", 28.05, 38.45, 0.85, 15.0, 0.90),
        ("retro_multimeter", 28.60, 38.40, 0.85, -35.0, 0.90),
        ("classic_laptop", 35.80, 45.22, 0.80, 180.0, 0.50),
        ("binder_notebook", 37.45, 45.22, 0.80, 15.0, 0.90),
        ("vintage_electric_kettle", 34.25, 45.72, 0.80, 90.0, 0.80),
        ("stationery_supplies", 36.60, 45.05, 0.80, 5.0, 0.88),
        ("korean_fire_extinguisher_01", 32.95, 37.15, 0.0, 90.0, 0.92),
        ("plastic_thermos", 49.65, 46.15, 0.89, 25.0, 0.80),
    ):
        b.place_cc0(model_id, px, py, pz, yaw_deg=pyaw, scale=pscale)

    # =========================================================================
    # NAMED POIS & CLEARANCE VERIFICATION (unchanged exact 13 POIs >= 0.70 m!)
    # =========================================================================
    pois: dict[str, dict[str, Any]] = {
        "lobby_home": {"label": "大堂充电位", "zone": "Grand Reception", "xyz": [4.0, 4.5, 0.0]},
        "reception_plaza": {"label": "前台广场", "zone": "Grand Reception", "xyz": [12.2, 8.8, 0.0]},
        "horizon_boardroom": {"label": "天际会议室", "zone": "Horizon Boardroom", "xyz": [25.5, 10.4, 0.0]},
        "nova_meeting": {"label": "新星会议室", "zone": "Nova Meeting Room", "xyz": [36.0, 11.8, 0.0]},
        "showroom_dock": {"label": "展厅快充区", "zone": "Robotics Showroom", "xyz": [53.2, 8.2, 0.0]},
        "cafe_pantry": {"label": "咖啡茶水间", "zone": "Cafe Pantry", "xyz": [9.4, 24.8, 0.0]},
        "eng_bullpen": {"label": "研发办公区", "zone": "Engineering Bullpen", "xyz": [30.0, 25.0, 0.0]},
        "design_studio": {"label": "硬件设计坊", "zone": "Design Studio", "xyz": [53.2, 25.2, 0.0]},
        "exec_library": {"label": "静思阅览室", "zone": "Executive Wing", "xyz": [12.3, 41.6, 0.0]},
        "server_approach": {"label": "机房坡道口", "zone": "North Boulevard", "xyz": [26.0, 34.8, 0.0]},
        "server_aisle": {"label": "机房巡检道", "zone": "Server Room (+0.12m)", "xyz": [26.0, 44.2, 0.12]},
        "noc_ops": {"label": "运维指挥室", "zone": "IT NOC", "xyz": [36.6, 41.8, 0.0]},
        "mailroom_hub": {"label": "文印收发室", "zone": "HR & Mailroom", "xyz": [50.8, 42.6, 0.0]},
    }

    for pid, info in pois.items():
        px, py, pz = info["xyz"]
        for name, x0, y0, x1, y1, z0, z1 in b.solid_boxes:
            if z1 <= pz + 0.05:
                continue
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            dist = math.hypot(dx, dy)
            if dist < 0.70:
                raise RuntimeError(
                    f"POI '{pid}' at ({px}, {py}, {pz}) is too close ({dist:.2f}m) to solid '{name}'"
                )

    def _pbr_mat(
        mname: str,
        pbr_id: str,
        *,
        repeat: str,
        rgba: str = "1 1 1 1",
        roughness: float = 0.65,
        metallic: float = 0.0,
        reflectance: float = 0.0,
    ) -> str:
        p = b.cc0_pbr.get(pbr_id, {})
        layers = []
        for role in ("rgb", "normal", "orm"):
            if role in p:
                layers.append(f'<layer texture="pbr_{pbr_id}_{role}" role="{role}"/>')
        refl = f' reflectance="{reflectance:.2f}"' if reflectance > 0.0 else ""
        return (
            f'    <material name="{mname}" texrepeat="{repeat}" texuniform="true"'
            f' rgba="{rgba}" roughness="{roughness:.2f}" metallic="{metallic:.2f}"{refl}>'
            + "".join(layers)
            + "</material>"
        )

    pbr_tex_lines: list[str] = []
    for pbr_id, pdata in sorted(b.cc0_pbr.items()):
        for role in ("rgb", "normal", "orm"):
            if role in pdata:
                pbr_tex_lines.append(
                    f'    <texture name="pbr_{pbr_id}_{role}" type="2d" file="assets/{pdata[role]}"/>'
                )

    xml_lines = [
        "<!--",
        "  LingTu 60m x 50m (3,000 m2) Photorealistic Grade-A Full-Floor Corporate Office Scene.",
        "  Uses CC0 Poly Haven 3D meshes & PBR textures (https://polyhaven.com) + smooth custom meshes.",
        "  Auto-generated by generate_office_floor_3000m2.py.",
        "-->",
        '<mujoco model="lingtu_office_floor_3000m2">',
        '  <compiler angle="radian" autolimits="true" meshdir="../assets" texturedir=".."/>',
        '  <option gravity="0 0 -9.81" timestep="0.005" integrator="Euler"',
        '          solver="Newton" iterations="100"/>',
        '  <size memory="256M"/>',
        "",
        "  <visual>",
        '    <headlight diffuse="0.17 0.17 0.18" ambient="0.23 0.24 0.26" specular="0.04 0.04 0.05"/>',
        '    <rgba haze="0.72 0.76 0.80 1"/>',
        '    <global azimuth="-45" elevation="-32" fovy="46"/>',
        '    <quality shadowsize="8192" offsamples="4"/>',
        '    <map shadowclip="0.45" shadowscale="0.48" znear="0.002" zfar="5.0"/>',
        "  </visual>",
        "",
        "  <asset>",
        # Soft sunlit urban architectural overcast skybox
        '    <texture name="office_sky" type="skybox" builtin="gradient" rgb1="0.76 0.80 0.86" rgb2="0.54 0.58 0.64" width="512" height="512"/>',
        # Custom smooth-curved corporate tech .obj meshes
        '    <mesh name="custom_ergo_chrome" file="custom_meshes/ergo_chair_chrome.obj" inertia="shell"/>',
        '    <mesh name="custom_ergo_frame" file="custom_meshes/ergo_chair_frame.obj" inertia="shell"/>',
        '    <mesh name="custom_ergo_mesh" file="custom_meshes/ergo_chair_mesh.obj" inertia="shell"/>',
        '    <mesh name="custom_mon_stand" file="custom_meshes/curved_mon_stand.obj" inertia="shell"/>',
        '    <mesh name="custom_mon_body" file="custom_meshes/curved_mon_body.obj" inertia="shell"/>',
        '    <mesh name="custom_mon_screen" file="custom_meshes/curved_mon_screen.obj" inertia="shell"/>',
        '    <mesh name="custom_espresso_body" file="custom_meshes/espresso_body.obj" inertia="shell"/>',
        '    <mesh name="custom_espresso_chrome" file="custom_meshes/espresso_chrome.obj" inertia="shell"/>',
        '    <mesh name="custom_boat_top_lg" file="custom_meshes/boat_table_top.obj" inertia="shell" scale="5.4 1.8 1.0"/>',
        '    <mesh name="custom_boat_legs_lg" file="custom_meshes/boat_table_legs.obj" inertia="shell" scale="5.4 1.8 1.0"/>',
        '    <mesh name="custom_boat_top_md" file="custom_meshes/boat_table_top.obj" inertia="shell" scale="3.2 1.3 1.0"/>',
        '    <mesh name="custom_boat_legs_md" file="custom_meshes/boat_table_legs.obj" inertia="shell" scale="3.2 1.3 1.0"/>',
        '    <mesh name="custom_copier_body" file="custom_meshes/copier_body.obj" inertia="shell"/>',
        '    <mesh name="custom_copier_dark" file="custom_meshes/copier_dark.obj" inertia="shell"/>',
        '    <mesh name="custom_exhibit_chassis" file="custom_meshes/exhibit_chassis.obj" inertia="shell"/>',
        '    <mesh name="custom_exhibit_accent" file="custom_meshes/exhibit_accent.obj" inertia="shell"/>',
        '    <mesh name="custom_rack_shell" file="custom_meshes/server_rack_shell.obj" inertia="shell"/>',
        '    <mesh name="custom_rack_trim" file="custom_meshes/server_rack_trim.obj" inertia="shell"/>',
        '    <mesh name="custom_cafe_pastries" file="custom_meshes/cafe_pastries.obj" inertia="shell"/>',
        '    <mesh name="custom_first_aid_body" file="custom_meshes/first_aid_body.obj" inertia="shell"/>',
        '    <mesh name="custom_first_aid_cross" file="custom_meshes/first_aid_cross.obj" inertia="shell"/>',
        '    <mesh name="custom_traffic_cone_body" file="custom_meshes/traffic_cone_body.obj" inertia="shell"/>',
        '    <mesh name="custom_traffic_cone_stripe" file="custom_meshes/traffic_cone_stripe.obj" inertia="shell"/>',
        '    <mesh name="custom_hard_hat_shell" file="custom_meshes/hard_hat_shell.obj" inertia="shell"/>',
        '    <mesh name="custom_backpack_body" file="custom_meshes/backpack_body.obj" inertia="shell"/>',
        '    <mesh name="custom_backpack_trim" file="custom_meshes/backpack_trim.obj" inertia="shell"/>',
        '    <mesh name="custom_cable_reel_drum" file="custom_meshes/cable_reel_drum.obj" inertia="shell"/>',
        '    <mesh name="custom_cable_reel_frame" file="custom_meshes/cable_reel_frame.obj" inertia="shell"/>',
        '    <mesh name="custom_wall_clock_face" file="custom_meshes/wall_clock_face.obj" inertia="shell"/>',
        '    <mesh name="custom_wall_clock_rim" file="custom_meshes/wall_clock_rim.obj" inertia="shell"/>',
        *b.cc0_mesh_assets,
        "",
        # Downloaded CC0 Poly Haven PBR texture maps
        *pbr_tex_lines,
        *b.cc0_tex_assets,
        # Calibrated architectural surfaces, ceiling, 18F skyline, signage & UI displays
        '    <texture name="tex_wall_plaster_clean" type="2d" file="textures/wall_plaster_clean.png"/>',
        '    <texture name="tex_wall_accent_stone" type="2d" file="textures/wall_accent_stone.png"/>',
        '    <texture name="tex_terrazzo_venetian" type="2d" file="textures/terrazzo_venetian.png"/>',
        '    <texture name="tex_corridor_stone_clean" type="2d" file="textures/corridor_stone_clean.png"/>',
        '    <texture name="tex_studio_concrete_clean" type="2d" file="textures/studio_concrete_clean.png"/>',
        '    <texture name="tex_exec_walnut_parquet" type="2d" file="textures/exec_walnut_parquet.png"/>',
        '    <texture name="tex_carpet_bullpen" type="2d" file="textures/carpet_bullpen.png"/>',
        '    <texture name="tex_carpet_board" type="2d" file="textures/carpet_boardroom.png"/>',
        '    <texture name="tex_carpet_lounge" type="2d" file="textures/carpet_lounge.png"/>',
        '    <texture name="tex_carrara" type="2d" file="textures/carrara_marble.png"/>',
        '    <texture name="tex_ceiling_grid" type="2d" file="textures/ceiling_acoustic_grid.png"/>',
        '    <texture name="tex_city_skyline" type="2d" file="textures/city_skyline_18f.png"/>',
        '    <texture name="tex_cafe_subway" type="2d" file="textures/cafe_subway_tile.png"/>',
        '    <texture name="tex_cafe_menu" type="2d" file="textures/cafe_menu_board.png"/>',
        '    <texture name="tex_agile_wb" type="2d" file="textures/agile_whiteboard.png"/>',
        '    <texture name="tex_agile_wb_flip" type="2d" file="textures/agile_whiteboard_flip.png"/>',
        '    <texture name="tex_dcim_wall" type="2d" file="textures/dcim_wall_monitor.png"/>',
        '    <texture name="tex_crac_louver" type="2d" file="textures/crac_louver_grille.png"/>',
        '    <texture name="tex_exit_sign" type="2d" file="textures/exit_sign.png"/>',
        '    <texture name="tex_exit_sign_flip" type="2d" file="textures/exit_sign_flip.png"/>',
        '    <texture name="tex_tab_horizon" type="2d" file="textures/tablet_horizon.png"/>',
        '    <texture name="tex_tab_nova" type="2d" file="textures/tablet_nova.png"/>',
        '    <texture name="tex_tab_studio" type="2d" file="textures/tablet_studio.png"/>',
        '    <texture name="tex_world_clocks" type="2d" file="textures/world_clocks.png"/>',
        '    <texture name="tex_mail_cubbies" type="2d" file="textures/mail_cubbies.png"/>',
        '    <texture name="tex_wayfinding" type="2d" file="textures/wayfinding_pillar.png"/>',
        '    <texture name="tex_elev_display" type="2d" file="textures/elev_display_18f.png"/>',
        '    <texture name="tex_studio_pegboard" type="2d" file="textures/studio_pegboard.png"/>',
        '    <texture name="tex_sign_horizon" type="2d" file="textures/sign_horizon.png"/>',
        '    <texture name="tex_sign_cafe" type="2d" file="textures/sign_cafe.png"/>',
        '    <texture name="tex_sign_server" type="2d" file="textures/sign_server.png"/>',
        '    <texture name="tex_sign_studio" type="2d" file="textures/sign_studio.png"/>',
        '    <texture name="tex_sign_lobby" type="2d" file="textures/sign_lobby.png"/>',
        '    <texture name="tex_sign_nova" type="2d" file="textures/sign_nova.png"/>',
        '    <texture name="tex_sign_showroom" type="2d" file="textures/sign_showroom.png"/>',
        '    <texture name="tex_sign_library" type="2d" file="textures/sign_library.png"/>',
        '    <texture name="tex_sign_noc" type="2d" file="textures/sign_noc.png"/>',
        '    <texture name="tex_sign_mail" type="2d" file="textures/sign_mail.png"/>',
        '    <texture name="tex_server_floor" type="2d" file="textures/server_floor_tile.png"/>',
        '    <texture name="tex_rack_front" type="2d" file="textures/rack_front_42u.png"/>',
        '    <texture name="tex_ramp_hazard" type="2d" file="textures/safety_hazard_ramp.png"/>',
        '    <texture name="tex_logo_wall" type="2d" file="textures/logo_feature_wall.png"/>',
        '    <texture name="tex_boardroom_deck" type="2d" file="textures/boardroom_deck.png"/>',
        '    <texture name="tex_showroom_wall" type="2d" file="textures/cycles_showroom_wall.png"/>',
        '    <texture name="tex_lobby_dir" type="2d" file="textures/lobby_directory.png"/>',
        '    <texture name="tex_clock_dial" type="2d" file="textures/cycles_clock_dial.png"/>',
        '    <texture name="tex_noc_map" type="2d" file="textures/noc_map.png"/>',
        '    <texture name="tex_noc_cloud3d" type="2d" file="textures/noc_cloud3d.png"/>',
        '    <texture name="tex_noc_cameras" type="2d" file="textures/noc_cameras.png"/>',
        '    <texture name="tex_noc_fleet_kpi" type="2d" file="textures/noc_fleet_kpi.png"/>',
        '    <texture name="tex_noc_alerts" type="2d" file="textures/noc_alerts.png"/>',
        '    <texture name="tex_noc_power_heat" type="2d" file="textures/noc_power_heat.png"/>',
        '    <texture name="tex_ide_code" type="2d" file="textures/cycles_ide_code.png"/>',
        '    <texture name="tex_ide_cad" type="2d" file="textures/ide_cad.png"/>',
        '    <texture name="tex_art_01" type="2d" file="textures/art_01.png"/>',
        '    <texture name="tex_art_02" type="2d" file="textures/art_02.png"/>',
        '    <texture name="tex_art_03" type="2d" file="textures/art_03.png"/>',
        "",
        # Calibrated Sunlit Grade-A Skyscraper PBR Materials (satin sealed reflections, crisp veining, zero white clip!)
        '    <material name="floor_stone" texrepeat="0.48 0.48" texuniform="true" rgba="0.64 0.63 0.61 1" roughness="0.26" reflectance="0.16">'
        '<layer texture="tex_terrazzo_venetian" role="rgb"/><layer texture="pbr_terrazzo_tiles_normal" role="normal"/></material>',
        '    <material name="floor_corridor" texrepeat="0.45 0.45" texuniform="true" rgba="0.72 0.71 0.69 1" roughness="0.24" reflectance="0.18">'
        '<layer texture="tex_corridor_stone_clean" role="rgb"/><layer texture="pbr_terrazzo_tiles_normal" role="normal"/></material>',
        _pbr_mat("floor_oak", "herringbone_parquet", repeat="0.48 0.48", rgba="0.86 0.82 0.76 1", roughness=0.42, reflectance=0.07),
        '    <material name="floor_exec_walnut" texrepeat="0.46 0.46" texuniform="true" rgba="0.86 0.82 0.78 1" roughness="0.38" reflectance="0.08">'
        '<layer texture="tex_exec_walnut_parquet" role="rgb"/><layer texture="pbr_herringbone_parquet_normal" role="normal"/></material>',
        '    <material name="floor_concrete" texrepeat="0.34 0.34" texuniform="true" rgba="0.64 0.66 0.69 1" roughness="0.24" reflectance="0.16">'
        '<layer texture="tex_studio_concrete_clean" role="rgb"/><layer texture="pbr_terrazzo_tiles_normal" role="normal"/></material>',
        '    <material name="wall_plaster" texrepeat="0.35 0.35" texuniform="true" rgba="0.95 0.94 0.91 1" emission="0.18" roughness="0.88">'
        '<layer texture="tex_wall_plaster_clean" role="rgb"/><layer texture="pbr_beige_wall_001_normal" role="normal"/></material>',
        '    <material name="wall_exterior" texrepeat="0.32 0.32" texuniform="true" rgba="0.90 0.90 0.89 1" emission="0.14" roughness="0.85">'
        '<layer texture="tex_wall_accent_stone" role="rgb"/><layer texture="pbr_grey_plaster_normal" role="normal"/></material>',
        _pbr_mat("walnut_wood", "american_walnut_veneer", repeat="0.65 0.65", rgba="0.86 0.80 0.74 1", roughness=0.42, reflectance=0.05),
        _pbr_mat("oak_wood", "oak_veneer_01", repeat="0.65 0.65", rgba="0.88 0.84 0.78 1", roughness=0.46),
        '    <material name="marble_white" texture="tex_carrara" texrepeat="0.75 0.75" texuniform="true" rgba="0.76 0.75 0.73 1" roughness="0.20" reflectance="0.12"/>',
        _pbr_mat("leather_brown_mat", "brown_leather", repeat="1.2 1.2", rgba="0.86 0.80 0.74 1", roughness=0.40),
        # Rich heathered commercial woven carpet tiles
        '    <material name="carpet_bluegrey" texrepeat="0.44 0.44" texuniform="true" rgba="0.92 0.93 0.95 1" roughness="0.94">'
        '<layer texture="tex_carpet_bullpen" role="rgb"/><layer texture="pbr_denim_fabric_05_normal" role="normal"/></material>',
        '    <material name="carpet_slate" texrepeat="0.44 0.44" texuniform="true" rgba="0.90 0.91 0.93 1" roughness="0.94">'
        '<layer texture="tex_carpet_board" role="rgb"/><layer texture="pbr_denim_fabric_05_normal" role="normal"/></material>',
        '    <material name="carpet_warm" texrepeat="0.44 0.44" texuniform="true" rgba="0.84 0.82 0.79 1" roughness="0.95">'
        '<layer texture="tex_carpet_lounge" role="rgb"/><layer texture="pbr_denim_fabric_05_normal" role="normal"/></material>',
        '    <material name="chair_mesh_mat" rgba="0.22 0.24 0.27 1" roughness="0.82">'
        '<layer texture="pbr_denim_fabric_05_normal" role="normal"/></material>',
        # Suspended ceiling slab (alpha=0.99 lets directional sun stream through cleanly while looking 100% solid!)
        '    <material name="ceiling_acoustic_mat" texture="tex_ceiling_grid" texrepeat="0.55 0.55" texuniform="true" rgba="0.94 0.93 0.91 0.99" emission="0.40" roughness="0.90"/>',
        '    <material name="city_skyline_mat" texture="tex_city_skyline" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.62" roughness="0.14" reflectance="0.16"/>',
        '    <material name="cafe_subway_tile_mat" texture="tex_cafe_subway" texrepeat="1.1 1.1" texuniform="true" rgba="0.84 0.83 0.81 1" emission="0.06" roughness="0.18" reflectance="0.14"/>',
        '    <material name="cafe_menu_mat" texture="tex_cafe_menu" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.34" roughness="0.68"/>',
        '    <material name="agile_whiteboard_mat" texture="tex_agile_wb" texrepeat="1 1" texuniform="false" rgba="0.82 0.82 0.82 1" emission="0.06" roughness="0.35"/>',
        '    <material name="agile_whiteboard_flip_mat" texture="tex_agile_wb_flip" texrepeat="1 1" texuniform="false" rgba="0.82 0.82 0.82 1" emission="0.06" roughness="0.35"/>',
        '    <material name="dcim_wall_mat" texture="tex_dcim_wall" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.56" roughness="0.22"/>',
        '    <material name="crac_louver_mat" texture="tex_crac_louver" texrepeat="1 1" texuniform="false" rgba="0.94 0.95 0.96 1" metallic="0.45" roughness="0.34"/>',
        '    <material name="exit_sign_mat" texture="tex_exit_sign" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.82" roughness="0.24"/>',
        '    <material name="exit_sign_flip_mat" texture="tex_exit_sign_flip" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.82" roughness="0.24"/>',
        '    <material name="tablet_horizon_mat" texture="tex_tab_horizon" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.62" roughness="0.20"/>',
        '    <material name="tablet_nova_mat" texture="tex_tab_nova" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.62" roughness="0.20"/>',
        '    <material name="tablet_studio_mat" texture="tex_tab_studio" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.62" roughness="0.20"/>',
        '    <material name="world_clocks_mat" texture="tex_world_clocks" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.66" roughness="0.22"/>',
        '    <material name="mail_cubbies_mat" texture="tex_mail_cubbies" texrepeat="1 1" texuniform="false" rgba="0.94 0.92 0.90 1" roughness="0.78"/>',
        '    <material name="wayfinding_mat" texture="tex_wayfinding" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.28" roughness="0.32"/>',
        '    <material name="roller_blind_mat" rgba="0.88 0.87 0.84 0.64" emission="0.16" roughness="0.92"/>',
        '    <material name="sticky_yellow" rgba="0.96 0.86 0.36 1" roughness="0.85"/>',
        '    <material name="sticky_coral" rgba="0.92 0.46 0.38 1" roughness="0.85"/>',
        '    <material name="sticky_mint" rgba="0.48 0.86 0.68 1" roughness="0.85"/>',
        '    <material name="fire_pipe_red" rgba="0.72 0.14 0.12 1" metallic="0.35" roughness="0.34"/>',
        '    <material name="pendant_opal_glow" rgba="0.98 0.94 0.85 1" emission="0.76" roughness="0.22" metallic="0.08"/>',
        '    <material name="led_warm_bright" rgba="1.0 0.94 0.80 1" emission="0.98"/>',
        '    <material name="elev_display_mat" texture="tex_elev_display" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.58" roughness="0.20"/>',
        '    <material name="studio_pegboard_mat" texture="tex_studio_pegboard" texrepeat="1 1" texuniform="false" rgba="0.95 0.95 0.95 1" roughness="0.60"/>',
        '    <material name="sign_horizon_mat" texture="tex_sign_horizon" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_cafe_mat" texture="tex_sign_cafe" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_server_mat" texture="tex_sign_server" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_studio_mat" texture="tex_sign_studio" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_lobby_mat" texture="tex_sign_lobby" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_nova_mat" texture="tex_sign_nova" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_showroom_mat" texture="tex_sign_showroom" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_library_mat" texture="tex_sign_library" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_noc_mat" texture="tex_sign_noc" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="sign_mail_mat" texture="tex_sign_mail" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.18" roughness="0.35"/>',
        '    <material name="pastry_gold" rgba="0.80 0.56 0.28 1" roughness="0.72"/>',
        '    <material name="terrace_dark" rgba="0.24 0.26 0.30 1" roughness="0.90"/>',
        '    <material name="wall_cap_slate" rgba="0.48 0.50 0.54 1" roughness="0.72"/>',
        '    <material name="floor_server" texture="tex_server_floor" texrepeat="0.45 0.45" texuniform="true" rgba="0.92 0.94 0.96 1" roughness="0.38" reflectance="0.08"/>',
        '    <material name="ramp_metal" texture="tex_ramp_hazard" texrepeat="1 1" texuniform="false" rgba="0.92 0.92 0.92 1" roughness="0.52"/>',
        '    <material name="column_concrete" rgba="0.64 0.65 0.67 1" roughness="0.75"/>',
        '    <material name="glass_wall" rgba="0.56 0.74 0.82 0.22" roughness="0.06" metallic="0.10" reflectance="0.20"/>',
        '    <material name="glass_frosted" rgba="0.88 0.91 0.94 0.48" roughness="0.55"/>',
        '    <material name="window_sky" rgba="0.80 0.88 0.95 0.14" roughness="0.05" metallic="0.12" reflectance="0.24"/>',
        '    <material name="mullion_dark" rgba="0.17 0.19 0.22 1" metallic="0.35" roughness="0.36"/>',
        '    <material name="brass_trim" rgba="0.56 0.50 0.40 1" metallic="0.72" roughness="0.32"/>',
        '    <material name="desk_frame" rgba="0.21 0.23 0.26 1" metallic="0.35" roughness="0.44"/>',
        '    <material name="felt_blue" rgba="0.26 0.35 0.44 1" roughness="0.95"/>',
        '    <material name="chair_charcoal" rgba="0.19 0.21 0.24 1" roughness="0.80"/>',
        '    <material name="sofa_slate" rgba="0.28 0.32 0.38 1" roughness="0.88"/>',
        '    <material name="pillow_cream" rgba="0.88 0.85 0.79 1" roughness="0.90"/>',
        '    <material name="ceramic_white" rgba="0.90 0.90 0.88 1" roughness="0.26"/>',
        '    <material name="metal_steel" rgba="0.66 0.69 0.73 1" metallic="0.76" roughness="0.28"/>',
        '    <material name="metal_chrome" rgba="0.84 0.87 0.90 1" metallic="0.92" roughness="0.14"/>',
        '    <material name="rack_black" rgba="0.22 0.24 0.28 1" metallic="0.42" roughness="0.38"/>',
        '    <material name="rack_front_mat" texture="tex_rack_front" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.54" roughness="0.34"/>',
        '    <material name="logo_wall_mat" texture="tex_logo_wall" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.36" roughness="0.34"/>',
        '    <material name="boardroom_deck_mat" texture="tex_boardroom_deck" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.44" roughness="0.22"/>',
        '    <material name="showroom_wall_mat" texture="tex_showroom_wall" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.44" roughness="0.22"/>',
        '    <material name="lobby_dir_mat" texture="tex_lobby_dir" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.44" roughness="0.22"/>',
        '    <material name="noc_map_mat" texture="tex_noc_map" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="noc_cloud3d_mat" texture="tex_noc_cloud3d" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="noc_cameras_mat" texture="tex_noc_cameras" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="noc_fleet_kpi_mat" texture="tex_noc_fleet_kpi" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="noc_alerts_mat" texture="tex_noc_alerts" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="noc_power_heat_mat" texture="tex_noc_power_heat" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.46" roughness="0.22"/>',
        '    <material name="ide_code_mat" texture="tex_ide_code" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.40" roughness="0.20"/>',
        '    <material name="ide_cad_mat" texture="tex_ide_cad" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.40" roughness="0.20"/>',
        '    <material name="art_01_mat" texture="tex_art_01" texrepeat="1 1" texuniform="false" rgba="0.96 0.96 0.96 1" roughness="0.80"/>',
        '    <material name="art_02_mat" texture="tex_art_02" texrepeat="1 1" texuniform="false" rgba="0.96 0.96 0.96 1" roughness="0.80"/>',
        '    <material name="art_03_mat" texture="tex_art_03" texrepeat="1 1" texuniform="false" rgba="0.96 0.96 0.96 1" roughness="0.80"/>',
        '    <material name="led_daylight" rgba="0.96 0.97 0.99 1" emission="0.88"/>',
        '    <material name="led_cyan" rgba="0.16 0.80 0.92 1" emission="0.56"/>',
        '    <material name="led_warm" rgba="0.98 0.86 0.66 1" emission="0.54"/>',
        '    <material name="dock_green" rgba="0.16 0.78 0.46 0.90" emission="0.24"/>',
        '    <material name="safety_yellow" rgba="0.82 0.64 0.20 1" roughness="0.65"/>',
        '    <material name="safety_orange" rgba="0.92 0.34 0.06 1" roughness="0.38"/>',
        '    <material name="med_red" rgba="0.78 0.11 0.10 1" roughness="0.34"/>',
        '    <material name="hard_hat_yellow" rgba="0.95 0.76 0.08 1" roughness="0.28"/>',
        '    <material name="reflective_white" rgba="0.95 0.96 0.98 1" roughness="0.22" metallic="0.15"/>',
        '    <material name="clock_dial_mat" texture="tex_clock_dial" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" roughness="0.22"/>',
        '    <material name="led_status_green" rgba="0.12 0.95 0.42 1" emission="0.92"/>',
        '    <material name="led_status_amber" rgba="1.0 0.62 0.14 1" emission="0.88"/>',
        '    <material name="esd_green" rgba="0.20 0.48 0.38 1" roughness="0.72"/>',
        '    <material name="accent_navy" rgba="0.16 0.28 0.44 1" metallic="0.25" roughness="0.40"/>',
        '    <material name="accent_teal" rgba="0.18 0.56 0.62 1" roughness="0.50"/>',
        '    <material name="planter_stone" rgba="0.76 0.74 0.70 1" roughness="0.85"/>',
        '    <material name="soil_dark" rgba="0.18 0.14 0.11 1" roughness="0.98"/>',
        '    <material name="robot_mat" rgba="0.18 0.38 0.76 1"/>',
        *b.cc0_mat_assets,
        "  </asset>",
        "",
        "  <worldbody>",
        *b.geoms,
        "",
        '    <body name="robot_placeholder" pos="4.0 4.5 0.48">',
        '      <freejoint name="robot_root"/>',
        '      <geom name="chassis" type="box" size="0.42 0.28 0.10"',
        '            material="robot_mat" mass="22" conaffinity="1"/>',
        '      <inertial pos="0 0 0" mass="22" diaginertia="0.78 1.18 1.18"/>',
        "    </body>",
        "",
        # Architectural Daylight Rig (overhead cutaway mode active by default; int_* activated on eye-level interior shots!)
        '    <light name="sun_key" directional="true" pos="22 -18 32" dir="0.34 0.44 -0.83" diffuse="0.52 0.49 0.45" specular="0.14 0.13 0.12" castshadow="true"/>',
        '    <light name="bounce_gi" directional="true" pos="30 25 -4" dir="0.0 0.0 1.0" diffuse="0.28 0.28 0.29" specular="0.0 0.0 0.0" castshadow="false"/>',
        '    <light name="zone_lobby_warm" pos="8 7 5.5" dir="0 0 -1" diffuse="0.24 0.21 0.16" specular="0.03 0.03 0.02" castshadow="false" attenuation="1 0.024 0.002"/>',
        '    <light name="zone_cafe_warm" pos="8 25 5.5" dir="0 0 -1" diffuse="0.26 0.22 0.17" specular="0.03 0.03 0.02" castshadow="false" attenuation="1 0.024 0.002"/>',
        '    <light name="zone_bullpen_day" pos="30 25 8.5" dir="0 0 -1" diffuse="0.21 0.22 0.24" specular="0.03 0.03 0.04" castshadow="false" attenuation="1 0.014 0.001"/>',
        '    <light name="zone_server_cool" pos="30 44 5.5" dir="0 0 -1" diffuse="0.22 0.26 0.31" specular="0.04 0.05 0.06" castshadow="false" attenuation="1 0.020 0.0014"/>',
        '    <light name="zone_east_neutral" pos="52 24 8.5" dir="0 0 -1" diffuse="0.20 0.21 0.22" specular="0.03 0.03 0.03" castshadow="false" attenuation="1 0.014 0.001"/>',
        # Dedicated Interior Architectural 6-Light Rig (+ bounce_gi = 7 active lights <= 8 OpenGL hardware limit!)
        '    <light name="int_shadow_spot" active="false" directional="false" pos="9 6 2.74" dir="0.1 -0.2 -0.97" cutoff="78" exponent="1.4" diffuse="0.58 0.54 0.48" specular="0.16 0.15 0.13" castshadow="true" attenuation="1 0.020 0.0014"/>',
        '    <light name="int_pool_fill" active="false" directional="false" pos="9 5 2.52" dir="0 0 -1" cutoff="72" exponent="2.2" diffuse="0.46 0.40 0.32" specular="0.10 0.09 0.07" castshadow="false" attenuation="1 0.028 0.0024"/>',
        '    <light name="int_window_key" active="false" directional="false" pos="12 10 2.35" dir="-0.5 -0.5 -0.7" cutoff="84" exponent="1.2" diffuse="0.30 0.33 0.38" specular="0.08 0.09 0.10" castshadow="false" attenuation="1 0.024 0.0018"/>',
        # Tight Golden Window Sunbeam Spot (casts warm 3800K afternoon sunlight pools onto floors & tables!)
        '    <light name="int_sun_beam" active="false" directional="false" pos="4 0.6 2.45" dir="0.55 0.65 -0.52" cutoff="34" exponent="4.5" diffuse="0.96 0.78 0.52" specular="0.26 0.21 0.14" castshadow="false" attenuation="1 0.015 0.001"/>',
        # Tight Parabolic IES Wall-Washer Spot (carves warm architectural light scallops on hero feature walls!)
        '    <light name="int_wall_wash_1" active="false" directional="false" pos="9.4 2.75 2.76" dir="0 -0.28 -0.96" cutoff="40" exponent="5.5" diffuse="0.72 0.58 0.40" specular="0.16 0.13 0.09" castshadow="false" attenuation="1 0.04 0.006"/>',
        # Tight Focal Accent Spot (2700K croissants / Bullpen orange desk lamp / Showroom ThunderV4 / Studio ESD!)
        '    <light name="int_accent_spot" active="false" directional="false" pos="1.1 23.0 1.56" dir="0 0 -1" cutoff="36" exponent="4.5" diffuse="0.82 0.64 0.38" specular="0.18 0.14 0.09" castshadow="false" attenuation="1 0.05 0.012"/>',
        "  </worldbody>",
        "</mujoco>",
        "",
    ]

    rooms = {
        "grand_reception": {"label_zh": "大堂接待区", "bounds_xy": [0.2, 0.2, 16.0, 13.5], "floor_z": 0.0},
        "horizon_boardroom": {"label_zh": "天际会议室", "bounds_xy": [19.5, 0.2, 31.5, 13.5], "floor_z": 0.0},
        "atlas_meeting": {"label_zh": "阿特拉斯会议室", "bounds_xy": [31.5, 0.2, 40.5, 6.8], "floor_z": 0.0},
        "nova_meeting": {"label_zh": "新星会议室", "bounds_xy": [31.5, 6.8, 40.5, 13.5], "floor_z": 0.0},
        "robotics_showroom": {"label_zh": "机器人展厅", "bounds_xy": [44.0, 0.2, 59.8, 13.5], "floor_z": 0.0},
        "south_boulevard": {"label_zh": "南主干道", "bounds_xy": [0.2, 13.5, 59.8, 17.5], "floor_z": 0.0},
        "west_avenue": {"label_zh": "西纵廊", "bounds_xy": [16.0, 0.2, 19.5, 49.8], "floor_z": 0.0},
        "east_avenue": {"label_zh": "东纵廊", "bounds_xy": [40.5, 0.2, 44.0, 49.8], "floor_z": 0.0},
        "cafe_pantry": {"label_zh": "咖啡茶水间", "bounds_xy": [0.2, 17.5, 16.0, 32.5], "floor_z": 0.0},
        "eng_bullpen": {"label_zh": "研发办公区", "bounds_xy": [16.0, 17.5, 44.0, 32.5], "floor_z": 0.0},
        "design_studio": {"label_zh": "硬件设计坊", "bounds_xy": [44.0, 17.5, 59.8, 32.5], "floor_z": 0.0},
        "north_boulevard": {"label_zh": "北主干道", "bounds_xy": [0.2, 32.5, 59.8, 36.5], "floor_z": 0.0},
        "ceo_suite": {"label_zh": "总裁办公室", "bounds_xy": [0.2, 36.5, 8.6, 49.8], "floor_z": 0.0},
        "exec_library": {"label_zh": "静思阅览室", "bounds_xy": [8.6, 36.5, 16.0, 49.8], "floor_z": 0.0},
        "server_room": {"label_zh": "数据中心机房", "bounds_xy": [19.5, 36.5, 32.5, 49.8], "floor_z": 0.12},
        "it_noc": {"label_zh": "运维指挥室", "bounds_xy": [32.5, 36.5, 40.5, 49.8], "floor_z": 0.0},
        "mailroom_hub": {"label_zh": "文印收发室", "bounds_xy": [44.0, 36.5, 59.8, 49.8], "floor_z": 0.0},
    }
    meta = {
        "id": "office_floor_3000m2",
        "area_m2": FLOOR_W * FLOOR_H,
        "bounds_xy_m": [0.0, 0.0, FLOOR_W, FLOOR_H],
        "geom_count": len(b.geoms),
        "solid_obstacle_count": len(b.solid_boxes),
        "cc0_mesh_assets": len(b.cc0_mesh_assets),
        "searchable_object_count": len(b.searchable_objects),
        "default_start": [4.0, 4.5, 0.48],
        "rooms": rooms,
        "pois": pois,
        "searchable_objects": b.searchable_objects,
        "recommended_tours": {
            "grand_office_tour_return_home": {
                "loop_mode": "return_home",
                "waypoints": [
                    {"id": "reception", "poi": "reception_plaza", "pass_through": True},
                    {"id": "cafe", "poi": "cafe_pantry", "pass_through": True},
                    {"id": "bullpen", "poi": "eng_bullpen", "pass_through": True},
                    {"id": "server_entry", "poi": "server_approach", "pass_through": True},
                    {"id": "server_aisle", "poi": "server_aisle", "pass_through": False, "dwell_s": 2.0},
                    {"id": "mailroom", "poi": "mailroom_hub", "pass_through": True},
                    {"id": "studio", "poi": "design_studio", "pass_through": True},
                    {"id": "showroom", "poi": "showroom_dock", "pass_through": True},
                    {"id": "boardroom", "poi": "horizon_boardroom", "pass_through": True},
                ],
            },
            "rush_hour_ping_pong": {
                "loop_mode": "ping_pong",
                "loop_count": 1,
                "waypoints": [
                    {"id": "reception", "poi": "reception_plaza", "pass_through": True},
                    {"id": "bullpen", "poi": "eng_bullpen", "pass_through": True},
                    {"id": "studio", "poi": "design_studio", "pass_through": True},
                ],
            },
            "blocked_room_skip_tour": {
                "loop_mode": "once",
                "failure_policy": "skip",
                "optimize_order": True,
                "waypoints": [
                    {"id": "boardroom", "poi": "horizon_boardroom", "pass_through": True},
                    {"id": "nova_blocked", "poi": "nova_meeting", "pass_through": False},
                    {"id": "cafe", "poi": "cafe_pantry", "pass_through": True},
                    {"id": "exec_lib", "poi": "exec_library", "pass_through": False},
                ],
            },
        },
    }
    return "\n".join(xml_lines), meta


def main() -> None:
    build_all_custom_meshes()
    made_tex = generate_all_textures(TEX_DIR)
    xml_text, meta = build_office()
    XML_OUT.parent.mkdir(parents=True, exist_ok=True)
    XML_OUT.write_text(xml_text, encoding="utf-8")
    META_OUT.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(
        f"Generated {XML_OUT} ({meta['area_m2']:.0f} m2, {meta['geom_count']} geoms, "
        f"{meta['solid_obstacle_count']} solid obstacles, {meta['cc0_mesh_assets']} CC0 mesh assets, "
        f"{len(meta['pois'])} verified POIs, {len(made_tex)} graphic/PBR textures)"
    )


if __name__ == "__main__":
    main()
