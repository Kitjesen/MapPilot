#!/usr/bin/env python3
"""Persistent Blender 5.2 Cycles OptiX photorealistic bridge & TCP client.

Architecture:
  - Launched as a persistent background daemon (`blender.exe --factory-startup --background
    --python blender_photoreal_bridge.py -- --port <port>`) so Cycles OptiX BVH, HDRI,
    and 2K/4K PBR textures remain hot in RTX 5060 VRAM across frames.
  - Exposes `BlenderPhotorealClient` and `extract_robot_body_transforms` for
    `wilderness_surface_showcase.py` so both onboard camera RGB (fed live to VLM + SAN)
    and 720p third-person videos are ray-traced on identical MuJoCo world coordinates.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from typing import Any

import numpy as np

DEFAULT_BLENDER_EXE = Path(r"D:\Development\Blender\5.2\blender.exe")

# Exact 21 visual body -> STL + MuJoCo material mapping from thunderv4.xml.
THUNDER_VISUAL_LINKS: tuple[tuple[str, str, str], ...] = (
    ("base_link", "base_link.STL", "body_shell_black"),
    ("FR_hip", "fr_hip_link.STL", "joint_graphite"),
    ("FR_thigh", "fr_thigh_Link.STL", "limb_graphite"),
    ("FR_calf", "fr_calf_Link.STL", "limb_graphite"),
    ("FR_foot", "fr_foot_Link.STL", "wheel_black"),
    ("FL_hip", "fl_hip_Link.STL", "joint_graphite"),
    ("FL_thigh", "fl_thigh_Link.STL", "limb_graphite"),
    ("FL_calf", "fl_calf_Link.STL", "limb_graphite"),
    ("FL_foot", "fl_foot_Link.STL", "wheel_black"),
    ("RR_hip", "rr_hip_Link.STL", "joint_graphite"),
    ("RR_thigh", "rr_thigh_Link.STL", "limb_graphite"),
    ("RR_calf", "rr_calf_Link.STL", "limb_graphite"),
    ("RR_foot", "rr_foot_Link.STL", "wheel_black"),
    ("RL_hip", "rl_hip_Link.STL", "joint_graphite"),
    ("RL_thigh", "rl_thigh_Link.STL", "limb_graphite"),
    ("RL_calf", "rl_calf_Link.STL", "limb_graphite"),
    ("RL_foot", "rl_foot_Link.STL", "wheel_black"),
    ("lidar1_link", "lidar1_Link.STL", "sensor_black"),
    ("camera1_link", "camera1_Link.STL", "sensor_black"),
    ("lidar2_link", "lidar2_Link.STL", "sensor_black"),
    ("camera2_link", "camera2_Link.STL", "sensor_black"),
)


def _send_frame(sock: socket.socket, meta: dict[str, Any], payload: bytes = b"") -> None:
    meta_bytes = json.dumps(meta, ensure_ascii=False).encode("utf-8")
    header = struct.pack(">II", len(meta_bytes), len(payload))
    sock.sendall(header + meta_bytes + payload)


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Blender bridge socket closed unexpectedly")
        buf.extend(chunk)
    return bytes(buf)


def _recv_frame(sock: socket.socket) -> tuple[dict[str, Any], bytes]:
    hdr = _recv_exact(sock, 8)
    meta_len, pay_len = struct.unpack(">II", hdr)
    meta = json.loads(_recv_exact(sock, meta_len).decode("utf-8"))
    payload = _recv_exact(sock, pay_len) if pay_len > 0 else b""
    return meta, payload


def extract_robot_body_transforms(model: Any, data: Any) -> dict[str, list[float]]:
    """Extract compact 12-float `[x,y,z, r00..r22]` transforms for all 21 ThunderV4 visual bodies."""
    import mujoco  # local import so Blender's bundled python can import this module cleanly

    out: dict[str, list[float]] = {}
    for bname, _, _ in THUNDER_VISUAL_LINKS:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
        if bid < 0:
            continue
        p = data.xpos[bid]
        r = data.xmat[bid]
        out[bname] = [
            float(p[0]), float(p[1]), float(p[2]),
            float(r[0]), float(r[1]), float(r[2]),
            float(r[3]), float(r[4]), float(r[5]),
            float(r[6]), float(r[7]), float(r[8]),
        ]
    return out


class BlenderPhotorealClient:
    """Host-side TCP IPC client driving a persistent headless Blender 5.2 Cycles OptiX daemon."""

    def __init__(self, blender_exe: Path = DEFAULT_BLENDER_EXE, startup_timeout_s: float = 45.0) -> None:
        self.blender_exe = Path(blender_exe)
        if not self.blender_exe.is_file():
            raise FileNotFoundError(f"Blender executable not found: {self.blender_exe}")
        self._sock_probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock_probe.bind(("127.0.0.1", 0))
        self.port = int(self._sock_probe.getsockname()[1])
        self._sock_probe.close()

        self._tmpdir = Path(tempfile.mkdtemp(prefix="lingtu_blender_"))
        self._log_path = self._tmpdir / "blender.log"
        self._log_file = self._log_path.open("wb")
        cmd = [
            str(self.blender_exe),
            "--factory-startup",
            "--background",
            "--python",
            str(Path(__file__).resolve()),
            "--",
            "--port",
            str(self.port),
            "--work-dir",
            str(self._tmpdir),
        ]
        self._proc = subprocess.Popen(cmd, stdout=self._log_file, stderr=subprocess.STDOUT)
        self._sock = self._connect_with_retry(startup_timeout_s)
        meta, _ = self._rpc({"cmd": "ping"})
        if not meta.get("ok"):
            raise RuntimeError(f"Blender bridge ping failed: {meta}")

    def _connect_with_retry(self, timeout_s: float) -> socket.socket:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self._proc.poll() is not None:
                log_txt = self._log_path.read_text(encoding="utf-8", errors="ignore")[-1500:]
                raise RuntimeError(f"Blender exited early (rc={self._proc.returncode}):\n{log_txt}")
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=2.0)
                s.settimeout(180.0)
                return s
            except OSError:
                time.sleep(0.20)
        raise TimeoutError(f"Timed out waiting for Blender bridge on 127.0.0.1:{self.port}")

    def _rpc(self, req: dict[str, Any]) -> tuple[dict[str, Any], bytes]:
        _send_frame(self._sock, req)
        meta, payload = _recv_frame(self._sock)
        if not meta.get("ok", False):
            raise RuntimeError(f"Blender RPC {req.get('cmd')} failed: {meta.get('error')}")
        return meta, payload

    def init_scene(self, scene_spec: dict[str, Any]) -> dict[str, Any]:
        meta, _ = self._rpc({"cmd": "init_scene", "spec": scene_spec})
        return meta

    def render_onboard(
        self,
        c2w_optical: np.ndarray,
        *,
        width: int = 640,
        height: int = 480,
        fovy_deg: float = 60.0,
        samples: int = 20,
    ) -> np.ndarray:
        import cv2

        c2w_list = np.asarray(c2w_optical, dtype=np.float64).reshape(4, 4).tolist()
        _, png_bytes = self._rpc(
            {
                "cmd": "render_frame",
                "mode": "onboard",
                "width": int(width),
                "height": int(height),
                "fovy_deg": float(fovy_deg),
                "samples": int(samples),
                "c2w_optical": c2w_list,
            }
        )
        arr = cv2.imdecode(np.frombuffer(png_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
        if arr is None:
            raise RuntimeError("Failed to decode Blender onboard PNG frame")
        return cv2.cvtColor(arr, cv2.COLOR_BGR2RGB)

    def render_chase(
        self,
        body_transforms: dict[str, list[float]],
        *,
        lookat: tuple[float, float, float],
        distance: float,
        azimuth_deg: float,
        elevation_deg: float,
        width: int = 1280,
        height: int = 720,
        fovy_deg: float = 52.0,
        samples: int = 16,
        ribbons: dict[str, list[list[float]]] | None = None,
    ) -> np.ndarray:
        import cv2

        _, png_bytes = self._rpc(
            {
                "cmd": "render_frame",
                "mode": "chase",
                "width": int(width),
                "height": int(height),
                "fovy_deg": float(fovy_deg),
                "samples": int(samples),
                "lookat": [float(v) for v in lookat],
                "distance": float(distance),
                "azimuth_deg": float(azimuth_deg),
                "elevation_deg": float(elevation_deg),
                "body_transforms": body_transforms,
                "ribbons": ribbons or {},
            }
        )
        arr = cv2.imdecode(np.frombuffer(png_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
        if arr is None:
            raise RuntimeError("Failed to decode Blender chase PNG frame")
        return cv2.cvtColor(arr, cv2.COLOR_BGR2RGB)

    def close(self) -> None:
        try:
            if getattr(self, "_sock", None) is not None:
                try:
                    _send_frame(self._sock, {"cmd": "shutdown"})
                    _recv_frame(self._sock)
                except Exception:
                    pass
                self._sock.close()
        finally:
            if getattr(self, "_proc", None) is not None:
                try:
                    self._proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    self._proc.terminate()
                    self._proc.wait(timeout=3.0)
            if getattr(self, "_log_file", None) is not None:
                self._log_file.close()


# ---------------------------------------------------------------------------
# Blender-Side Worker (runs inside Blender 5.2 --factory-startup)
# ---------------------------------------------------------------------------

def _run_blender_server(port: int, work_dir: Path) -> None:
    import argparse  # noqa: F401
    import bmesh
    import bpy
    from mathutils import Euler, Matrix, Vector

    state: dict[str, Any] = {
        "img_cache": {},
        "robot_objs": {},
        "ribbon_objs": {},
        "camera_obj": None,
        "tmp_png": work_dir / "render_out.png",
        "water_objs": [],
    }

    def setup_cycles_optix() -> None:
        scene = bpy.context.scene
        scene.render.engine = "CYCLES"
        prefs = bpy.context.preferences.addons["cycles"].preferences
        chosen = "CUDA"
        for cand in ("OPTIX", "CUDA"):
            try:
                prefs.compute_device_type = cand
                prefs.get_devices()
                has_dev = any(d.type == cand for d in prefs.devices)
                if has_dev:
                    chosen = cand
                    break
            except Exception:
                continue
        prefs.compute_device_type = chosen
        prefs.get_devices()
        for dev in prefs.devices:
            dev.use = (dev.type == chosen)

        scene.cycles.device = "GPU"
        scene.cycles.use_denoising = True
        if chosen == "OPTIX":
            scene.cycles.denoiser = "OPTIX"
        for attr, val in (
            ("denoising_input_passes", "RGB_ALBEDO_NORMAL"),
            ("denoising_prefilter", "FAST"),
            ("denoising_quality", "BALANCED"),
        ):
            try:
                setattr(scene.cycles, attr, val)
            except Exception:
                pass
        scene.cycles.use_adaptive_sampling = True
        scene.cycles.adaptive_threshold = 0.032
        scene.cycles.max_bounces = 4
        scene.cycles.diffuse_bounces = 2
        scene.cycles.glossy_bounces = 2
        scene.cycles.transmission_bounces = 3
        scene.cycles.transparent_max_bounces = 6
        scene.cycles.sample_clamp_indirect = 9.0
        scene.render.use_persistent_data = True
        scene.render.image_settings.file_format = "PNG"
        scene.render.image_settings.color_mode = "RGB"
        scene.render.image_settings.compression = 15
        try:
            scene.view_settings.view_transform = "AgX"
            scene.view_settings.look = "AgX - Punchy"
        except Exception:
            try:
                scene.view_settings.view_transform = "Filmic"
            except Exception:
                pass
        scene.view_settings.exposure = 0.0

    def setup_alpine_compositor(cfg: dict[str, Any]) -> None:
        scene = bpy.context.scene
        ng = bpy.data.node_groups.new("AlpinePost", "CompositorNodeTree")
        scene.compositing_node_group = ng
        ng.interface.new_socket(name="Image", in_out="OUTPUT", socket_type="NodeSocketColor")

        rl = ng.nodes.new("CompositorNodeRLayers")
        rl.location = (-360, 0)

        gl = ng.nodes.new("CompositorNodeGlare")
        gl.location = (-90, 0)
        gl.inputs["Type"].default_value = "Fog Glow"
        gl.inputs["Quality"].default_value = "Medium"
        gl.inputs["Threshold"].default_value = float(cfg.get("glare_threshold", 1.60))
        gl.inputs["Strength"].default_value = float(cfg.get("glare_strength", 0.11))
        gl.inputs["Size"].default_value = float(cfg.get("glare_size", 0.60))

        cb = ng.nodes.new("CompositorNodeColorBalance")
        cb.location = (180, 0)
        cb.inputs["Factor"].default_value = float(cfg.get("grade_factor", 0.42))
        cb.inputs["Type"].default_value = "Lift/Gamma/Gain"
        # Open airy alpine shadows + subtle warm sunlit golden highlight gain.
        cb.inputs[4].default_value = tuple(cfg.get("grade_lift", (0.996, 1.000, 1.010, 1.0)))
        cb.inputs[6].default_value = tuple(cfg.get("grade_gamma", (1.008, 1.005, 1.000, 1.0)))
        cb.inputs[8].default_value = tuple(cfg.get("grade_gain", (1.028, 1.008, 0.968, 1.0)))

        out = ng.nodes.new("NodeGroupOutput")
        out.location = (450, 0)

        ng.links.new(rl.outputs["Image"], gl.inputs["Image"])
        ng.links.new(gl.outputs["Image"], cb.inputs["Image"])
        ng.links.new(cb.outputs["Image"], out.inputs["Image"])

    def load_img(path_str: str, non_color: bool = False) -> Any:
        key = (path_str, non_color)
        if key in state["img_cache"]:
            img = state["img_cache"][key]
            if img.name in bpy.data.images:
                return img
        img = bpy.data.images.load(path_str, check_existing=False)
        img.colorspace_settings.name = "Non-Color" if non_color else "sRGB"
        state["img_cache"][key] = img
        return img

    def clear_scene() -> None:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        state["img_cache"].clear()
        state["robot_objs"].clear()
        state["ribbon_objs"].clear()
        state["water_objs"].clear()
        setup_cycles_optix()

    def setup_world(
        hdri_exr: str,
        rot_deg: float,
        strength: float,
        sun_dir: list[float],
        exposure: float,
        sun_energy: float = 2.6,
        *,
        agx_look: str | None = None,
        sun_angle_deg: float = 1.25,
        sky_sat: float = 1.0,
        sun_color: list[float] | None = None,
    ) -> None:
        scene = bpy.context.scene
        scene.view_settings.exposure = float(exposure)
        if agx_look:
            try:
                scene.view_settings.look = str(agx_look)
            except Exception:
                pass
        world = bpy.data.worlds.new("WorldHDRI")
        scene.world = world
        world.use_nodes = True
        nt = world.node_tree
        nt.nodes.clear()

        out = nt.nodes.new("ShaderNodeOutputWorld")
        bg = nt.nodes.new("ShaderNodeBackground")
        bg.inputs["Strength"].default_value = float(strength)
        tex = nt.nodes.new("ShaderNodeTexEnvironment")
        hdr = bpy.data.images.load(hdri_exr, check_existing=False)
        tex.image = hdr
        mapping = nt.nodes.new("ShaderNodeMapping")
        mapping.inputs["Rotation"].default_value = (0.0, 0.0, math.radians(rot_deg))
        tc = nt.nodes.new("ShaderNodeTexCoord")

        nt.links.new(tc.outputs["Generated"], mapping.inputs["Vector"])
        nt.links.new(mapping.outputs["Vector"], tex.inputs["Vector"])
        col_sky = tex.outputs["Color"]
        if abs(float(sky_sat) - 1.0) > 1e-3:
            hs_sky = nt.nodes.new("ShaderNodeHueSaturation")
            hs_sky.inputs["Saturation"].default_value = float(sky_sat)
            hs_sky.inputs["Value"].default_value = 1.04
            nt.links.new(col_sky, hs_sky.inputs["Color"])
            col_sky = hs_sky.outputs["Color"]
        nt.links.new(col_sky, bg.inputs["Color"])
        nt.links.new(bg.outputs["Background"], out.inputs["Surface"])

        # Add crisp alpine directional Sun lamp matching MuJoCo sun_dir.
        sun_data = bpy.data.lights.new("SunLamp", type="SUN")
        sun_data.energy = float(sun_energy)
        sc = sun_color or [1.0, 0.97, 0.91]
        sun_data.color = (float(sc[0]), float(sc[1]), float(sc[2]))
        sun_data.angle = math.radians(float(sun_angle_deg))
        sun_obj = bpy.data.objects.new("SunLamp", sun_data)
        bpy.context.collection.objects.link(sun_obj)
        svec = Vector((float(sun_dir[0]), float(sun_dir[1]), float(sun_dir[2]))).normalized()
        sun_obj.rotation_euler = svec.to_track_quat("-Z", "Y").to_euler()

    def build_terrain_mesh(spec: dict[str, Any]) -> tuple[Any, np.ndarray]:
        raw = Path(spec["hf_bin_path"]).read_bytes()
        nrow, ncol = struct.unpack("<ii", raw[:8])
        z_norm = np.frombuffer(raw[8:], dtype="<f4").reshape(nrow, ncol)
        Z = z_norm.astype(np.float64) * float(spec["elev"]) + float(spec["z_min"])

        x_min, x_max = float(spec["x_min"]), float(spec["x_max"])
        y_min, y_max = float(spec["y_min"]), float(spec["y_max"])
        xs = np.linspace(x_min, x_max, ncol)
        ys = np.linspace(y_min, y_max, nrow)

        mesh = bpy.data.meshes.new("TerrainHFMesh")
        bm = bmesh.new()
        verts_grid: list[list[Any]] = []
        for iy in range(nrow):
            row_v = []
            y_val = float(ys[iy])
            for ix in range(ncol):
                v = bm.verts.new((float(xs[ix]), y_val, float(Z[iy, ix])))
                row_v.append(v)
            verts_grid.append(row_v)
        bm.verts.ensure_lookup_table()
        for iy in range(nrow - 1):
            r0, r1 = verts_grid[iy], verts_grid[iy + 1]
            for ix in range(ncol - 1):
                bm.faces.new((r0[ix], r0[ix + 1], r1[ix + 1], r1[ix]))
        bm.to_mesh(mesh)
        bm.free()

        uv_layer = mesh.uv_layers.new(name="UVMap")
        nx_f = float(max(ncol - 1, 1))
        ny_f = float(max(nrow - 1, 1))
        for poly in mesh.polygons:
            for li in poly.loop_indices:
                vi = mesh.loops[li].vertex_index
                iy, ix = divmod(vi, ncol)
                uv_layer.data[li].uv = (ix / nx_f, iy / ny_f)
        mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
        mesh.update()

        obj = bpy.data.objects.new("TerrainHF", mesh)
        bpy.context.collection.objects.link(obj)
        return obj, Z

    def _add_uv_pbr_layer(
        nt: Any,
        coord_out: Any,
        span_xy: tuple[float, float] | None,
        tile_m: float,
        layer: dict[str, Any],
        loc_x: float,
        loc_y: float,
        *,
        box_proj: bool = False,
        rot_z_deg: float = 0.0,
        offset_xy: tuple[float, float] = (0.0, 0.0),
    ) -> tuple[Any, Any, Any]:
        mp = nt.nodes.new("ShaderNodeMapping")
        mp.location = (loc_x, loc_y)
        sx = (span_xy[0] / tile_m) if span_xy is not None else (1.0 / tile_m)
        sy = (span_xy[1] / tile_m) if span_xy is not None else (1.0 / tile_m)
        sz = (1.0 / tile_m) if span_xy is None else 1.0
        mp.inputs["Scale"].default_value = (sx, sy, sz)
        if abs(rot_z_deg) > 1e-4:
            mp.inputs["Rotation"].default_value = (0.0, 0.0, math.radians(rot_z_deg))
        if abs(offset_xy[0]) > 1e-4 or abs(offset_xy[1]) > 1e-4:
            mp.inputs["Location"].default_value = (float(offset_xy[0]), float(offset_xy[1]), 0.0)
        nt.links.new(coord_out, mp.inputs["Vector"])

        def _make_img(img_path: str, non_color: bool, y_off: float) -> Any:
            tex = nt.nodes.new("ShaderNodeTexImage")
            tex.location = (loc_x + 190, loc_y + y_off)
            tex.image = load_img(img_path, non_color=non_color)
            if box_proj:
                tex.projection = "BOX"
                tex.projection_blend = 0.25
            nt.links.new(mp.outputs["Vector"], tex.inputs["Vector"])
            return tex

        diff_n = _make_img(layer["diff"], False, 120)
        col_out = diff_n.outputs["Color"]

        if "sat" in layer:
            sat_n = nt.nodes.new("ShaderNodeHueSaturation")
            sat_n.location = (loc_x + 310, loc_y + 120)
            sat_n.inputs["Saturation"].default_value = float(layer["sat"])
            sat_n.inputs["Value"].default_value = float(layer.get("val", 1.0))
            nt.links.new(col_out, sat_n.inputs["Color"])
            col_out = sat_n.outputs["Color"]

        tint = layer.get("tint")
        if tint is not None:
            hsv_mul = nt.nodes.new("ShaderNodeMix")
            hsv_mul.data_type = "RGBA"
            hsv_mul.blend_type = "MULTIPLY"
            hsv_mul.location = (loc_x + 430, loc_y + 120)
            hsv_mul.inputs["Factor"].default_value = 1.0
            hsv_mul.inputs[7].default_value = (float(tint[0]), float(tint[1]), float(tint[2]), 1.0)
            nt.links.new(col_out, hsv_mul.inputs[6])
            col_out = hsv_mul.outputs[2]

        nor_n = _make_img(layer["nor"], True, -110)

        rough_path = layer.get("rough") or layer.get("arm")
        r_tex = _make_img(rough_path, True, -340)
        if layer.get("arm") and not layer.get("rough"):
            sep = nt.nodes.new("ShaderNodeSeparateColor")
            sep.location = (loc_x + 430, loc_y - 340)
            nt.links.new(r_tex.outputs["Color"], sep.inputs["Color"])
            rough_out = sep.outputs["Green"]
        else:
            rough_out = r_tex.outputs["Color"]
        return col_out, nor_n.outputs["Color"], rough_out

    def build_terrain_material(spec: dict[str, Any]) -> Any:
        mat = bpy.data.materials.new("TerrainCyclesMat")
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()

        out = nt.nodes.new("ShaderNodeOutputMaterial")
        out.location = (1300, 0)
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        bsdf.location = (1020, 0)
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        tc = nt.nodes.new("ShaderNodeTexCoord")
        tc.location = (-1250, 0)
        span_xy = (float(spec["x_max"]) - float(spec["x_min"]), float(spec["y_max"]) - float(spec["y_min"]))

        splat_n = nt.nodes.new("ShaderNodeTexImage")
        splat_n.location = (-1000, -420)
        splat_n.image = load_img(spec["splat_rgb_path"], non_color=True)
        splat_n.extension = "EXTEND"
        nt.links.new(tc.outputs["UV"], splat_n.inputs["Vector"])
        splat_sep = nt.nodes.new("ShaderNodeSeparateColor")
        splat_sep.location = (-740, -420)
        nt.links.new(splat_n.outputs["Color"], splat_sep.inputs["Color"])

        det_n = nt.nodes.new("ShaderNodeTexImage")
        det_n.location = (-1000, -700)
        det_n.image = load_img(spec["detail_rgb_path"], non_color=True)
        det_n.extension = "EXTEND"
        nt.links.new(tc.outputs["UV"], det_n.inputs["Vector"])
        det_sep = nt.nodes.new("ShaderNodeSeparateColor")
        det_sep.location = (-740, -700)
        nt.links.new(det_n.outputs["Color"], det_sep.inputs["Color"])

        layers = spec["layers"]
        c_base, n_base, r_base = _add_uv_pbr_layer(nt, tc.outputs["UV"], span_xy, float(layers["base"]["tile_m"]), layers["base"], -980, 700)
        c_path, n_path, r_path = _add_uv_pbr_layer(nt, tc.outputs["UV"], span_xy, float(layers["path"]["tile_m"]), layers["path"], -980, 120)
        c_rock, n_rock, r_rock = _add_uv_pbr_layer(nt, tc.outputs["UV"], span_xy, float(layers["rock"]["tile_m"]), layers["rock"], -980, -140)

        def mix_col(fac_sock: Any, a_sock: Any, b_sock: Any, lx: float, ly: float) -> Any:
            m = nt.nodes.new("ShaderNodeMix")
            m.data_type = "RGBA"
            m.location = (lx, ly)
            nt.links.new(fac_sock, m.inputs["Factor"])
            nt.links.new(a_sock, m.inputs[6])
            nt.links.new(b_sock, m.inputs[7])
            return m.outputs[2]

        def mix_flt(fac_sock: Any, a_sock: Any, b_sock: Any, lx: float, ly: float) -> Any:
            m = nt.nodes.new("ShaderNodeMix")
            m.data_type = "FLOAT"
            m.location = (lx, ly)
            nt.links.new(fac_sock, m.inputs["Factor"])
            nt.links.new(a_sock, m.inputs[2])
            nt.links.new(b_sock, m.inputs[3])
            return m.outputs[0]

        # Blend base <-> path (splat.R) -> blend rock/scree (splat.G).
        c01 = mix_col(splat_sep.outputs["Red"], c_base, c_path, -220, 480)
        n01 = mix_col(splat_sep.outputs["Red"], n_base, n_path, -220, 260)
        r01 = mix_flt(splat_sep.outputs["Red"], r_base, r_path, -220, 40)

        col = mix_col(splat_sep.outputs["Green"], c01, c_rock, 20, 480)
        nor = mix_col(splat_sep.outputs["Green"], n01, n_rock, 20, 260)
        rgh = mix_flt(splat_sep.outputs["Green"], r01, r_rock, 20, 40)

        # Macro organic color variation via world noise to remove any large-scale tiling.
        macro_n = nt.nodes.new("ShaderNodeTexNoise")
        macro_n.location = (-220, 740)
        macro_n.inputs["Scale"].default_value = 0.28
        macro_n.inputs["Detail"].default_value = 4.0
        nt.links.new(tc.outputs["Object"], macro_n.inputs["Vector"])
        macro_ramp = nt.nodes.new("ShaderNodeMapRange")
        macro_ramp.location = (-20, 740)
        macro_ramp.inputs["From Min"].default_value = 0.25
        macro_ramp.inputs["From Max"].default_value = 0.75
        macro_ramp.inputs["To Min"].default_value = 0.85
        macro_ramp.inputs["To Max"].default_value = 1.15
        nt.links.new(macro_n.outputs["Fac"], macro_ramp.inputs["Value"])

        col_var = nt.nodes.new("ShaderNodeMix")
        col_var.data_type = "RGBA"
        col_var.blend_type = "MULTIPLY"
        col_var.location = (220, 620)
        col_var.inputs["Factor"].default_value = 0.72
        nt.links.new(col, col_var.inputs[6])
        nt.links.new(macro_ramp.outputs["Result"], col_var.inputs[7])
        col = col_var.outputs[2]

        # Snow crests if enabled.
        if layers.get("snow_z", 999.0) < 100.0:
            geom = nt.nodes.new("ShaderNodeNewGeometry")
            geom.location = (-20, 960)
            sep_p = nt.nodes.new("ShaderNodeSeparateXYZ")
            sep_p.location = (180, 960)
            nt.links.new(geom.outputs["Position"], sep_p.inputs["Vector"])
            snow_mr = nt.nodes.new("ShaderNodeMapRange")
            snow_mr.location = (380, 960)
            snow_mr.inputs["From Min"].default_value = float(layers["snow_z"])
            snow_mr.inputs["From Max"].default_value = float(layers["snow_z"]) + 2.8
            snow_mr.inputs["To Min"].default_value = 0.0
            snow_mr.inputs["To Max"].default_value = 0.72
            nt.links.new(sep_p.outputs["Z"], snow_mr.inputs["Value"])
            snow_m = nt.nodes.new("ShaderNodeMix")
            snow_m.data_type = "RGBA"
            snow_m.location = (440, 740)
            nt.links.new(snow_mr.outputs["Result"], snow_m.inputs["Factor"])
            nt.links.new(col, snow_m.inputs[6])
            snow_m.inputs[7].default_value = (0.78, 0.81, 0.85, 1.0)
            col = snow_m.outputs[2]

        # Multiply fine geometric/roadway detail mask (`detail.B`: ruts, slab joints, oil stains, flagstone seams).
        det_mul = nt.nodes.new("ShaderNodeMix")
        det_mul.data_type = "RGBA"
        det_mul.blend_type = "MULTIPLY"
        det_mul.location = (460, 480)
        det_mul.inputs["Factor"].default_value = 1.0
        nt.links.new(col, det_mul.inputs[6])
        nt.links.new(det_sep.outputs["Blue"], det_mul.inputs[7])
        col = det_mul.outputs[2]

        # Pit / trench dark earth (`detail.R`).
        pit_m = nt.nodes.new("ShaderNodeMix")
        pit_m.data_type = "RGBA"
        pit_m.location = (620, 480)
        nt.links.new(det_sep.outputs["Red"], pit_m.inputs["Factor"])
        nt.links.new(col, pit_m.inputs[6])
        pit_m.inputs[7].default_value = (0.045, 0.036, 0.028, 1.0)
        col = pit_m.outputs[2]

        # Hazard trench warning band (`detail.G` > 0 -> construction safety stripes).
        stripe_m = nt.nodes.new("ShaderNodeMix")
        stripe_m.data_type = "RGBA"
        stripe_m.location = (760, 480)
        nt.links.new(det_sep.outputs["Green"], stripe_m.inputs["Factor"])
        nt.links.new(col, stripe_m.inputs[6])
        stripe_m.inputs[7].default_value = (0.75, 0.44, 0.03, 1.0)
        col = stripe_m.outputs[2]

        # Physical wetness around puddles (`splat.B`): darker albedo, low roughness, strong clearcoat.
        wet_darken = nt.nodes.new("ShaderNodeMix")
        wet_darken.data_type = "RGBA"
        wet_darken.blend_type = "MULTIPLY"
        wet_darken.location = (880, 320)
        nt.links.new(splat_sep.outputs["Blue"], wet_darken.inputs["Factor"])
        nt.links.new(col, wet_darken.inputs[6])
        wet_darken.inputs[7].default_value = (0.42, 0.42, 0.44, 1.0)

        wet_rgh = nt.nodes.new("ShaderNodeMix")
        wet_rgh.data_type = "FLOAT"
        wet_rgh.location = (680, 40)
        nt.links.new(splat_sep.outputs["Blue"], wet_rgh.inputs["Factor"])
        nt.links.new(rgh, wet_rgh.inputs[2])
        wet_rgh.inputs[3].default_value = 0.08

        wet_coat = nt.nodes.new("ShaderNodeMath")
        wet_coat.operation = "MULTIPLY"
        wet_coat.location = (680, -140)
        nt.links.new(splat_sep.outputs["Blue"], wet_coat.inputs[0])
        wet_coat.inputs[1].default_value = 0.72

        nmap = nt.nodes.new("ShaderNodeNormalMap")
        nmap.location = (680, 200)
        nmap.inputs["Strength"].default_value = float(spec.get("normal_strength", 0.75))
        nt.links.new(nor, nmap.inputs["Color"])

        nt.links.new(wet_darken.outputs[2], bsdf.inputs["Base Color"])
        nt.links.new(wet_rgh.outputs[0], bsdf.inputs["Roughness"])
        nt.links.new(wet_coat.outputs["Value"], bsdf.inputs["Coat Weight"])
        nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
        return mat

    def build_water_material(water_cfg: dict[str, Any]) -> Any:
        mode = str(water_cfg.get("mode", "puddle"))
        mat = bpy.data.materials.new(f"RayTracedWaterMat_{mode}")
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()

        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")

        tc = nt.nodes.new("ShaderNodeTexCoord")
        if mode == "alpine_lake":
            base_c = water_cfg.get("base_color", [0.022, 0.165, 0.165])
            bsdf.inputs["Base Color"].default_value = (float(base_c[0]), float(base_c[1]), float(base_c[2]), 1.0)
            bsdf.inputs["Metallic"].default_value = 0.0
            bsdf.inputs["Roughness"].default_value = float(water_cfg.get("roughness", 0.036))
            bsdf.inputs["IOR"].default_value = float(water_cfg.get("ior", 1.333))
            if "Thin Wall" in bsdf.inputs:
                bsdf.inputs["Thin Wall"].default_value = True
            bsdf.inputs["Specular IOR Level"].default_value = float(water_cfg.get("specular", 0.58))
            bsdf.inputs["Transmission Weight"].default_value = float(water_cfg.get("transmission", 0.30))
            bsdf.inputs["Coat Weight"].default_value = 0.08
            swell_scale = float(water_cfg.get("swell_scale", 0.95))
            ripple_scale = float(water_cfg.get("ripple_scale", 11.0))
            bump_str = float(water_cfg.get("bump", 0.030))
            depth_n = nt.nodes.new("ShaderNodeTexNoise")
            depth_n.inputs["Scale"].default_value = 0.038
            depth_n.inputs["Detail"].default_value = 3.0
            nt.links.new(tc.outputs["Object"], depth_n.inputs["Vector"])
            col_mix = nt.nodes.new("ShaderNodeMix")
            col_mix.data_type = "RGBA"
            nt.links.new(depth_n.outputs["Fac"], col_mix.inputs["Factor"])
            col_mix.inputs[6].default_value = (float(base_c[0]), float(base_c[1]), float(base_c[2]), 1.0)
            col_mix.inputs[7].default_value = (0.012, 0.095, 0.125, 1.0)
            nt.links.new(col_mix.outputs[2], bsdf.inputs["Base Color"])
        else:
            is_flood = mode == "flood"
            swell_scale = float(water_cfg.get("swell_scale", 4.5))
            ripple_scale = float(water_cfg.get("ripple_scale", 24.0))
            bump_str = float(water_cfg.get("bump", 0.042 if is_flood else 0.038))
            bsdf.inputs["Metallic"].default_value = 0.0
            bsdf.inputs["Roughness"].default_value = float(water_cfg.get("roughness", 0.038 if is_flood else 0.016))
            if is_flood:
                bsdf.inputs["Base Color"].default_value = (0.14, 0.12, 0.09, 1.0)
                bsdf.inputs["IOR"].default_value = 1.333
                bsdf.inputs["Specular IOR Level"].default_value = 0.58
                bsdf.inputs["Coat Weight"].default_value = 0.0
            else:
                # LayerWeight facing->glancing sky-dome tint keeps shaded rainwater clearly sky-lit.
                lw = nt.nodes.new("ShaderNodeLayerWeight")
                lw.inputs["Blend"].default_value = 0.36
                w_mix = nt.nodes.new("ShaderNodeMix")
                w_mix.data_type = "RGBA"
                nt.links.new(lw.outputs["Facing"], w_mix.inputs["Factor"])
                w_mix.inputs[6].default_value = (0.11, 0.21, 0.30, 1.0)
                w_mix.inputs[7].default_value = (0.42, 0.58, 0.76, 1.0)
                nt.links.new(w_mix.outputs[2], bsdf.inputs["Base Color"])
                bsdf.inputs["IOR"].default_value = 1.50
                bsdf.inputs["Specular IOR Level"].default_value = 0.88
                bsdf.inputs["Coat Weight"].default_value = 0.65
                if "Coat Roughness" in bsdf.inputs:
                    bsdf.inputs["Coat Roughness"].default_value = 0.014
                if "Coat IOR" in bsdf.inputs:
                    bsdf.inputs["Coat IOR"].default_value = 1.52

        n_swell = nt.nodes.new("ShaderNodeTexNoise")
        n_swell.inputs["Scale"].default_value = swell_scale
        n_swell.inputs["Detail"].default_value = 4.0
        n_swell.inputs["Roughness"].default_value = 0.50
        nt.links.new(tc.outputs["Object"], n_swell.inputs["Vector"])

        n_cap = nt.nodes.new("ShaderNodeTexNoise")
        n_cap.inputs["Scale"].default_value = ripple_scale
        n_cap.inputs["Detail"].default_value = 5.0
        n_cap.inputs["Roughness"].default_value = 0.58
        nt.links.new(tc.outputs["Object"], n_cap.inputs["Vector"])

        mix_rip = nt.nodes.new("ShaderNodeMix")
        mix_rip.data_type = "FLOAT"
        mix_rip.inputs["Factor"].default_value = 0.35
        nt.links.new(n_swell.outputs["Fac"], mix_rip.inputs[2])
        nt.links.new(n_cap.outputs["Fac"], mix_rip.inputs[3])

        bump = nt.nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = bump_str
        bump.inputs["Distance"].default_value = 0.016
        nt.links.new(mix_rip.outputs[0], bump.inputs["Height"])
        nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

        if mode == "alpine_lake":
            nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
        else:
            is_flood = mode == "flood"
            # Physical Fresnel mix of clear/turbid transmission & rippled grazing sky reflection.
            tr = nt.nodes.new("ShaderNodeBsdfTransparent")
            tr.inputs["Color"].default_value = (0.44, 0.38, 0.28, 1.0) if is_flood else (0.46, 0.58, 0.68, 1.0)
            fres = nt.nodes.new("ShaderNodeFresnel")
            fres.inputs["IOR"].default_value = 1.333 if is_flood else 1.50
            nt.links.new(bump.outputs["Normal"], fres.inputs["Normal"])
            fr_mr = nt.nodes.new("ShaderNodeMapRange")
            fr_mr.inputs["To Min"].default_value = 0.36 if is_flood else 0.58
            fr_mr.inputs["To Max"].default_value = 0.96 if is_flood else 0.94
            nt.links.new(fres.outputs["Fac"], fr_mr.inputs["Value"])
            sh_mix = nt.nodes.new("ShaderNodeMixShader")
            nt.links.new(fr_mr.outputs["Result"], sh_mix.inputs["Fac"])
            nt.links.new(tr.outputs["BSDF"], sh_mix.inputs[1])
            nt.links.new(bsdf.outputs["BSDF"], sh_mix.inputs[2])
            nt.links.new(sh_mix.outputs["Shader"], out.inputs["Surface"])
        return mat

    def make_textured_mat(
        name: str,
        diff_path: str,
        *,
        nor_path: str | None = None,
        arm_path: str | None = None,
        roughness: float = 0.62,
        metallic: float = 0.0,
        coat: float = 0.0,
        sss: float = 0.0,
        moss_top: bool = False,
        value_scale: float = 1.0,
        sat_scale: float = 1.0,
        hue_shift: float = 0.5,
        translucent_weight: float = 0.0,
        translucent_tint: tuple[float, float, float] | None = None,
        random_hue_var: float = 0.0,
        random_val_var: float = 0.0,
        rock_detail: bool = False,
        ao_strength: float = 0.0,
    ) -> Any:
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Subsurface Weight"].default_value = sss
        surf_out = bsdf.outputs["BSDF"]

        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = load_img(diff_path, non_color=False)
        col_out = tex.outputs["Color"]

        if (
            abs(value_scale - 1.0) > 1e-3
            or abs(sat_scale - 1.0) > 1e-3
            or abs(hue_shift - 0.5) > 1e-3
            or random_hue_var > 1e-4
            or random_val_var > 1e-4
        ):
            hsv = nt.nodes.new("ShaderNodeHueSaturation")
            hsv.inputs["Hue"].default_value = hue_shift
            hsv.inputs["Saturation"].default_value = sat_scale
            hsv.inputs["Value"].default_value = value_scale
            nt.links.new(col_out, hsv.inputs["Color"])
            if random_hue_var > 1e-4 or random_val_var > 1e-4:
                obj_info = nt.nodes.new("ShaderNodeObjectInfo")
                if random_hue_var > 1e-4:
                    mr_h = nt.nodes.new("ShaderNodeMapRange")
                    mr_h.inputs["From Min"].default_value = 0.0
                    mr_h.inputs["From Max"].default_value = 1.0
                    mr_h.inputs["To Min"].default_value = max(0.0, hue_shift - random_hue_var)
                    mr_h.inputs["To Max"].default_value = min(1.0, hue_shift + random_hue_var)
                    nt.links.new(obj_info.outputs["Random"], mr_h.inputs["Value"])
                    nt.links.new(mr_h.outputs["Result"], hsv.inputs["Hue"])
                if random_val_var > 1e-4:
                    mr_v = nt.nodes.new("ShaderNodeMapRange")
                    mr_v.inputs["From Min"].default_value = 0.0
                    mr_v.inputs["From Max"].default_value = 1.0
                    mr_v.inputs["To Min"].default_value = max(0.1, value_scale * (1.0 - random_val_var))
                    mr_v.inputs["To Max"].default_value = value_scale * (1.0 + random_val_var)
                    nt.links.new(obj_info.outputs["Random"], mr_v.inputs["Value"])
                    nt.links.new(mr_v.outputs["Result"], hsv.inputs["Value"])
            col_out = hsv.outputs["Color"]

        if rock_detail:
            geom_r = nt.nodes.new("ShaderNodeNewGeometry")
            rn_mac = nt.nodes.new("ShaderNodeTexNoise")
            rn_mac.inputs["Scale"].default_value = 1.8
            rn_mac.inputs["Detail"].default_value = 5.0
            nt.links.new(geom_r.outputs["Position"], rn_mac.inputs["Vector"])
            mr_rcol = nt.nodes.new("ShaderNodeMapRange")
            mr_rcol.inputs["From Min"].default_value = 0.25
            mr_rcol.inputs["From Max"].default_value = 0.75
            mr_rcol.inputs["To Min"].default_value = 0.76
            mr_rcol.inputs["To Max"].default_value = 1.18
            nt.links.new(rn_mac.outputs["Fac"], mr_rcol.inputs["Value"])
            rm_col = nt.nodes.new("ShaderNodeMix")
            rm_col.data_type = "RGBA"
            rm_col.blend_type = "MULTIPLY"
            rm_col.inputs["Factor"].default_value = 0.85
            nt.links.new(col_out, rm_col.inputs[6])
            nt.links.new(mr_rcol.outputs["Result"], rm_col.inputs[7])
            col_out = rm_col.outputs[2]

            vor_rk = nt.nodes.new("ShaderNodeTexVoronoi")
            vor_rk.feature = "DISTANCE_TO_EDGE"
            vor_rk.inputs["Scale"].default_value = 2.4
            nt.links.new(geom_r.outputs["Position"], vor_rk.inputs["Vector"])
            mr_crv = nt.nodes.new("ShaderNodeMapRange")
            mr_crv.inputs["From Min"].default_value = 0.0
            mr_crv.inputs["From Max"].default_value = 0.14
            mr_crv.inputs["To Min"].default_value = 0.56
            mr_crv.inputs["To Max"].default_value = 1.0
            nt.links.new(vor_rk.outputs["Distance"], mr_crv.inputs["Value"])
            crv_mix = nt.nodes.new("ShaderNodeMix")
            crv_mix.data_type = "RGBA"
            crv_mix.blend_type = "MULTIPLY"
            crv_mix.inputs["Factor"].default_value = 0.75
            nt.links.new(col_out, crv_mix.inputs[6])
            nt.links.new(mr_crv.outputs["Result"], crv_mix.inputs[7])
            col_out = crv_mix.outputs[2]
        del ao_strength

        if moss_top:
            geom = nt.nodes.new("ShaderNodeNewGeometry")
            sep_n = nt.nodes.new("ShaderNodeSeparateXYZ")
            nt.links.new(geom.outputs["Normal"], sep_n.inputs["Vector"])
            moss_n = nt.nodes.new("ShaderNodeTexNoise")
            moss_n.inputs["Scale"].default_value = 3.8
            moss_n.inputs["Detail"].default_value = 5.0
            nt.links.new(geom.outputs["Position"], moss_n.inputs["Vector"])
            n_bump_z = nt.nodes.new("ShaderNodeMath")
            n_bump_z.operation = "MULTIPLY_ADD"
            n_bump_z.inputs[1].default_value = 0.28
            n_bump_z.inputs[2].default_value = -0.14
            nt.links.new(moss_n.outputs["Fac"], n_bump_z.inputs[0])
            nz_mod = nt.nodes.new("ShaderNodeMath")
            nz_mod.operation = "ADD"
            nt.links.new(sep_n.outputs["Z"], nz_mod.inputs[0])
            nt.links.new(n_bump_z.outputs["Value"], nz_mod.inputs[1])
            mr = nt.nodes.new("ShaderNodeMapRange")
            mr.inputs["From Min"].default_value = 0.64
            mr.inputs["From Max"].default_value = 0.90
            mr.inputs["To Min"].default_value = 0.0
            mr.inputs["To Max"].default_value = 0.48
            nt.links.new(nz_mod.outputs["Value"], mr.inputs["Value"])
            moss_m = nt.nodes.new("ShaderNodeMix")
            moss_m.data_type = "RGBA"
            nt.links.new(mr.outputs["Result"], moss_m.inputs["Factor"])
            nt.links.new(col_out, moss_m.inputs[6])
            moss_m.inputs[7].default_value = (0.11, 0.16, 0.045, 1.0)
            col_out = moss_m.outputs[2]

        nt.links.new(col_out, bsdf.inputs["Base Color"])

        if arm_path:
            arm_n = nt.nodes.new("ShaderNodeTexImage")
            arm_n.image = load_img(arm_path, non_color=True)
            sep_a = nt.nodes.new("ShaderNodeSeparateColor")
            nt.links.new(arm_n.outputs["Color"], sep_a.inputs["Color"])
            nt.links.new(sep_a.outputs["Green"], bsdf.inputs["Roughness"])

        nor_socket = None
        if nor_path:
            nor_n = nt.nodes.new("ShaderNodeTexImage")
            nor_n.image = load_img(nor_path, non_color=True)
            nmap = nt.nodes.new("ShaderNodeNormalMap")
            nmap.inputs["Strength"].default_value = 0.85 if rock_detail else 0.72
            nt.links.new(nor_n.outputs["Color"], nmap.inputs["Color"])
            nor_socket = nmap.outputs["Normal"]

        if rock_detail:
            geom_rk = nt.nodes.new("ShaderNodeNewGeometry")
            vor_rk = nt.nodes.new("ShaderNodeTexVoronoi")
            vor_rk.feature = "DISTANCE_TO_EDGE"
            vor_rk.inputs["Scale"].default_value = 2.4
            nt.links.new(geom_rk.outputs["Position"], vor_rk.inputs["Vector"])
            wav_rk = nt.nodes.new("ShaderNodeTexWave")
            wav_rk.wave_type = "BANDS"
            wav_rk.bands_direction = "Z"
            wav_rk.inputs["Scale"].default_value = 1.1
            wav_rk.inputs["Distortion"].default_value = 5.5
            wav_rk.inputs["Detail"].default_value = 6.0
            nt.links.new(geom_rk.outputs["Position"], wav_rk.inputs["Vector"])
            rk_h = nt.nodes.new("ShaderNodeMix")
            rk_h.data_type = "FLOAT"
            rk_h.inputs["Factor"].default_value = 0.45
            nt.links.new(vor_rk.outputs["Distance"], rk_h.inputs[2])
            nt.links.new(wav_rk.outputs["Fac"], rk_h.inputs[3])
            rk_bump = nt.nodes.new("ShaderNodeBump")
            rk_bump.inputs["Strength"].default_value = 0.34
            rk_bump.inputs["Distance"].default_value = 0.035
            nt.links.new(rk_h.outputs[0], rk_bump.inputs["Height"])
            if nor_socket is not None:
                nt.links.new(nor_socket, rk_bump.inputs["Normal"])
            nor_socket = rk_bump.outputs["Normal"]

        if nor_socket is not None:
            nt.links.new(nor_socket, bsdf.inputs["Normal"])

        if translucent_weight > 1e-4:
            tr_bsdf = nt.nodes.new("ShaderNodeBsdfTranslucent")
            if translucent_tint is not None:
                tr_mix = nt.nodes.new("ShaderNodeMix")
                tr_mix.data_type = "RGBA"
                tr_mix.blend_type = "MULTIPLY"
                tr_mix.inputs["Factor"].default_value = 1.0
                nt.links.new(col_out, tr_mix.inputs[6])
                tr_mix.inputs[7].default_value = (
                    float(translucent_tint[0]), float(translucent_tint[1]), float(translucent_tint[2]), 1.0,
                )
                nt.links.new(tr_mix.outputs[2], tr_bsdf.inputs["Color"])
            else:
                nt.links.new(col_out, tr_bsdf.inputs["Color"])
            if nor_socket is not None:
                nt.links.new(nor_socket, tr_bsdf.inputs["Normal"])
            sh_mix = nt.nodes.new("ShaderNodeMixShader")
            sh_mix.inputs["Fac"].default_value = float(translucent_weight)
            nt.links.new(surf_out, sh_mix.inputs[1])
            nt.links.new(tr_bsdf.outputs["BSDF"], sh_mix.inputs[2])
            surf_out = sh_mix.outputs["Shader"]

        nt.links.new(surf_out, out.inputs["Surface"])
        return mat

    def make_solid_mat(name: str, rgba: tuple[float, float, float, float], *, roughness: float = 0.5, metallic: float = 0.0, coat: float = 0.0, sss: float = 0.0) -> Any:
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        nt = mat.node_tree
        bsdf = nt.nodes["Principled BSDF"]
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Subsurface Weight"].default_value = sss
        return mat

    def import_obj_single_mesh(filepath: str, mat: Any, *, smooth: bool = True) -> Any:
        bpy.ops.wm.obj_import(filepath=filepath, forward_axis="Y", up_axis="Z")
        objs = list(bpy.context.selected_objects)
        if len(objs) > 1:
            bpy.context.view_layer.objects.active = objs[0]
            bpy.ops.object.join()
            ob = bpy.context.active_object
        else:
            ob = objs[0]
        me = ob.data
        if smooth and len(me.polygons) < 5000:
            bm = bmesh.new()
            bm.from_mesh(me)
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
            bm.to_mesh(me)
            bm.free()
        me.polygons.foreach_set("use_smooth", [smooth] * len(me.polygons))
        me.materials.clear()
        me.materials.append(mat)
        me.update()
        return ob

    def _write_rgba_png(out_path: Path, rgba: np.ndarray) -> None:
        h, w, _ = rgba.shape
        raw = b"".join(b"\x00" + rgba[y].tobytes() for y in range(h))

        def _chunk(tag: bytes, payload: bytes) -> bytes:
            return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)

        ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
        png = b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, level=6)) + _chunk(b"IEND", b"")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(png)

    def ensure_spruce_frond_textures(cache_dir: Path) -> tuple[str, str]:
        """Generate crisp 512x512 RGBA botanical pine/spruce spray cutouts with needle gaps."""
        spruce_p = cache_dir / "alps_spruce_frond_v2.png"
        pine_p = cache_dir / "alps_stone_pine_frond_v2.png"
        for out_p, seed, warm_tint in ((spruce_p, 101, False), (pine_p, 202, True)):
            if out_p.exists() and out_p.stat().st_size > 4096:
                continue
            H, W = 512, 512
            buf = np.zeros((H, W, 4), dtype=np.uint8)
            rng_f = np.random.default_rng(seed)

            def _paint_seg(x0: float, y0: float, x1: float, y1: float, r0: float, r1: float, c0: tuple[int, int, int], c1: tuple[int, int, int]) -> None:
                n_s = max(6, int(math.hypot(x1 - x0, y1 - y0) * 1.4))
                ts = np.linspace(0.0, 1.0, n_s)
                for t in ts:
                    cx = int(round(x0 + t * (x1 - x0)))
                    cy = int(round(y0 + t * (y1 - y0)))
                    rad = max(0.8, r0 * (1.0 - t) + r1 * t)
                    ir = int(math.ceil(rad))
                    y_a, y_b = max(0, cy - ir), min(H, cy + ir + 1)
                    x_a, x_b = max(0, cx - ir), min(W, cx + ir + 1)
                    if y_b <= y_a or x_b <= x_a:
                        continue
                    yy, xx = np.ogrid[y_a:y_b, x_a:x_b]
                    mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= rad * rad
                    col = (
                        int(c0[0] * (1.0 - t) + c1[0] * t),
                        int(c0[1] * (1.0 - t) + c1[1] * t),
                        int(c0[2] * (1.0 - t) + c1[2] * t),
                    )
                    sub = buf[y_a:y_b, x_a:x_b]
                    sub[mask, 0] = col[0]
                    sub[mask, 1] = col[1]
                    sub[mask, 2] = col[2]
                    sub[mask, 3] = 255

            # Build central twig + bilateral secondary shoots + dense needle fans (bottom V=0 -> top V=1).
            _paint_seg(256, 505, 256, 26, 5.2, 1.6, (88, 60, 36), (112, 78, 44))
            n_shoots = 16 if warm_tint else 18
            for si in range(n_shoots):
                tf = (si + 0.4) / n_shoots
                sy_r = 492.0 - tf * 432.0
                lat_len = (195.0 if warm_tint else 215.0) * math.sin(min(1.0, tf * 0.92 + 0.14) * 0.85 * math.pi * 0.55) * (1.08 - 0.72 * tf)
                for side in (-1.0, 1.0):
                    ang = math.radians(38.0 + float(rng_f.uniform(-8.0, 9.0))) * (1.0 - 0.35 * tf)
                    ex = 256.0 + side * lat_len * math.sin(ang)
                    ey = sy_r - lat_len * math.cos(ang)
                    _paint_seg(256.0, sy_r, ex, ey, 2.8, 0.9, (92, 64, 38), (118, 86, 48))
                    n_ndl = max(14, int(lat_len * 0.22))
                    for ni in range(n_ndl):
                        nt = float(rng_f.uniform(0.05, 0.99))
                        bx = 256.0 + nt * (ex - 256.0)
                        by = sy_r + nt * (ey - sy_r)
                        for nside in (-1.0, 1.0):
                            n_ang = side * (ang + nside * float(rng_f.uniform(0.32, 0.92)))
                            n_len = float(rng_f.uniform(16.0, 34.0)) * (1.10 - 0.42 * tf) * (1.0 - 0.28 * nt)
                            nx1 = bx + n_len * math.sin(n_ang)
                            ny1 = by - n_len * math.cos(n_ang)
                            g_base = int(rng_f.uniform(96, 152)) if not warm_tint else int(rng_f.uniform(110, 164))
                            r_base = int(g_base * (0.60 if warm_tint else 0.50))
                            b_base = int(g_base * (0.36 if warm_tint else 0.38))
                            g_tip = min(232, int(g_base * 1.46))
                            r_tip = min(215, int(g_tip * (0.74 if warm_tint else 0.60)))
                            b_tip = int(g_tip * 0.34)
                            _paint_seg(bx, by, nx1, ny1, 1.55, 0.65, (r_base, g_base, b_base), (r_tip, g_tip, b_tip))
            _write_rgba_png(out_p, buf[::-1].copy())
        return str(spruce_p), str(pine_p)

    def import_gltf_proto_meshes(
        filepath: str,
        *,
        is_botanical: bool = False,
        val_scale: float = 1.0,
        sat_scale: float = 1.0,
        translucent_w: float = 0.0,
    ) -> Any:
        """Import a PolyHaven glTF model, normalize origin to ground center, and harden shaders for RTX 5060."""
        before_objs = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=filepath)
        bpy.context.view_layer.update()
        new_objs = [o for o in bpy.data.objects if o not in before_objs]
        mesh_objs = [o for o in new_objs if o.type == "MESH" and len(o.data.vertices) > 0]
        if not mesh_objs:
            raise RuntimeError(f"glTF contained no mesh geometry: {filepath}")

        for mo in mesh_objs:
            mo.data = mo.data.copy()
            mw = mo.matrix_world.copy()
            mo.data.transform(mw)
            mo.parent = None
            mo.matrix_world.identity()

        bpy.ops.object.select_all(action="DESELECT")
        for mo in mesh_objs:
            mo.select_set(True)
        bpy.context.view_layer.objects.active = mesh_objs[0]
        if len(mesh_objs) > 1:
            bpy.ops.object.join()
        joined = bpy.context.view_layer.objects.active
        me = joined.data

        coords = np.empty(len(me.vertices) * 3, dtype=np.float32)
        me.vertices.foreach_get("co", coords)
        pts = coords.reshape(-1, 3)
        cx = 0.5 * (float(pts[:, 0].min()) + float(pts[:, 0].max()))
        cy = 0.5 * (float(pts[:, 1].min()) + float(pts[:, 1].max()))
        cz_min = float(pts[:, 2].min())
        me.transform(Matrix.Translation((-cx, -cy, -cz_min)))
        me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
        me.update()

        for mat in me.materials:
            if mat is None or not mat.use_nodes:
                continue
            nt = mat.node_tree
            # Strip any ShaderNodeAmbientOcclusion to avoid Blackwell SM 120 OptiX hangs.
            for nd in list(nt.nodes):
                if nd.bl_idname == "ShaderNodeAmbientOcclusion" or nd.type == "AMBIENT_OCCLUSION":
                    nt.nodes.remove(nd)
                elif nd.type == "TEX_IMAGE" and getattr(nd, "image", None) is not None:
                    try:
                        nd.image.alpha_mode = "STRAIGHT"
                    except Exception:
                        pass
            bsdf = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
            out_n = next((n for n in nt.nodes if n.type == "OUTPUT_MATERIAL"), None)
            if bsdf is not None and is_botanical and out_n is not None:
                if "Specular IOR Level" in bsdf.inputs:
                    bsdf.inputs["Specular IOR Level"].default_value = 0.30
                base_in = bsdf.inputs.get("Base Color")
                if base_in is not None:
                    hsv = nt.nodes.new("ShaderNodeHueSaturation")
                    hsv.inputs["Saturation"].default_value = float(sat_scale)
                    obj_info = nt.nodes.new("ShaderNodeObjectInfo")
                    mr_h = nt.nodes.new("ShaderNodeMapRange")
                    mr_h.inputs["To Min"].default_value = 0.476
                    mr_h.inputs["To Max"].default_value = 0.526
                    nt.links.new(obj_info.outputs["Random"], mr_h.inputs["Value"])
                    nt.links.new(mr_h.outputs["Result"], hsv.inputs["Hue"])
                    mr_v = nt.nodes.new("ShaderNodeMapRange")
                    mr_v.inputs["To Min"].default_value = float(val_scale) * 0.80
                    mr_v.inputs["To Max"].default_value = float(val_scale) * 1.24
                    nt.links.new(obj_info.outputs["Random"], mr_v.inputs["Value"])
                    nt.links.new(mr_v.outputs["Result"], hsv.inputs["Value"])
                    if base_in.links:
                        nt.links.new(base_in.links[0].from_socket, hsv.inputs["Color"])
                    else:
                        hsv.inputs["Color"].default_value = tuple(base_in.default_value)
                    nt.links.new(hsv.outputs["Color"], base_in)
                    if translucent_w > 1e-4:
                        alpha_in = bsdf.inputs.get("Alpha")
                        alpha_sock = alpha_in.links[0].from_socket if (alpha_in is not None and alpha_in.links) else None
                        if alpha_in is not None and alpha_sock is not None:
                            for lk in list(alpha_in.links):
                                nt.links.remove(lk)
                            alpha_in.default_value = 1.0
                        tr_b = nt.nodes.new("ShaderNodeBsdfTranslucent")
                        nt.links.new(hsv.outputs["Color"], tr_b.inputs["Color"])
                        sh_m = nt.nodes.new("ShaderNodeMixShader")
                        sh_m.inputs["Fac"].default_value = float(translucent_w)
                        nt.links.new(bsdf.outputs["BSDF"], sh_m.inputs[1])
                        nt.links.new(tr_b.outputs["BSDF"], sh_m.inputs[2])
                        surf_s = sh_m.outputs["Shader"]
                        if alpha_sock is not None:
                            tp_b = nt.nodes.new("ShaderNodeBsdfTransparent")
                            cut_m = nt.nodes.new("ShaderNodeMixShader")
                            nt.links.new(alpha_sock, cut_m.inputs["Fac"])
                            nt.links.new(tp_b.outputs["BSDF"], cut_m.inputs[1])
                            nt.links.new(surf_s, cut_m.inputs[2])
                            surf_s = cut_m.outputs["Shader"]
                        nt.links.new(surf_s, out_n.inputs["Surface"])

        for ob in new_objs:
            if ob.name in bpy.data.objects:
                bpy.data.objects.remove(ob, do_unlink=True)
        return me

    def build_alpine_conifer_proto(mat_bark: Any, mat_foliage: Any, seed: int = 1) -> Any:
        """Build a lush, tiered 3D evergreen spruce/pine prototype with real bark & 9 needle whorls."""
        rng = np.random.default_rng(seed)
        mesh = bpy.data.meshes.new(f"AlpineConifer_{seed}")
        bm = bmesh.new()

        # Tapered trunk.
        trunk_h = 6.2
        segs = 9
        rings = 7
        ring_verts = []
        for iz in range(rings + 1):
            t = iz / rings
            z = t * trunk_h
            rad = 0.20 * (1.0 - 0.82 * t)
            rv = []
            for j in range(segs):
                a = 2.0 * math.pi * j / segs
                rv.append(bm.verts.new((rad * math.cos(a), rad * math.sin(a), z)))
            ring_verts.append(rv)
        for iz in range(rings):
            for j in range(segs):
                jn = (j + 1) % segs
                f = bm.faces.new((ring_verts[iz][j], ring_verts[iz][jn], ring_verts[iz + 1][jn], ring_verts[iz + 1][j]))
                f.material_index = 0
                f.smooth = True

        # 9 whorls of thick evergreen boughs forming a natural jagged conifer silhouette.
        n_whorls = 9
        for wi in range(n_whorls):
            wt = wi / (n_whorls - 1)
            wz_base = 1.45 + wt * 4.35
            w_rad = (2.15 - 1.55 * (wt ** 0.85)) * float(rng.uniform(0.92, 1.08))
            n_boughs = max(5, 9 - wi // 2)
            base_ang = float(rng.uniform(0.0, 2.0 * math.pi))
            for bi in range(n_boughs):
                ang = base_ang + bi * (2.0 * math.pi / n_boughs) + float(rng.uniform(-0.18, 0.18))
                ca, sa = math.cos(ang), math.sin(ang)
                droop = -0.32 * (1.0 - 0.65 * wt)
                blen = w_rad * float(rng.uniform(0.85, 1.12))
                for sub_k, (frac, sub_off) in enumerate(((0.38, 0.0), (0.72, 0.12), (0.98, -0.08))):
                    cx = (blen * frac) * ca
                    cy = (blen * frac) * sa
                    cz = wz_base + droop * frac + sub_off
                    cr = (0.42 - 0.18 * wt) * (1.15 - 0.45 * frac)
                    n_lobe = 5
                    v_top = bm.verts.new((cx, cy, cz + cr * 0.62))
                    v_bot = bm.verts.new((cx, cy, cz - cr * 0.25))
                    rim = []
                    for k in range(n_lobe):
                        la = ang + k * (2.0 * math.pi / n_lobe) + sub_k * 0.4
                        rr = cr * (1.15 if k % 2 == 0 else 0.82)
                        rim.append(bm.verts.new((cx + rr * math.cos(la), cy + rr * math.sin(la), cz + cr * 0.05)))
                    for k in range(n_lobe):
                        kn = (k + 1) % n_lobe
                        for tri in ((v_top, rim[k], rim[kn]), (v_bot, rim[kn], rim[k])):
                            f = bm.faces.new(tri)
                            f.material_index = 1
                            f.smooth = True

        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(mat_bark)
        mesh.materials.append(mat_foliage)
        return mesh

    def build_alpine_spruce_proto(
        mat_bark: Any, mat_foliage: Any, seed: int = 1, *, pine_shape: bool = False
    ) -> Any:
        """Build a UV-mapped, alpha-cutout Swiss Alpine conifer with real sunlit needle-spray silhouettes."""
        rng = np.random.default_rng(seed)
        prefix = "AlpineStonePine" if pine_shape else "AlpineSpruce"
        mesh = bpy.data.meshes.new(f"{prefix}_{seed}")
        bm = bmesh.new()
        uv_layer = bm.loops.layers.uv.verify()

        trunk_h = 6.6 if pine_shape else 7.2
        segs = 7
        rings = 7
        ring_verts = []
        for iz in range(rings + 1):
            t = iz / rings
            z = -0.35 + t * (trunk_h + 0.35)
            rad = (0.20 if pine_shape else 0.18) * (1.0 - 0.84 * t)
            rv = []
            for j in range(segs):
                a = 2.0 * math.pi * j / segs
                rv.append(bm.verts.new((rad * math.cos(a), rad * math.sin(a), z)))
            ring_verts.append(rv)
        for iz in range(rings):
            for j in range(segs):
                jn = (j + 1) % segs
                f = bm.faces.new((ring_verts[iz][j], ring_verts[iz][jn], ring_verts[iz + 1][jn], ring_verts[iz + 1][j]))
                f.material_index = 0
                f.smooth = True

        n_whorls = 15 if pine_shape else 18
        crown_tilt = float(rng.uniform(0.80, 1.06))
        for wi in range(n_whorls):
            wt = wi / (n_whorls - 1)
            if pine_shape:
                wz_base = 1.55 + wt * 4.95
                w_rad = (1.72 + 0.65 * math.sin(math.pi * wt) - 0.85 * (wt ** 1.4)) * crown_tilt * float(rng.uniform(0.85, 1.15))
                droop = -0.16 + 0.30 * wt
            else:
                wz_base = 0.48 + wt * 6.50
                w_rad = (2.32 - 1.98 * (wt ** 0.78)) * crown_tilt * float(rng.uniform(0.86, 1.12))
                droop = -0.44 * (1.0 - 0.64 * wt)
            n_boughs = max(4, int(round((6.0 if pine_shape else 7.0) - 3.0 * wt)))
            base_ang = float(rng.uniform(0.0, 2.0 * math.pi))
            for bi in range(n_boughs):
                ang = base_ang + bi * (2.0 * math.pi / n_boughs) + float(rng.uniform(-0.24, 0.24))
                blen = w_rad * float(rng.uniform(0.86, 1.16))
                for _ck, (yaw_d, roll_rad, z_jit) in enumerate(((-0.14, 0.26, 0.03), (0.16, -0.28, -0.02))):
                    ang_s = ang + yaw_d * (1.0 if (bi % 2 == 0) else -1.0)
                    cs, ss = math.cos(ang_s), math.sin(ang_s)
                    s_nx, s_ny = -ss, cs
                    hw = blen * float(rng.uniform(0.52, 0.66)) * (1.04 - 0.22 * wt)
                    rz_h = hw * math.sin(roll_rad)
                    rx_h = hw * math.cos(roll_rad)
                    bx0, by0, bz0 = 0.08 * cs, 0.08 * ss, wz_base + z_jit
                    bx1, by1, bz1 = 0.52 * blen * cs, 0.52 * blen * ss, bz0 + 0.40 * droop
                    bx2, by2, bz2 = blen * cs, blen * ss, bz0 + droop + 0.05 * blen
                    v_l0 = bm.verts.new((bx0 + 0.22 * rx_h * s_nx, by0 + 0.22 * rx_h * s_ny, bz0 + 0.22 * rz_h))
                    v_r0 = bm.verts.new((bx0 - 0.22 * rx_h * s_nx, by0 - 0.22 * rx_h * s_ny, bz0 - 0.22 * rz_h))
                    v_l1 = bm.verts.new((bx1 + rx_h * s_nx, by1 + rx_h * s_ny, bz1 + rz_h))
                    v_r1 = bm.verts.new((bx1 - rx_h * s_nx, by1 - rx_h * s_ny, bz1 - rz_h))
                    v_l2 = bm.verts.new((bx2 + 0.85 * rx_h * s_nx, by2 + 0.85 * rx_h * s_ny, bz2 + 0.85 * rz_h))
                    v_r2 = bm.verts.new((bx2 - 0.85 * rx_h * s_nx, by2 - 0.85 * rx_h * s_ny, bz2 - 0.85 * rz_h))
                    for quad, uvs_q in (
                        ((v_l0, v_r0, v_r1, v_l1), ((0.2, 0.0), (0.8, 0.0), (0.95, 0.52), (0.05, 0.52))),
                        ((v_l1, v_r1, v_r2, v_l2), ((0.05, 0.52), (0.95, 0.52), (0.88, 1.0), (0.12, 1.0))),
                    ):
                        f = bm.faces.new(quad)
                        f.material_index = 1
                        f.smooth = True
                        for lp, uv_c in zip(f.loops, uvs_q):
                            lp[uv_layer].uv = uv_c

        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(mat_bark)
        mesh.materials.append(mat_foliage)
        return mesh

    def build_grass_tuft_proto(mat_grass: Any, seed: int = 1) -> Any:
        rng = np.random.default_rng(seed)
        mesh = bpy.data.meshes.new(f"GrassTuftProto_{seed}")
        bm = bmesh.new()
        n_blades = 12
        for _ in range(n_blades):
            ang = float(rng.uniform(0.0, 2.0 * math.pi))
            r0 = float(rng.uniform(0.0, 0.09))
            h = float(rng.uniform(0.065, 0.135))
            lean = float(rng.uniform(0.03, 0.085))
            bw = 0.0055
            bx, by = r0 * math.cos(ang), r0 * math.sin(ang)
            nx, ny = -math.sin(ang), math.cos(ang)
            v0 = bm.verts.new((bx - bw * nx, by - bw * ny, 0.0))
            v1 = bm.verts.new((bx + bw * nx, by + bw * ny, 0.0))
            mx, my = bx + 0.45 * lean * math.cos(ang), by + 0.45 * lean * math.sin(ang)
            v2 = bm.verts.new((mx - 0.55 * bw * nx, my - 0.55 * bw * ny, 0.55 * h))
            v3 = bm.verts.new((mx + 0.55 * bw * nx, my + 0.55 * bw * ny, 0.55 * h))
            tip = bm.verts.new((bx + lean * math.cos(ang), by + lean * math.sin(ang), h))
            for poly in ((v0, v1, v3, v2), (v2, v3, tip)):
                f = bm.faces.new(poly)
                f.smooth = True
        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(mat_grass)
        return mesh

    def z_interp(Z: np.ndarray, x_min: float, x_max: float, y_min: float, y_max: float, x: float, y: float) -> float:
        nrow, ncol = Z.shape
        u = float(np.clip((x - x_min) / (x_max - x_min), 0.0, 1.0)) * (ncol - 1)
        v = float(np.clip((y - y_min) / (y_max - y_min), 0.0, 1.0)) * (nrow - 1)
        j0 = min(ncol - 2, max(0, int(math.floor(u))))
        i0 = min(nrow - 2, max(0, int(math.floor(v))))
        du, dv = u - j0, v - i0
        return (
            (1.0 - dv) * ((1.0 - du) * float(Z[i0, j0]) + du * float(Z[i0, j0 + 1]))
            + dv * ((1.0 - du) * float(Z[i0 + 1, j0]) + du * float(Z[i0 + 1, j0 + 1]))
        )

    def build_alpine_meshes_and_mats(spec: dict[str, Any]) -> None:
        def _load_npz_mesh(npz_path: str, mesh_name: str, *, color_attrs: bool = False) -> Any:
            arrs = np.load(npz_path)
            verts = np.asarray(arrs["verts"], dtype=np.float32)
            faces = np.asarray(arrs["faces"], dtype=np.int32)
            me = bpy.data.meshes.new(mesh_name)
            me.from_pydata(verts.tolist(), [], faces.tolist())
            me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
            if color_attrs:
                for attr_name, key in (("SplatAttr", "splat_rgba"), ("DetailAttr", "detail_rgba")):
                    if key in arrs:
                        attr = me.color_attributes.new(name=attr_name, type="FLOAT_COLOR", domain="POINT")
                        flat = np.ascontiguousarray(arrs[key], dtype=np.float32).ravel()
                        attr.data.foreach_set("color", flat)
            me.update()
            return me

        def _mix_col(nt: Any, fac: Any, a: Any, b: Any, lx: float = 0.0, ly: float = 0.0, *, blend: str = "MIX") -> Any:
            m = nt.nodes.new("ShaderNodeMix")
            m.data_type = "RGBA"
            m.blend_type = blend
            m.location = (lx, ly)
            nt.links.new(fac, m.inputs["Factor"])
            if isinstance(a, tuple):
                m.inputs[6].default_value = a
            else:
                nt.links.new(a, m.inputs[6])
            if isinstance(b, tuple):
                m.inputs[7].default_value = b
            else:
                nt.links.new(b, m.inputs[7])
            return m.outputs[2]

        def _mix_flt(nt: Any, fac: Any, a: Any, b: Any, lx: float = 0.0, ly: float = 0.0) -> Any:
            m = nt.nodes.new("ShaderNodeMix")
            m.data_type = "FLOAT"
            m.location = (lx, ly)
            nt.links.new(fac, m.inputs["Factor"])
            if isinstance(a, (int, float)):
                m.inputs[2].default_value = float(a)
            else:
                nt.links.new(a, m.inputs[2])
            if isinstance(b, (int, float)):
                m.inputs[3].default_value = float(b)
            else:
                nt.links.new(b, m.inputs[3])
            return m.outputs[0]

        layers = spec["layers"]

        # 1) High-detail 2.2 km alpine switchback road corridor with vertex SplatAttr/DetailAttr.
        cor_me = _load_npz_mesh(spec["corridor_npz"], "AlpineCorridorMesh", color_attrs=True)
        cmat = bpy.data.materials.new("AlpineCorridorMat")
        cmat.use_nodes = True
        nt = cmat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        tc = nt.nodes.new("ShaderNodeTexCoord")
        splat_a = nt.nodes.new("ShaderNodeAttribute")
        splat_a.attribute_name = "SplatAttr"
        splat_sep = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(splat_a.outputs["Color"], splat_sep.inputs["Color"])

        det_a = nt.nodes.new("ShaderNodeAttribute")
        det_a.attribute_name = "DetailAttr"
        det_sep = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(det_a.outputs["Color"], det_sep.inputs["Color"])

        c_base, n_base, r_base = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["base"]["tile_m"]), layers["base"], -980, 680)
        c_path, n_path, r_path = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["path"]["tile_m"]), layers["path"], -980, 140)
        c_rock, n_rock, r_rock = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["rock"]["tile_m"]), layers["rock"], -980, -320, box_proj=True)

        path_fac = splat_sep.outputs["Red"]
        if spec.get("organic_path_edge"):
            # Perturb ONLY the transition border (`0 < Red < 1`) via 4 * r * (1 - r) so open grass & path core stay pure.
            one_minus = nt.nodes.new("ShaderNodeMath")
            one_minus.operation = "SUBTRACT"
            one_minus.inputs[0].default_value = 1.0
            nt.links.new(path_fac, one_minus.inputs[1])
            band_raw = nt.nodes.new("ShaderNodeMath")
            band_raw.operation = "MULTIPLY"
            nt.links.new(path_fac, band_raw.inputs[0])
            nt.links.new(one_minus.outputs["Value"], band_raw.inputs[1])
            band_env = nt.nodes.new("ShaderNodeMath")
            band_env.operation = "MULTIPLY"
            nt.links.new(band_raw.outputs["Value"], band_env.inputs[0])
            band_env.inputs[1].default_value = 4.0

            edge_n = nt.nodes.new("ShaderNodeTexNoise")
            edge_n.inputs["Scale"].default_value = 1.7
            edge_n.inputs["Detail"].default_value = 6.0
            edge_n.inputs["Roughness"].default_value = 0.62
            nt.links.new(tc.outputs["Object"], edge_n.inputs["Vector"])
            edge_mr = nt.nodes.new("ShaderNodeMapRange")
            edge_mr.inputs["From Min"].default_value = 0.28
            edge_mr.inputs["From Max"].default_value = 0.72
            edge_mr.inputs["To Min"].default_value = -0.85
            edge_mr.inputs["To Max"].default_value = 0.85
            nt.links.new(edge_n.outputs["Fac"], edge_mr.inputs["Value"])

            edge_jit = nt.nodes.new("ShaderNodeMath")
            edge_jit.operation = "MULTIPLY"
            nt.links.new(band_env.outputs["Value"], edge_jit.inputs[0])
            nt.links.new(edge_mr.outputs["Result"], edge_jit.inputs[1])

            edge_add = nt.nodes.new("ShaderNodeMath")
            edge_add.operation = "ADD"
            edge_add.use_clamp = True
            nt.links.new(path_fac, edge_add.inputs[0])
            nt.links.new(edge_jit.outputs["Value"], edge_add.inputs[1])
            path_fac = edge_add.outputs["Value"]

        c01 = _mix_col(nt, path_fac, c_base, c_path, -220, 480)
        n01 = _mix_col(nt, path_fac, n_base, n_path, -220, 260)
        r01 = _mix_flt(nt, path_fac, r_base, r_path, -220, 40)

        col = _mix_col(nt, splat_sep.outputs["Green"], c01, c_rock, 20, 480)
        nor = _mix_col(nt, splat_sep.outputs["Green"], n01, n_rock, 20, 260)
        rgh = _mix_flt(nt, splat_sep.outputs["Green"], r01, r_rock, 20, 40)

        if "cobble" in layers:
            c_cob, n_cob, r_cob = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["cobble"]["tile_m"]), layers["cobble"], -980, -760)
            col = _mix_col(nt, splat_a.outputs["Alpha"], col, c_cob, 110, 480)
            nor = _mix_col(nt, splat_a.outputs["Alpha"], nor, n_cob, 110, 260)
            rgh = _mix_flt(nt, splat_a.outputs["Alpha"], rgh, r_cob, 110, 40)

        if "forest" in layers:
            c_for, n_for, r_for = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["forest"]["tile_m"]), layers["forest"], -980, -1180)
            col = _mix_col(nt, det_a.outputs["Alpha"], col, c_for, 180, 480)
            nor = _mix_col(nt, det_a.outputs["Alpha"], nor, n_for, 180, 260)
            rgh = _mix_flt(nt, det_a.outputs["Alpha"], rgh, r_for, 180, 40)

        macro_n = nt.nodes.new("ShaderNodeTexNoise")
        macro_n.inputs["Scale"].default_value = 0.048
        macro_n.inputs["Detail"].default_value = 5.0
        macro_n.inputs["Roughness"].default_value = 0.60
        nt.links.new(tc.outputs["Object"], macro_n.inputs["Vector"])
        macro_warm = nt.nodes.new("ShaderNodeMix")
        macro_warm.data_type = "RGBA"
        nt.links.new(macro_n.outputs["Fac"], macro_warm.inputs["Factor"])
        macro_warm.inputs[6].default_value = (0.80, 0.92, 0.78, 1.0)
        macro_warm.inputs[7].default_value = (1.16, 1.06, 0.86, 1.0)

        col_var = nt.nodes.new("ShaderNodeMix")
        col_var.data_type = "RGBA"
        col_var.blend_type = "MULTIPLY"
        col_var.inputs["Factor"].default_value = 0.72
        nt.links.new(col, col_var.inputs[6])
        nt.links.new(macro_warm.outputs[2], col_var.inputs[7])
        col = col_var.outputs[2]

        # Crevice/rut darkening (`DetailAttr.Blue`).
        det_mul = nt.nodes.new("ShaderNodeMix")
        det_mul.data_type = "RGBA"
        det_mul.blend_type = "MULTIPLY"
        det_mul.inputs["Factor"].default_value = 1.0
        nt.links.new(col, det_mul.inputs[6])
        nt.links.new(det_sep.outputs["Blue"], det_mul.inputs[7])
        col = det_mul.outputs[2]

        # Washout crater dark rough earth (`DetailAttr.Red`).
        col = _mix_col(nt, det_sep.outputs["Red"], col, (0.048, 0.036, 0.025, 1.0), 540, 480)
        rgh = _mix_flt(nt, det_sep.outputs["Red"], rgh, 0.90, 540, 40)
        # High-altitude roadside snow frosting (`DetailAttr.Green`).
        col = _mix_col(nt, det_sep.outputs["Green"], col, (0.86, 0.90, 0.95, 1.0), 680, 480)
        rgh = _mix_flt(nt, det_sep.outputs["Green"], rgh, 0.42)

        # Noise-feathered wetness mud halo & puddle rim (`SplatAttr.Blue`), zero coat inside dry craters.
        wet_raw = splat_sep.outputs["Blue"]
        wet_n = nt.nodes.new("ShaderNodeTexNoise")
        wet_n.inputs["Scale"].default_value = 3.2
        wet_n.inputs["Detail"].default_value = 5.0
        nt.links.new(tc.outputs["Object"], wet_n.inputs["Vector"])
        wet_1m = nt.nodes.new("ShaderNodeMath")
        wet_1m.operation = "SUBTRACT"
        wet_1m.inputs[0].default_value = 1.0
        nt.links.new(wet_raw, wet_1m.inputs[1])
        wet_band = nt.nodes.new("ShaderNodeMath")
        wet_band.operation = "MULTIPLY"
        nt.links.new(wet_raw, wet_band.inputs[0])
        nt.links.new(wet_1m.outputs["Value"], wet_band.inputs[1])
        wet_mr = nt.nodes.new("ShaderNodeMapRange")
        wet_mr.inputs["From Min"].default_value = 0.28
        wet_mr.inputs["From Max"].default_value = 0.72
        wet_mr.inputs["To Min"].default_value = -1.6
        wet_mr.inputs["To Max"].default_value = 1.4
        nt.links.new(wet_n.outputs["Fac"], wet_mr.inputs["Value"])
        wet_jit = nt.nodes.new("ShaderNodeMath")
        wet_jit.operation = "MULTIPLY"
        nt.links.new(wet_band.outputs["Value"], wet_jit.inputs[0])
        nt.links.new(wet_mr.outputs["Result"], wet_jit.inputs[1])
        wet_fac_node = nt.nodes.new("ShaderNodeMath")
        wet_fac_node.operation = "ADD"
        wet_fac_node.use_clamp = True
        nt.links.new(wet_raw, wet_fac_node.inputs[0])
        nt.links.new(wet_jit.outputs["Value"], wet_fac_node.inputs[1])
        wet_fac = wet_fac_node.outputs["Value"]

        if "mud" in layers:
            c_mud, n_mud, r_mud = _add_uv_pbr_layer(nt, tc.outputs["Object"], None, float(layers["mud"]["tile_m"]), layers["mud"], -980, -1580)
            col = _mix_col(nt, wet_fac, col, c_mud, 620, 320)
            nor = _mix_col(nt, wet_fac, nor, n_mud, 620, 180)
            rgh = _mix_flt(nt, wet_fac, rgh, r_mud, 620, 60)

        wet_dk = nt.nodes.new("ShaderNodeMix")
        wet_dk.data_type = "RGBA"
        wet_dk.blend_type = "MULTIPLY"
        nt.links.new(wet_fac, wet_dk.inputs["Factor"])
        nt.links.new(col, wet_dk.inputs[6])
        wet_dk.inputs[7].default_value = (0.40, 0.37, 0.34, 1.0)
        col = wet_dk.outputs[2]
        rgh = _mix_flt(nt, wet_fac, rgh, 0.22, 760, 40)

        wet_coat_raw = nt.nodes.new("ShaderNodeMath")
        wet_coat_raw.operation = "MULTIPLY"
        nt.links.new(wet_fac, wet_coat_raw.inputs[0])
        wet_coat_raw.inputs[1].default_value = 0.24
        pit_inv = nt.nodes.new("ShaderNodeMapRange")
        pit_inv.inputs["From Min"].default_value = 0.0
        pit_inv.inputs["From Max"].default_value = 1.0
        pit_inv.inputs["To Min"].default_value = 1.0
        pit_inv.inputs["To Max"].default_value = 0.0
        nt.links.new(det_sep.outputs["Red"], pit_inv.inputs["Value"])
        wet_coat = nt.nodes.new("ShaderNodeMath")
        wet_coat.operation = "MULTIPLY"
        nt.links.new(wet_coat_raw.outputs["Value"], wet_coat.inputs[0])
        nt.links.new(pit_inv.outputs["Result"], wet_coat.inputs[1])

        nmap = nt.nodes.new("ShaderNodeNormalMap")
        nmap.inputs["Strength"].default_value = float(spec.get("normal_strength", 0.78))
        nt.links.new(nor, nmap.inputs["Color"])
        nor_socket = nmap.outputs["Normal"]
        if spec.get("micro_pebble_bump"):
            vor = nt.nodes.new("ShaderNodeTexVoronoi")
            vor.feature = "F1"
            vor.inputs["Scale"].default_value = float(spec.get("pebble_scale", 20.0))
            nt.links.new(tc.outputs["Object"], vor.inputs["Vector"])
            # Gate pebble micro-bump to gravel path + cobble zones so grass stays natural.
            pb_zone = nt.nodes.new("ShaderNodeMath")
            pb_zone.operation = "MAXIMUM"
            nt.links.new(path_fac, pb_zone.inputs[0])
            nt.links.new(splat_a.outputs["Alpha"], pb_zone.inputs[1])
            pb_str = nt.nodes.new("ShaderNodeMath")
            pb_str.operation = "MULTIPLY"
            nt.links.new(pb_zone.outputs["Value"], pb_str.inputs[0])
            pb_str.inputs[1].default_value = float(spec.get("pebble_bump_strength", 0.34))

            pb_bump = nt.nodes.new("ShaderNodeBump")
            pb_bump.invert = True
            nt.links.new(pb_str.outputs["Value"], pb_bump.inputs["Strength"])
            pb_bump.inputs["Distance"].default_value = 0.024
            nt.links.new(vor.outputs["Distance"], pb_bump.inputs["Height"])
            nt.links.new(nor_socket, pb_bump.inputs["Normal"])
            nor_socket = pb_bump.outputs["Normal"]

        nt.links.new(col, bsdf.inputs["Base Color"])
        nt.links.new(rgh, bsdf.inputs["Roughness"])
        nt.links.new(wet_coat.outputs["Value"], bsdf.inputs["Coat Weight"])
        bsdf.inputs["Coat Roughness"].default_value = 0.22
        nt.links.new(nor_socket, bsdf.inputs["Normal"])
        cor_me.materials.append(cmat)
        cor_ob = bpy.data.objects.new("AlpineCorridor", cor_me)
        bpy.context.collection.objects.link(cor_ob)

        # 2) Macro alpine massif with dual-scale pasture/cliff strata, glacier snow SSS & altitude aerial haze.
        if spec.get("backdrop_npz"):
            bd_me = _load_npz_mesh(spec["backdrop_npz"], "AlpineBackdropMesh", color_attrs=False)
            bmat = bpy.data.materials.new("AlpineBackdropMat")
            bmat.use_nodes = True
            bnt = bmat.node_tree
            bnt.nodes.clear()
            b_out = bnt.nodes.new("ShaderNodeOutputMaterial")
            b_bsdf = bnt.nodes.new("ShaderNodeBsdfPrincipled")
            b_bsdf.inputs["Subsurface Scale"].default_value = 0.08
            if "Subsurface Radius" in b_bsdf.inputs:
                b_bsdf.inputs["Subsurface Radius"].default_value = (0.45, 0.65, 0.95)
            bnt.links.new(b_bsdf.outputs["BSDF"], b_out.inputs["Surface"])

            b_tc = bnt.nodes.new("ShaderNodeTexCoord")
            b_geom = bnt.nodes.new("ShaderNodeNewGeometry")
            sep_n = bnt.nodes.new("ShaderNodeSeparateXYZ")
            bnt.links.new(b_geom.outputs["Normal"], sep_n.inputs["Vector"])
            sep_p = bnt.nodes.new("ShaderNodeSeparateXYZ")
            bnt.links.new(b_geom.outputs["Position"], sep_p.inputs["Vector"])

            def _add_dual_scale_pbr_layer(layer_spec: dict[str, Any], lx: float, ly: float, rot_deg: float = 37.0, scale_mult: float = 2.35) -> tuple[Any, Any, Any]:
                tm = float(layer_spec["tile_m"])
                c1, n1, r1 = _add_uv_pbr_layer(bnt, b_tc.outputs["Object"], None, tm, layer_spec, lx, ly, box_proj=True)
                c2, n2, r2 = _add_uv_pbr_layer(bnt, b_tc.outputs["Object"], None, tm * scale_mult, layer_spec, lx, ly - 240, box_proj=True, rot_z_deg=rot_deg, offset_xy=(0.37, 0.61))
                mix_n = bnt.nodes.new("ShaderNodeTexNoise")
                mix_n.inputs["Scale"].default_value = 0.014
                mix_n.inputs["Detail"].default_value = 4.0
                bnt.links.new(b_geom.outputs["Position"], mix_n.inputs["Vector"])
                mix_r = bnt.nodes.new("ShaderNodeMapRange")
                mix_r.inputs["From Min"].default_value = 0.25
                mix_r.inputs["From Max"].default_value = 0.75
                mix_r.inputs["To Min"].default_value = 0.0
                mix_r.inputs["To Max"].default_value = 1.0
                bnt.links.new(mix_n.outputs["Fac"], mix_r.inputs["Value"])
                mf = mix_r.outputs["Result"]
                return _mix_col(bnt, mf, c1, c2, lx + 640, ly), _mix_col(bnt, mf, n1, n2, lx + 640, ly - 120), _mix_flt(bnt, mf, r1, r2, lx + 640, ly - 240)

            bd_layers = spec.get("backdrop_layers", {})
            b_grass_spec = bd_layers.get("forest", {**layers["base"], "tile_m": 18.0, "tint": [0.48, 0.62, 0.42]})
            b_cliff_spec = bd_layers.get("cliff", {**layers["rock"], "tile_m": 22.0, "tint": [0.92, 0.90, 0.88]})
            bc_f, bn_f, br_f = _add_dual_scale_pbr_layer(b_grass_spec, -1100, 480)
            bc_r, bn_r, br_r = _add_dual_scale_pbr_layer(b_cliff_spec, -1100, -180, rot_deg=29.0, scale_mult=2.25)

            # Rich alpine pasture mottling (lush emerald-olive Swiss pastures, breaking hillside uniformity).
            bd_mottle_n = bnt.nodes.new("ShaderNodeTexNoise")
            bd_mottle_n.inputs["Scale"].default_value = 0.022
            bd_mottle_n.inputs["Detail"].default_value = 6.0
            bd_mottle_n.inputs["Roughness"].default_value = 0.65
            bnt.links.new(b_geom.outputs["Position"], bd_mottle_n.inputs["Vector"])
            bd_tint_m = bnt.nodes.new("ShaderNodeMix")
            bd_tint_m.data_type = "RGBA"
            bnt.links.new(bd_mottle_n.outputs["Fac"], bd_tint_m.inputs["Factor"])
            bd_tint_m.inputs[6].default_value = (0.58, 0.86, 0.54, 1.0)
            bd_tint_m.inputs[7].default_value = (1.02, 1.00, 0.68, 1.0)
            bc_f_var = bnt.nodes.new("ShaderNodeMix")
            bc_f_var.data_type = "RGBA"
            bc_f_var.blend_type = "MULTIPLY"
            bc_f_var.inputs["Factor"].default_value = 0.85
            bnt.links.new(bc_f, bc_f_var.inputs[6])
            bnt.links.new(bd_tint_m.outputs[2], bc_f_var.inputs[7])
            bc_f = bc_f_var.outputs[2]

            # Geological granite cliff strata bands along tilted elevation (`Wave` + `Noise`).
            str_wave = bnt.nodes.new("ShaderNodeTexWave")
            str_wave.wave_type = "BANDS"
            str_wave.bands_direction = "DIAGONAL"
            str_wave.inputs["Scale"].default_value = 0.045
            str_wave.inputs["Distortion"].default_value = 5.2
            str_wave.inputs["Detail"].default_value = 6.0
            bnt.links.new(b_geom.outputs["Position"], str_wave.inputs["Vector"])
            str_mr = bnt.nodes.new("ShaderNodeMapRange")
            str_mr.inputs["To Min"].default_value = 0.74
            str_mr.inputs["To Max"].default_value = 1.16
            bnt.links.new(str_wave.outputs["Fac"], str_mr.inputs["Value"])
            bc_r_st = bnt.nodes.new("ShaderNodeMix")
            bc_r_st.data_type = "RGBA"
            bc_r_st.blend_type = "MULTIPLY"
            bc_r_st.inputs["Factor"].default_value = 0.75
            bnt.links.new(bc_r, bc_r_st.inputs[6])
            bnt.links.new(str_mr.outputs["Result"], bc_r_st.inputs[7])
            bc_r = bc_r_st.outputs[2]

            # Noise-perturbed slope & treeline transitions so rocky limestone seams slice naturally through green hills.
            slp_n = bnt.nodes.new("ShaderNodeTexNoise")
            slp_n.inputs["Scale"].default_value = 0.026
            slp_n.inputs["Detail"].default_value = 5.0
            bnt.links.new(b_geom.outputs["Position"], slp_n.inputs["Vector"])
            slp_off = bnt.nodes.new("ShaderNodeMath")
            slp_off.operation = "MULTIPLY_ADD"
            slp_off.inputs[1].default_value = 0.16
            slp_off.inputs[2].default_value = -0.08
            bnt.links.new(slp_n.outputs["Fac"], slp_off.inputs[0])
            nz_warp = bnt.nodes.new("ShaderNodeMath")
            nz_warp.operation = "ADD"
            bnt.links.new(sep_n.outputs["Z"], nz_warp.inputs[0])
            bnt.links.new(slp_off.outputs["Value"], nz_warp.inputs[1])

            slope_mr = bnt.nodes.new("ShaderNodeMapRange")
            slope_mr.inputs["From Min"].default_value = 0.58
            slope_mr.inputs["From Max"].default_value = 0.76
            slope_mr.inputs["To Min"].default_value = 1.0
            slope_mr.inputs["To Max"].default_value = 0.0
            bnt.links.new(nz_warp.outputs["Value"], slope_mr.inputs["Value"])

            tl_z = float(layers.get("treeline_z", 90.0))
            tree_mr = bnt.nodes.new("ShaderNodeMapRange")
            tree_mr.inputs["From Min"].default_value = tl_z - 20.0
            tree_mr.inputs["From Max"].default_value = tl_z + 24.0
            tree_mr.inputs["To Min"].default_value = 0.0
            tree_mr.inputs["To Max"].default_value = 1.0
            bnt.links.new(sep_p.outputs["Z"], tree_mr.inputs["Value"])

            rock_fac = bnt.nodes.new("ShaderNodeMath")
            rock_fac.operation = "MAXIMUM"
            bnt.links.new(slope_mr.outputs["Result"], rock_fac.inputs[0])
            bnt.links.new(tree_mr.outputs["Result"], rock_fac.inputs[1])

            b_col = _mix_col(bnt, rock_fac.outputs["Value"], bc_f, bc_r, -100, 320)
            b_nor = _mix_col(bnt, rock_fac.outputs["Value"], bn_f, bn_r, -100, 120)
            b_rgh = _mix_flt(bnt, rock_fac.outputs["Value"], br_f, br_r, -100, -80)

            # Procedural macro granite cliff-crag Voronoi fissures & noise (zero raytrace overhead).
            crag_n = bnt.nodes.new("ShaderNodeTexNoise")
            crag_n.inputs["Scale"].default_value = 0.088
            crag_n.inputs["Detail"].default_value = 11.0
            crag_n.inputs["Roughness"].default_value = 0.72
            bnt.links.new(b_geom.outputs["Position"], crag_n.inputs["Vector"])

            crag_vor = bnt.nodes.new("ShaderNodeTexVoronoi")
            crag_vor.feature = "DISTANCE_TO_EDGE"
            crag_vor.inputs["Scale"].default_value = 0.052
            bnt.links.new(b_geom.outputs["Position"], crag_vor.inputs["Vector"])

            crv_bd_mr = bnt.nodes.new("ShaderNodeMapRange")
            crv_bd_mr.inputs["From Min"].default_value = 0.0
            crv_bd_mr.inputs["From Max"].default_value = 0.16
            crv_bd_mr.inputs["To Min"].default_value = 0.56
            crv_bd_mr.inputs["To Max"].default_value = 1.0
            bnt.links.new(crag_vor.outputs["Distance"], crv_bd_mr.inputs["Value"])
            bd_crv_mix = bnt.nodes.new("ShaderNodeMix")
            bd_crv_mix.data_type = "RGBA"
            bd_crv_mix.blend_type = "MULTIPLY"
            bd_crv_mix.inputs["Factor"].default_value = 0.74
            bnt.links.new(b_col, bd_crv_mix.inputs[6])
            bnt.links.new(crv_bd_mr.outputs["Result"], bd_crv_mix.inputs[7])
            b_col = bd_crv_mix.outputs[2]

            # Glacial snowpack gated sharply by slope & couloir fissures so steep crags stay rocky.
            snow_noise = bnt.nodes.new("ShaderNodeTexNoise")
            snow_noise.inputs["Scale"].default_value = 0.082
            snow_noise.inputs["Detail"].default_value = 12.0
            snow_noise.inputs["Roughness"].default_value = 0.72
            bnt.links.new(b_geom.outputs["Position"], snow_noise.inputs["Vector"])

            snow_jit = bnt.nodes.new("ShaderNodeMath")
            snow_jit.operation = "MULTIPLY_ADD"
            snow_jit.inputs[1].default_value = 34.0
            snow_jit.inputs[2].default_value = -17.0
            bnt.links.new(snow_noise.outputs["Fac"], snow_jit.inputs[0])

            snow_z_eff = bnt.nodes.new("ShaderNodeMath")
            snow_z_eff.operation = "ADD"
            bnt.links.new(sep_p.outputs["Z"], snow_z_eff.inputs[0])
            bnt.links.new(snow_jit.outputs["Value"], snow_z_eff.inputs[1])

            snow_alt = bnt.nodes.new("ShaderNodeMapRange")
            snow_alt.inputs["From Min"].default_value = float(layers.get("snow_z", 132.0))
            snow_alt.inputs["From Max"].default_value = float(layers.get("snow_z", 132.0)) + float(layers.get("snow_band_m", 26.0))
            snow_alt.inputs["To Min"].default_value = 0.0
            snow_alt.inputs["To Max"].default_value = 1.0
            bnt.links.new(snow_z_eff.outputs["Value"], snow_alt.inputs["Value"])

            snow_slope = bnt.nodes.new("ShaderNodeMapRange")
            snow_slope.inputs["From Min"].default_value = float(layers.get("snow_slope_min", 0.54))
            snow_slope.inputs["From Max"].default_value = float(layers.get("snow_slope_max", 0.72))
            snow_slope.inputs["To Min"].default_value = 0.0
            snow_slope.inputs["To Max"].default_value = 1.0
            bnt.links.new(sep_n.outputs["Z"], snow_slope.inputs["Value"])

            snow_mul = bnt.nodes.new("ShaderNodeMath")
            snow_mul.operation = "MULTIPLY"
            bnt.links.new(snow_alt.outputs["Result"], snow_mul.inputs[0])
            bnt.links.new(snow_slope.outputs["Result"], snow_mul.inputs[1])

            ice_fac = bnt.nodes.new("ShaderNodeMapRange")
            ice_fac.inputs["From Min"].default_value = 0.35
            ice_fac.inputs["From Max"].default_value = 0.72
            ice_fac.inputs["To Min"].default_value = 0.0
            ice_fac.inputs["To Max"].default_value = 1.0
            bnt.links.new(snow_noise.outputs["Fac"], ice_fac.inputs["Value"])
            ice_col = _mix_col(bnt, ice_fac.outputs["Result"], (0.76, 0.86, 0.98, 1.0), (0.94, 0.96, 1.00, 1.0), 210, 440)
            b_col = _mix_col(bnt, snow_mul.outputs["Value"], b_col, ice_col, 280, 320)
            b_rgh = _mix_flt(bnt, snow_mul.outputs["Value"], b_rgh, 0.38, 280, -80)
            sss_w = bnt.nodes.new("ShaderNodeMath")
            sss_w.operation = "MULTIPLY"
            bnt.links.new(snow_mul.outputs["Value"], sss_w.inputs[0])
            sss_w.inputs[1].default_value = 0.24
            bnt.links.new(sss_w.outputs["Value"], b_bsdf.inputs["Subsurface Weight"])

            # Altitude-aware alpine aerial perspective (rich hazy valley depth, luminous sunlit snow crests).
            cam_d = bnt.nodes.new("ShaderNodeCameraData")
            mist_mr = bnt.nodes.new("ShaderNodeMapRange")
            mist_mr.inputs["From Min"].default_value = float(bd_layers.get("mist_start", b_grass_spec.get("mist_start", 320.0)))
            mist_mr.inputs["From Max"].default_value = 2200.0
            mist_mr.inputs["To Min"].default_value = 0.0
            mist_mr.inputs["To Max"].default_value = float(bd_layers.get("mist_max", b_grass_spec.get("mist_max", 0.42)))
            bnt.links.new(cam_d.outputs["View Z Depth"], mist_mr.inputs["Value"])
            alt_atten = bnt.nodes.new("ShaderNodeMapRange")
            alt_atten.inputs["From Min"].default_value = 35.0
            alt_atten.inputs["From Max"].default_value = 280.0
            alt_atten.inputs["To Min"].default_value = 1.0
            alt_atten.inputs["To Max"].default_value = 0.58
            bnt.links.new(sep_p.outputs["Z"], alt_atten.inputs["Value"])
            mist_eff = bnt.nodes.new("ShaderNodeMath")
            mist_eff.operation = "MULTIPLY"
            bnt.links.new(mist_mr.outputs["Result"], mist_eff.inputs[0])
            bnt.links.new(alt_atten.outputs["Result"], mist_eff.inputs[1])
            b_col = _mix_col(bnt, mist_eff.outputs["Value"], b_col, (0.58, 0.74, 0.90, 1.0), 520, 320)

            b_nmap = bnt.nodes.new("ShaderNodeNormalMap")
            b_nmap.inputs["Strength"].default_value = 0.76
            bnt.links.new(b_nor, b_nmap.inputs["Color"])

            crag_mix = bnt.nodes.new("ShaderNodeMix")
            crag_mix.data_type = "FLOAT"
            crag_mix.location = (400, -240)
            crag_mix.inputs["Factor"].default_value = 0.38
            bnt.links.new(crag_n.outputs["Fac"], crag_mix.inputs[2])
            bnt.links.new(crag_vor.outputs["Distance"], crag_mix.inputs[3])
            crag_h = crag_mix.outputs[0]

            snow_inv = bnt.nodes.new("ShaderNodeMapRange")
            snow_inv.inputs["From Min"].default_value = 0.0
            snow_inv.inputs["From Max"].default_value = 1.0
            snow_inv.inputs["To Min"].default_value = 1.0
            snow_inv.inputs["To Max"].default_value = 0.20
            bnt.links.new(snow_mul.outputs["Value"], snow_inv.inputs["Value"])

            crag_w1 = bnt.nodes.new("ShaderNodeMath")
            crag_w1.operation = "MULTIPLY"
            bnt.links.new(rock_fac.outputs["Value"], crag_w1.inputs[0])
            bnt.links.new(snow_inv.outputs["Result"], crag_w1.inputs[1])

            crag_str = bnt.nodes.new("ShaderNodeMath")
            crag_str.operation = "MULTIPLY"
            bnt.links.new(crag_w1.outputs["Value"], crag_str.inputs[0])
            crag_str.inputs[1].default_value = float(bd_layers.get("crag_bump_strength", 1.35))

            crag_bump = bnt.nodes.new("ShaderNodeBump")
            crag_bump.inputs["Distance"].default_value = 10.0
            bnt.links.new(crag_str.outputs["Value"], crag_bump.inputs["Strength"])
            bnt.links.new(crag_h, crag_bump.inputs["Height"])
            bnt.links.new(b_nmap.outputs["Normal"], crag_bump.inputs["Normal"])

            bnt.links.new(b_col, b_bsdf.inputs["Base Color"])
            bnt.links.new(b_rgh, b_bsdf.inputs["Roughness"])
            bnt.links.new(crag_bump.outputs["Normal"], b_bsdf.inputs["Normal"])
            bd_me.materials.append(bmat)
            bd_ob = bpy.data.objects.new("AlpineBackdrop", bd_me)
            bpy.context.collection.objects.link(bd_ob)

    def build_robot_and_ribbons(
        mesh_dir: str,
        clip_end: float = 400.0,
        *,
        ribbon_scale: float = 1.0,
        ribbon_emission: float = 1.6,
    ) -> None:
        def _make_robot_mat(name: str, rgba: tuple[float, float, float, float], *, roughness: float, metallic: float, coat: float = 0.0, bump_str: float = 0.03) -> Any:
            mat = make_solid_mat(name, rgba, roughness=roughness, metallic=metallic, coat=coat)
            if bump_str > 1e-4:
                rnt = mat.node_tree
                r_bsdf = rnt.nodes["Principled BSDF"]
                rtc = rnt.nodes.new("ShaderNodeTexCoord")
                rn = rnt.nodes.new("ShaderNodeTexNoise")
                rn.inputs["Scale"].default_value = 85.0
                rn.inputs["Detail"].default_value = 4.0
                rnt.links.new(rtc.outputs["Object"], rn.inputs["Vector"])
                rb = rnt.nodes.new("ShaderNodeBump")
                rb.inputs["Strength"].default_value = bump_str
                rb.inputs["Distance"].default_value = 0.004
                rnt.links.new(rn.outputs["Fac"], rb.inputs["Height"])
                rnt.links.new(rb.outputs["Normal"], r_bsdf.inputs["Normal"])
            return mat

        mat_specs = {
            "body_shell_black": _make_robot_mat("body_shell_black", (0.10, 0.12, 0.15, 1.0), roughness=0.28, metallic=0.68, coat=0.45, bump_str=0.035),
            "joint_graphite": _make_robot_mat("joint_graphite", (0.06, 0.07, 0.09, 1.0), roughness=0.32, metallic=0.62, coat=0.25, bump_str=0.025),
            "limb_graphite": _make_robot_mat("limb_graphite", (0.08, 0.10, 0.125, 1.0), roughness=0.35, metallic=0.52, coat=0.30, bump_str=0.030),
            "sensor_black": _make_robot_mat("sensor_black", (0.018, 0.022, 0.030, 1.0), roughness=0.06, metallic=0.45, coat=0.95, bump_str=0.0),
            "wheel_black": _make_robot_mat("wheel_black", (0.022, 0.024, 0.027, 1.0), roughness=0.88, metallic=0.02, coat=0.0, bump_str=0.055),
        }
        mdir = Path(mesh_dir)
        for bname, stl_name, mat_key in THUNDER_VISUAL_LINKS:
            fpath = mdir / stl_name
            if not fpath.is_file():
                continue
            bpy.ops.wm.stl_import(filepath=str(fpath), forward_axis="Y", up_axis="Z")
            ob = bpy.context.active_object
            ob.name = f"Robot_{bname}"
            me = ob.data
            me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
            me.materials.clear()
            me.materials.append(mat_specs[mat_key])
            me.update()
            state["robot_objs"][bname] = ob

        ribbon_defs = {
            "baseline": ((0.96, 0.30, 0.18, 1.0), 0.015, 0.56),
            "global": ((0.06, 0.72, 0.96, 1.0), 0.017, 0.68),
            "traveled": ((0.08, 0.88, 0.38, 1.0), 0.025, 0.78),
        }
        for rname, (rgba, radius, opac) in ribbon_defs.items():
            cdata = bpy.data.curves.new(f"Ribbon_{rname}", type="CURVE")
            cdata.dimensions = "3D"
            cdata.bevel_depth = float(radius) * float(ribbon_scale)
            cdata.bevel_resolution = 4
            cdata.resolution_u = 16
            mat_r = bpy.data.materials.new(f"MatRibbon_{rname}")
            mat_r.use_nodes = True
            nt_r = mat_r.node_tree
            nt_r.nodes.clear()
            out_r = nt_r.nodes.new("ShaderNodeOutputMaterial")
            em_r = nt_r.nodes.new("ShaderNodeEmission")
            em_r.inputs["Color"].default_value = rgba
            em_r.inputs["Strength"].default_value = float(ribbon_emission) * 1.15
            tr_r = nt_r.nodes.new("ShaderNodeBsdfTransparent")
            lw_r = nt_r.nodes.new("ShaderNodeLayerWeight")
            lw_r.inputs["Blend"].default_value = 0.25
            fac_inv = nt_r.nodes.new("ShaderNodeMapRange")
            fac_inv.inputs["From Min"].default_value = 0.0
            fac_inv.inputs["From Max"].default_value = 1.0
            fac_inv.inputs["To Min"].default_value = opac
            fac_inv.inputs["To Max"].default_value = min(0.95, opac + 0.18)
            nt_r.links.new(lw_r.outputs["Facing"], fac_inv.inputs["Value"])
            mix_r = nt_r.nodes.new("ShaderNodeMixShader")
            nt_r.links.new(fac_inv.outputs["Result"], mix_r.inputs["Fac"])
            nt_r.links.new(tr_r.outputs["BSDF"], mix_r.inputs[1])
            nt_r.links.new(em_r.outputs["Emission"], mix_r.inputs[2])
            nt_r.links.new(mix_r.outputs["Shader"], out_r.inputs["Surface"])
            cdata.materials.append(mat_r)
            robj = bpy.data.objects.new(f"RibbonObj_{rname}", cdata)
            robj.visible_shadow = False
            bpy.context.collection.objects.link(robj)
            robj.hide_render = True
            state["ribbon_objs"][rname] = robj

        cam_data = bpy.data.cameras.new("RenderCam")
        cam_data.clip_start = 0.05
        cam_data.clip_end = float(clip_end)
        cam_data.sensor_fit = "VERTICAL"
        cam_data.sensor_height = 24.0
        cam_obj = bpy.data.objects.new("RenderCam", cam_data)
        bpy.context.collection.objects.link(cam_obj)
        bpy.context.scene.camera = cam_obj
        state["camera_obj"] = cam_obj

    def handle_init_scene(spec: dict[str, Any]) -> None:
        clear_scene()
        setup_world(
            spec["hdri_exr_path"],
            float(spec.get("hdri_rot_deg", 0.0)),
            float(spec.get("hdri_strength", 1.05)),
            spec.get("sun_dir", [0.32, 0.28, -0.82]),
            float(spec.get("exposure", 0.0)),
            float(spec.get("sun_energy", 2.6)),
            agx_look=spec.get("agx_look"),
            sun_angle_deg=float(spec.get("sun_angle_deg", 1.25)),
            sky_sat=float(spec.get("sky_sat", 1.0)),
            sun_color=spec.get("sun_color"),
        )
        if spec.get("enable_compositor"):
            setup_alpine_compositor(spec.get("compositor_cfg", {}))
        Z: np.ndarray | None = None
        if spec.get("terrain_mode") == "alpine_multi":
            build_alpine_meshes_and_mats(spec)
        else:
            t_obj, Z = build_terrain_mesh(spec)
            t_mat = build_terrain_material(spec)
            t_obj.data.materials.append(t_mat)

        # Ray-traced Fresnel water patches (never cast opaque dark rim shadows onto underlying mud).
        w_mat = None
        if spec.get("water_meshes") or spec.get("extra_meshes"):
            w_mat = build_water_material(spec.get("water_cfg", {}))
        if spec.get("water_meshes"):
            assert w_mat is not None
            for wi, wobj_path in enumerate(spec["water_meshes"]):
                w_ob = import_obj_single_mesh(wobj_path, w_mat)
                w_ob.name = f"WaterPatch_{wi}"
                w_ob.visible_shadow = False
                state["water_objs"].append(w_ob)

        # Shared PBR / foliage prototypes.
        is_alpine = spec.get("terrain_mode") == "alpine_multi"
        proto_cache: dict[str, Any] = {}
        bark_mat = make_textured_mat(
            "PineBarkPBR",
            spec["pine_bark_diff"],
            nor_path=spec.get("pine_bark_nor"),
            arm_path=spec.get("pine_bark_arm"),
            ao_strength=0.35 if is_alpine else 0.0,
        )
        pine_proto_a = None
        pine_proto_b = None
        spruce_protos: list[Any] = []
        leaf_val = float(spec.get("leaf_val", 1.55 if is_alpine else 1.0))
        botanical_val = float(spec.get("botanical_leaf_val", 4.65 if is_alpine else leaf_val))
        leaf_sss = 0.30 if spec.get("leaf_val") else 0.24
        def _make_alpine_foliage_mat(
            mat_name: str,
            col_dark: tuple[float, float, float, float],
            col_light: tuple[float, float, float, float],
            hue_min: float,
            hue_max: float,
            val_min: float,
            val_max: float,
            tr_tint: tuple[float, float, float, float],
            frond_tex_path: str | None = None,
        ) -> Any:
            fmat = bpy.data.materials.new(mat_name)
            fmat.use_nodes = True
            fnt = fmat.node_tree
            fnt.nodes.clear()
            s_out = fnt.nodes.new("ShaderNodeOutputMaterial")
            s_bsdf = fnt.nodes.new("ShaderNodeBsdfPrincipled")
            s_bsdf.inputs["Roughness"].default_value = 0.48
            s_bsdf.inputs["Subsurface Weight"].default_value = 0.0
            if "Specular IOR Level" in s_bsdf.inputs:
                s_bsdf.inputs["Specular IOR Level"].default_value = 0.28

            s_geom = fnt.nodes.new("ShaderNodeNewGeometry")
            sn_fine = fnt.nodes.new("ShaderNodeTexNoise")
            sn_fine.inputs["Scale"].default_value = 34.0
            sn_fine.inputs["Detail"].default_value = 6.0
            fnt.links.new(s_geom.outputs["Position"], sn_fine.inputs["Vector"])

            alpha_sock = None
            if frond_tex_path:
                f_uv = fnt.nodes.new("ShaderNodeTexCoord")
                f_tex = fnt.nodes.new("ShaderNodeTexImage")
                f_img = load_img(frond_tex_path, non_color=False)
                f_img.alpha_mode = "STRAIGHT"
                f_tex.image = f_img
                f_tex.extension = "CLIP"
                fnt.links.new(f_uv.outputs["UV"], f_tex.inputs["Vector"])
                col_src = f_tex.outputs["Color"]
                alpha_sock = f_tex.outputs["Alpha"]
            else:
                sn_coarse = fnt.nodes.new("ShaderNodeTexNoise")
                sn_coarse.inputs["Scale"].default_value = 6.5
                sn_coarse.inputs["Detail"].default_value = 3.0
                fnt.links.new(s_geom.outputs["Position"], sn_coarse.inputs["Vector"])

                sn_fac = fnt.nodes.new("ShaderNodeMath")
                sn_fac.operation = "MULTIPLY"
                fnt.links.new(sn_fine.outputs["Fac"], sn_fac.inputs[0])
                fnt.links.new(sn_coarse.outputs["Fac"], sn_fac.inputs[1])

                s_mix = fnt.nodes.new("ShaderNodeMix")
                s_mix.data_type = "RGBA"
                fnt.links.new(sn_fac.outputs["Value"], s_mix.inputs["Factor"])
                s_mix.inputs[6].default_value = col_dark
                s_mix.inputs[7].default_value = col_light
                col_src = s_mix.outputs[2]

            # Per-tree natural hue & brightness variation via Object Info -> Random.
            s_obj = fnt.nodes.new("ShaderNodeObjectInfo")
            s_mr_h = fnt.nodes.new("ShaderNodeMapRange")
            s_mr_h.inputs["To Min"].default_value = hue_min
            s_mr_h.inputs["To Max"].default_value = hue_max
            fnt.links.new(s_obj.outputs["Random"], s_mr_h.inputs["Value"])
            s_mr_v = fnt.nodes.new("ShaderNodeMapRange")
            s_mr_v.inputs["To Min"].default_value = val_min
            s_mr_v.inputs["To Max"].default_value = val_max
            fnt.links.new(s_obj.outputs["Random"], s_mr_v.inputs["Value"])
            s_hsv = fnt.nodes.new("ShaderNodeHueSaturation")
            s_hsv.inputs["Saturation"].default_value = 1.10
            fnt.links.new(col_src, s_hsv.inputs["Color"])
            fnt.links.new(s_mr_h.outputs["Result"], s_hsv.inputs["Hue"])
            fnt.links.new(s_mr_v.outputs["Result"], s_hsv.inputs["Value"])
            fnt.links.new(s_hsv.outputs["Color"], s_bsdf.inputs["Base Color"])

            s_bump = fnt.nodes.new("ShaderNodeBump")
            s_bump.inputs["Strength"].default_value = 0.36
            s_bump.inputs["Distance"].default_value = 0.025
            fnt.links.new(sn_fine.outputs["Fac"], s_bump.inputs["Height"])
            fnt.links.new(s_bump.outputs["Normal"], s_bsdf.inputs["Normal"])

            # Warm sunlit foliage translucency + crisp alpha-cutout wrapper for needles.
            s_tr = fnt.nodes.new("ShaderNodeBsdfTranslucent")
            s_tr_mul = fnt.nodes.new("ShaderNodeMix")
            s_tr_mul.data_type = "RGBA"
            s_tr_mul.blend_type = "MULTIPLY"
            s_tr_mul.inputs["Factor"].default_value = 1.0
            fnt.links.new(s_hsv.outputs["Color"], s_tr_mul.inputs[6])
            s_tr_mul.inputs[7].default_value = tr_tint
            fnt.links.new(s_tr_mul.outputs[2], s_tr.inputs["Color"])
            fnt.links.new(s_bump.outputs["Normal"], s_tr.inputs["Normal"])
            s_sh_mix = fnt.nodes.new("ShaderNodeMixShader")
            s_sh_mix.inputs["Fac"].default_value = 0.36
            fnt.links.new(s_bsdf.outputs["BSDF"], s_sh_mix.inputs[1])
            fnt.links.new(s_tr.outputs["BSDF"], s_sh_mix.inputs[2])
            if alpha_sock is not None:
                s_tp = fnt.nodes.new("ShaderNodeBsdfTransparent")
                # Dappled soft shadow transmittance so conifer interiors stay luminous green, never pitch black.
                s_lp = fnt.nodes.new("ShaderNodeLightPath")
                s_sh_dim = fnt.nodes.new("ShaderNodeMath")
                s_sh_dim.operation = "MULTIPLY_ADD"
                s_sh_dim.inputs[1].default_value = -0.52
                s_sh_dim.inputs[2].default_value = 1.0
                fnt.links.new(s_lp.outputs["Is Shadow Ray"], s_sh_dim.inputs[0])
                s_opac = fnt.nodes.new("ShaderNodeMath")
                s_opac.operation = "MULTIPLY"
                fnt.links.new(alpha_sock, s_opac.inputs[0])
                fnt.links.new(s_sh_dim.outputs["Value"], s_opac.inputs[1])
                s_cut = fnt.nodes.new("ShaderNodeMixShader")
                fnt.links.new(s_opac.outputs["Value"], s_cut.inputs["Fac"])
                fnt.links.new(s_tp.outputs["BSDF"], s_cut.inputs[1])
                fnt.links.new(s_sh_mix.outputs["Shader"], s_cut.inputs[2])
                fnt.links.new(s_cut.outputs["Shader"], s_out.inputs["Surface"])
            else:
                fnt.links.new(s_sh_mix.outputs["Shader"], s_out.inputs["Surface"])
            return fmat

        proc_alpine_trees = bool(spec.get("procedural_alpine_trees", False))
        spruce_frond_p, pine_frond_p = ensure_spruce_frond_textures(work_dir) if is_alpine else (None, None)
        if is_alpine:
            spruce_mat = _make_alpine_foliage_mat(
                "AlpineSpruceFoliage",
                (0.066, 0.156, 0.042, 1.0),
                (0.195, 0.335, 0.082, 1.0),
                0.456,
                0.530,
                1.08,
                1.56,
                (1.26, 1.32, 0.80, 1.0),
                frond_tex_path=spruce_frond_p,
            )
            spruce_protos = [
                build_alpine_spruce_proto(bark_mat, spruce_mat, seed=sd) for sd in (31, 47, 73)
            ]
        if proc_alpine_trees:
            stone_pine_mat = _make_alpine_foliage_mat(
                "AlpineStonePineFoliage",
                (0.085, 0.175, 0.045, 1.0),
                (0.245, 0.365, 0.095, 1.0),
                0.440,
                0.525,
                1.10,
                1.62,
                (1.30, 1.28, 0.74, 1.0),
                frond_tex_path=pine_frond_p,
            )
            pine_proto_a = build_alpine_spruce_proto(bark_mat, stone_pine_mat, seed=19, pine_shape=True)
            pine_proto_b = build_alpine_spruce_proto(bark_mat, stone_pine_mat, seed=61, pine_shape=True)
        elif spec.get("tree_pine_obj"):
            pine_tex_mat = make_textured_mat(
                "PineLeafPBR",
                spec["tree_pine_tex"],
                roughness=0.46 if is_alpine else 0.54,
                sss=0.0 if is_alpine else leaf_sss,
                value_scale=botanical_val,
                sat_scale=1.22 if is_alpine else 1.0,
                translucent_weight=0.32 if is_alpine else 0.0,
                translucent_tint=(1.24, 1.32, 0.80) if is_alpine else None,
                random_hue_var=0.048 if is_alpine else 0.0,
                random_val_var=0.30 if is_alpine else 0.0,
            )
            p_proto = import_obj_single_mesh(spec["tree_pine_obj"], pine_tex_mat)
            proto_cache["tree_pine"] = p_proto.data
            bpy.data.objects.remove(p_proto, do_unlink=True)
        else:
            foliage_mat = make_solid_mat(
                "AlpineConiferFoliage",
                (0.038, 0.082, 0.032, 1.0),
                roughness=0.58,
                sss=0.22,
            )
            pine_proto_a = build_alpine_conifer_proto(bark_mat, foliage_mat, seed=11)
            pine_proto_b = build_alpine_conifer_proto(bark_mat, foliage_mat, seed=29)

        # Trees: dense photorealistic textured canopies for pines, spruces, deciduous trees, and shrubs.
        if (not proc_alpine_trees) and spec.get("tree_airy_obj") and ((not is_alpine) or any(t.get("kind") == "tree_airy" for t in spec.get("trees", []))):
            airy_tex_mat = make_textured_mat(
                "DeciduousLeafPBR",
                spec["tree_airy_tex"],
                roughness=0.48 if is_alpine else 0.54,
                sss=0.0 if is_alpine else leaf_sss,
                value_scale=botanical_val * (1.06 if is_alpine else 1.0),
                sat_scale=1.24 if is_alpine else 1.0,
                hue_shift=float(spec.get("airy_hue_shift", 0.478 if is_alpine else 0.5)),
                translucent_weight=0.28 if is_alpine else 0.0,
                translucent_tint=(1.28, 1.20, 0.65) if is_alpine else None,
                random_hue_var=0.055 if is_alpine else 0.0,
                random_val_var=0.32 if is_alpine else 0.0,
            )
            airy_proto = import_obj_single_mesh(spec["tree_airy_obj"], airy_tex_mat)
            proto_cache["tree_airy"] = airy_proto.data
            bpy.data.objects.remove(airy_proto, do_unlink=True)
        if spec.get("shrub_obj"):
            sh_mat = make_textured_mat(
                "ShrubLeafPBR",
                spec["shrub_tex"],
                roughness=0.52 if is_alpine else 0.58,
                sss=0.0 if is_alpine else 0.22,
                value_scale=botanical_val * (0.85 if is_alpine else 1.0),
                sat_scale=1.18 if is_alpine else 1.0,
                translucent_weight=0.22 if is_alpine else 0.0,
                translucent_tint=(1.15, 1.22, 0.78) if is_alpine else None,
                random_hue_var=0.05 if is_alpine else 0.0,
                random_val_var=0.28 if is_alpine else 0.0,
            )
            sh_proto = import_obj_single_mesh(spec["shrub_obj"], sh_mat)
            proto_cache["shrub"] = sh_proto.data
            bpy.data.objects.remove(sh_proto, do_unlink=True)

        # Load optional PolyHaven 1K glTF photogrammetry prototypes for close-up botanicals, boulders & logs.
        gltf_protos: dict[str, Any] = {}
        botanical_gltf_keys = {"fir_sapling", "grass_medium_01", "grass_medium_02", "fern_02", "dandelion_01", "shrub_02", "shrub_03"}
        for gkey, gpath in (spec.get("gltf_models") or {}).items():
            if not gpath or not Path(gpath).is_file():
                continue
            try:
                is_bot = gkey in botanical_gltf_keys
                gltf_protos[gkey] = import_gltf_proto_meshes(
                    str(gpath),
                    is_botanical=is_bot,
                    val_scale=1.22 if is_bot else 1.0,
                    sat_scale=1.12 if is_bot else 1.0,
                    translucent_w=0.22 if is_bot else 0.0,
                )
            except Exception as exc:
                print(f"[blender] glTF import skipped ({gkey}): {exc}", flush=True)

        for ti, tinfo in enumerate(spec.get("trees", [])):
            kind = tinfo["kind"]
            px, py, pz, yaw = tinfo["pos"][0], tinfo["pos"][1], tinfo["pos"][2], tinfo["yaw"]
            sc = float(tinfo.get("scale", 1.0))
            if kind in gltf_protos:
                ob = bpy.data.objects.new(f"Tree_{ti}_{kind}", gltf_protos[kind])
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                ob.scale = (sc, sc, sc * (0.94 + 0.14 * ((ti * 7) % 3) * 0.5))
                bpy.context.collection.objects.link(ob)
            elif kind == "tree_fir" and "fir_sapling" in gltf_protos:
                ob = bpy.data.objects.new(f"Tree_{ti}_fir", gltf_protos["fir_sapling"])
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                ob.scale = (sc, sc, sc * (0.94 + 0.14 * ((ti * 7) % 3) * 0.5))
                bpy.context.collection.objects.link(ob)
            elif kind in ("tree_spruce", "tree_fir") and spruce_protos:
                me = spruce_protos[ti % len(spruce_protos)]
                ob = bpy.data.objects.new(f"Tree_{ti}", me)
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                ob.scale = (sc, sc, sc * (0.95 + 0.14 * ((ti * 7) % 3) * 0.5))
                bpy.context.collection.objects.link(ob)
            elif kind in proto_cache:
                ob = bpy.data.objects.new(f"Tree_{ti}", proto_cache[kind])
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                z_var = sc * (0.90 + 0.14 * ((ti * 7) % 3) * 0.5) if kind in ("tree_pine", "tree_airy") else sc
                ob.scale = (sc, sc, z_var)
                bpy.context.collection.objects.link(ob)
            elif kind == "shrub" and ("shrub_02" in gltf_protos or "shrub_03" in gltf_protos):
                s_me = gltf_protos.get("shrub_02" if ti % 2 == 0 else "shrub_03") or next(iter(gltf_protos[k] for k in ("shrub_02", "shrub_03") if k in gltf_protos))
                ob = bpy.data.objects.new(f"Tree_{ti}_sh", s_me)
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                ob.scale = (sc, sc, sc)
                bpy.context.collection.objects.link(ob)
            elif kind == "tree_pine" and pine_proto_a is not None:
                me = pine_proto_a if (ti % 2 == 0) else pine_proto_b
                ob = bpy.data.objects.new(f"Tree_{ti}", me)
                ob.location = (px, py, pz)
                ob.rotation_euler = (0.0, 0.0, yaw)
                ob.scale = (sc, sc, sc * (0.94 + 0.14 * ((ti * 7) % 3) * 0.5))
                bpy.context.collection.objects.link(ob)

        # Rock / Timber / Industrial props (exact MuJoCo positions & orientations).
        prop_mats: dict[str, Any] = {}
        rock09_mat = make_textured_mat(
            "Rock09PBR",
            spec["rock_diff"],
            nor_path=spec.get("rock_nor"),
            arm_path=spec.get("rock_arm"),
            moss_top=(spec["scene_id"] != "construction_trench_potholes"),
            rock_detail=is_alpine,
            ao_strength=0.48 if is_alpine else 0.0,
            random_hue_var=0.025 if is_alpine else 0.0,
            random_val_var=0.25 if is_alpine else 0.0,
        )
        mtn_mat = make_textured_mat(
            "MountainsideRockPBR",
            spec["mountainside_diff"],
            nor_path=spec.get("mountainside_nor"),
            arm_path=spec.get("mountainside_arm"),
            moss_top=True,
            rock_detail=is_alpine,
            ao_strength=0.52 if is_alpine else 0.0,
            random_hue_var=0.025 if is_alpine else 0.0,
            random_val_var=0.24 if is_alpine else 0.0,
        )
        barrier_mat = make_textured_mat(
            "BarrierPBR",
            spec["barrier_diff"],
            nor_path=spec.get("barrier_nor"),
            arm_path=spec.get("barrier_arm"),
        )
        weathered_log_mat = make_textured_mat(
            "WeatheredLogPBR",
            spec["pine_bark_diff"],
            nor_path=spec.get("pine_bark_nor"),
            arm_path=spec.get("pine_bark_arm"),
            roughness=0.75,
            value_scale=2.8,
            sat_scale=0.75,
            ao_strength=0.35 if is_alpine else 0.0,
        )
        fallen_spruce_mat = make_textured_mat(
            "FallenSpruceBarkPBR",
            spec.get("bark_brown_diff", spec["pine_bark_diff"]),
            nor_path=spec.get("bark_brown_nor", spec.get("pine_bark_nor")),
            arm_path=spec.get("bark_brown_rough", spec.get("pine_bark_arm")),
            roughness=0.82,
            moss_top=True,
            value_scale=1.18,
            sat_scale=1.08,
            ao_strength=0.45 if is_alpine else 0.0,
        ) if spec.get("bark_brown_diff") else weathered_log_mat

        for pi, pinfo in enumerate(spec.get("props", [])):
            pkey = pinfo["key"]
            if pkey not in proto_cache:
                if pkey == "crag_large":
                    mat = mtn_mat
                elif pkey in ("boulder_med", "scree_slab"):
                    mat = rock09_mat
                elif pkey == "fallen_log":
                    mat = weathered_log_mat
                elif pkey == "trail_post":
                    mat = bark_mat
                elif pkey == "road_barrier":
                    mat = barrier_mat
                else:
                    is_metal = pkey in ("shipping_container", "delivery_truck", "forklift", "barrel", "waste_container", "electrical_cabinet", "street_light")
                    mat = make_textured_mat(
                        f"PropMat_{pkey}",
                        pinfo["tex"],
                        roughness=0.42 if is_metal else 0.72,
                        metallic=0.25 if is_metal else 0.0,
                        coat=0.18 if pkey == "delivery_truck" else 0.0,
                    )
                prop_mats[pkey] = mat
                p_ob = import_obj_single_mesh(pinfo["obj"], mat)
                proto_cache[pkey] = p_ob.data
                bpy.data.objects.remove(p_ob, do_unlink=True)
            ob = bpy.data.objects.new(f"Prop_{pi}_{pkey}", proto_cache[pkey])
            ob.location = tuple(pinfo["pos"])
            ob.rotation_euler = tuple(pinfo.get("euler", [0.0, 0.0, 0.0]))
            if "scale" in pinfo:
                ob.scale = tuple(pinfo["scale"])
            bpy.context.collection.objects.link(ob)

        # Simple visual boxes (e.g. trench timber shoring planks) & park benches.
        shoring_mat = make_textured_mat(
            "TimberShoring",
            spec["pine_bark_diff"],
            nor_path=spec.get("pine_bark_nor"),
            arm_path=spec.get("pine_bark_arm"),
        )
        masonry_mat = make_textured_mat(
            "BridgeMasonry",
            spec["rock_diff"],
            nor_path=spec.get("rock_nor"),
            arm_path=spec.get("rock_arm"),
            roughness=0.76,
            moss_top=False,
            ao_strength=0.45 if is_alpine else 0.0,
        )
        bridge_timber_mat = make_textured_mat(
            "BridgeCedarTimber",
            spec["pine_bark_diff"],
            nor_path=spec.get("pine_bark_nor"),
            arm_path=spec.get("pine_bark_arm"),
            roughness=0.66,
            value_scale=2.6,
            sat_scale=1.40,
            ao_strength=0.35 if is_alpine else 0.0,
        )
        chalet_wood_mat = make_textured_mat(
            "ChaletLarchWood",
            spec["pine_bark_diff"],
            nor_path=spec.get("pine_bark_nor"),
            arm_path=spec.get("pine_bark_arm"),
            roughness=0.62,
            value_scale=2.7,
            sat_scale=1.32,
            ao_strength=0.42 if is_alpine else 0.0,
            random_val_var=0.18 if is_alpine else 0.0,
        )
        chalet_roof_mat = make_textured_mat(
            "ChaletSlateRoof",
            spec["mountainside_diff"],
            nor_path=spec.get("mountainside_nor"),
            arm_path=spec.get("mountainside_arm"),
            roughness=0.68,
            moss_top=True,
            value_scale=0.52,
            sat_scale=0.35,
            ao_strength=0.45,
        )
        chalet_window_mat = make_solid_mat("ChaletWindowGlow", (0.28, 0.22, 0.14, 1.0), roughness=0.08, metallic=0.1, coat=0.8)
        w_bsdf = chalet_window_mat.node_tree.nodes.get("Principled BSDF")
        if w_bsdf is not None:
            w_bsdf.inputs["Emission Color"].default_value = (1.0, 0.72, 0.35, 1.0)
            w_bsdf.inputs["Emission Strength"].default_value = 0.55

        extra_mats = {
            "timber": bridge_timber_mat,
            "shoring": shoring_mat,
            "stone": mtn_mat,
            "stone_cairn": rock09_mat,
            "masonry": masonry_mat,
            "bark": bark_mat,
            "fallen_spruce": fallen_spruce_mat,
            "chalet_wood": chalet_wood_mat,
            "chalet_roof": chalet_roof_mat,
            "chalet_stone": masonry_mat,
            "chalet_window": chalet_window_mat,
            "spruce_foliage": spruce_mat if is_alpine else bark_mat,
        }
        if w_mat is not None:
            extra_mats["river_water"] = w_mat
        if any(em.get("mat") == "flood_water" for em in spec.get("extra_meshes", [])):
            extra_mats["flood_water"] = build_water_material(
                spec.get("flood_water_cfg", {"mode": "flood", "base_color": [0.16, 0.14, 0.10], "roughness": 0.048, "transmission": 0.38, "bump": 0.032})
            )
        if any(em.get("mat") == "alpine_lake" for em in spec.get("extra_meshes", [])):
            extra_mats["alpine_lake"] = build_water_material(
                spec.get("lake_water_cfg", {
                    "mode": "alpine_lake",
                    "base_color": [0.022, 0.165, 0.165],
                    "roughness": 0.036,
                    "ior": 1.333,
                    "specular": 0.58,
                    "transmission": 0.30,
                    "coat": 0.22,
                    "swell_scale": 0.95,
                    "ripple_scale": 11.0,
                    "bump": 0.028,
                })
            )
        for ei, einfo in enumerate(spec.get("extra_meshes", [])):
            mat_tag = str(einfo.get("mat", "timber"))
            is_sign = mat_tag in ("textured_sign", "textured_barricade") and bool(einfo.get("tex"))
            if is_sign:
                is_barricade = mat_tag == "textured_barricade"
                e_mat = make_textured_mat(
                    f"ExtraSignMat_{ei}",
                    einfo["tex"],
                    roughness=0.48 if is_barricade else 0.32,
                )
                s_bsdf = e_mat.node_tree.nodes.get("Principled BSDF")
                if s_bsdf is not None:
                    if "Specular IOR Level" in s_bsdf.inputs:
                        s_bsdf.inputs["Specular IOR Level"].default_value = 0.42 if is_barricade else 0.55
                    if (not is_barricade) and s_bsdf.inputs["Base Color"].links:
                        e_mat.node_tree.links.new(
                            s_bsdf.inputs["Base Color"].links[0].from_socket,
                            s_bsdf.inputs["Emission Color"],
                        )
                        s_bsdf.inputs["Emission Strength"].default_value = 0.05
            else:
                e_mat = extra_mats.get(mat_tag, weathered_log_mat)
            e_ob = import_obj_single_mesh(einfo["obj"], e_mat, smooth=not is_sign)
            e_ob.name = f"ExtraMesh_{ei}_{einfo.get('mat', 'obj')}"
            e_ob.visible_shadow = bool(einfo.get("shadow", True))

        wood_slat_mat = make_solid_mat("ParkCedarWood", (0.28, 0.14, 0.06, 1.0), roughness=0.55)
        cast_iron_mat = make_solid_mat("CastIronBench", (0.04, 0.045, 0.05, 1.0), roughness=0.38, metallic=0.80)

        for bi, binfo in enumerate(spec.get("boxes", [])):
            bm_b = bmesh.new()
            bmesh.ops.create_cube(bm_b, size=2.0)
            me_b = bpy.data.meshes.new(f"BoxMesh_{bi}")
            bm_b.to_mesh(me_b)
            bm_b.free()
            sx, sy, sz = binfo["half_size"]
            for v in me_b.vertices:
                v.co.x *= sx
                v.co.y *= sy
                v.co.z *= sz
            me_b.materials.append(extra_mats.get(binfo.get("mat", "shoring"), shoring_mat))
            ob_b = bpy.data.objects.new(f"ShoringBox_{bi}", me_b)
            ob_b.location = tuple(binfo["pos"])
            if "euler" in binfo:
                ob_b.rotation_euler = tuple(binfo["euler"])
            bpy.context.collection.objects.link(ob_b)

        for bni, (bx, by, bz, byaw) in enumerate(spec.get("benches", [])):
            parent = bpy.data.objects.new(f"Bench_{bni}", None)
            parent.location = (bx, by, bz)
            parent.rotation_euler = (0.0, 0.0, byaw)
            bpy.context.collection.objects.link(parent)
            bench_parts = [
                ("legL", (-0.56, 0.0, 0.21), (0.04, 0.22, 0.21), (0.0, 0.0, 0.0), cast_iron_mat),
                ("legR", (0.56, 0.0, 0.21), (0.04, 0.22, 0.21), (0.0, 0.0, 0.0), cast_iron_mat),
                ("postL", (-0.56, 0.22, 0.58), (0.035, 0.035, 0.22), (-0.20, 0.0, 0.0), cast_iron_mat),
                ("postR", (0.56, 0.22, 0.58), (0.035, 0.035, 0.22), (-0.20, 0.0, 0.0), cast_iron_mat),
                ("seat0", (0.0, -0.14, 0.43), (0.70, 0.055, 0.020), (0.0, 0.0, 0.0), wood_slat_mat),
                ("seat1", (0.0, 0.0, 0.43), (0.70, 0.055, 0.020), (0.0, 0.0, 0.0), wood_slat_mat),
                ("seat2", (0.0, 0.14, 0.43), (0.70, 0.055, 0.020), (0.0, 0.0, 0.0), wood_slat_mat),
                ("back0", (0.0, 0.20, 0.62), (0.70, 0.020, 0.055), (-0.20, 0.0, 0.0), wood_slat_mat),
                ("back1", (0.0, 0.24, 0.76), (0.70, 0.020, 0.055), (-0.20, 0.0, 0.0), wood_slat_mat),
            ]
            for pn, ppos, phalf, peul, pmat in bench_parts:
                bm_p = bmesh.new()
                bmesh.ops.create_cube(bm_p, size=2.0)
                me_p = bpy.data.meshes.new(f"Bench_{bni}_{pn}")
                bm_p.to_mesh(me_p)
                bm_p.free()
                for v in me_p.vertices:
                    v.co.x *= phalf[0]
                    v.co.y *= phalf[1]
                    v.co.z *= phalf[2]
                me_p.materials.append(pmat)
                ob_p = bpy.data.objects.new(f"Bench_{bni}_{pn}", me_p)
                ob_p.parent = parent
                ob_p.location = ppos
                ob_p.rotation_euler = peul
                bpy.context.collection.objects.link(ob_p)

        # GPU-instanced 3D grass tufts & loose granite scree stones for ground-truth micro-detail.
        x_min, x_max = float(spec.get("x_min", 0.0)), float(spec.get("x_max", 1.0))
        y_min, y_max = float(spec.get("y_min", 0.0)), float(spec.get("y_max", 1.0))
        scatter = spec.get("scatter", {})
        grass_pts = scatter.get("grass_xyz") or scatter.get("grass_xy", [])
        grass_has_z = bool(scatter.get("grass_xyz"))
        if grass_pts:
            tip_col = (0.095, 0.160, 0.038, 1.0) if spec["scene_id"] == "park_curved_meadow" else (0.088, 0.135, 0.035, 1.0)
            g_mat = make_solid_mat("MeadowGrassTuft", tip_col, roughness=0.52, sss=0.24)
            g_nt = g_mat.node_tree
            g_bsdf = g_nt.nodes["Principled BSDF"]
            g_tc = g_nt.nodes.new("ShaderNodeTexCoord")
            g_sep = g_nt.nodes.new("ShaderNodeSeparateXYZ")
            g_nt.links.new(g_tc.outputs["Generated"], g_sep.inputs["Vector"])
            g_mix = g_nt.nodes.new("ShaderNodeMix")
            g_mix.data_type = "RGBA"
            g_nt.links.new(g_sep.outputs["Z"], g_mix.inputs["Factor"])
            g_mix.inputs[6].default_value = (0.028, 0.056, 0.016, 1.0)
            g_mix.inputs[7].default_value = tip_col
            g_nt.links.new(g_mix.outputs[2], g_bsdf.inputs["Base Color"])
            g_protos = [build_grass_tuft_proto(g_mat, s) for s in (1, 2, 3)]
            rng_g = np.random.default_rng(909)
            for gi, pt in enumerate(grass_pts):
                gx, gy = float(pt[0]), float(pt[1])
                gz = (float(pt[2]) - 0.015) if grass_has_z else (z_interp(Z, x_min, x_max, y_min, y_max, gx, gy) - 0.015)
                ob_g = bpy.data.objects.new(f"GrassTuft_{gi}", g_protos[gi % 3])
                ob_g.location = (gx, gy, gz)
                ob_g.rotation_euler = (0.0, 0.0, float(rng_g.uniform(0.0, 2.0 * math.pi)))
                sc_xy = float(rng_g.uniform(0.75, 1.35))
                sc_z = float(rng_g.uniform(0.65, 1.25))
                ob_g.scale = (sc_xy, sc_xy, sc_z)
                bpy.context.collection.objects.link(ob_g)

        scree_pts = scatter.get("scree_xyz") or scatter.get("scree_xy", [])
        scree_has_z = bool(scatter.get("scree_xyz"))
        if scree_pts and ("scree_slab" not in proto_cache) and spec.get("scree_slab_obj"):
            p_ob = import_obj_single_mesh(spec["scree_slab_obj"], rock09_mat)
            proto_cache["scree_slab"] = p_ob.data
            bpy.data.objects.remove(p_ob, do_unlink=True)
        if scree_pts and "scree_slab" in proto_cache:
            rng_s = np.random.default_rng(707)
            for si, pt in enumerate(scree_pts):
                sx, sy = float(pt[0]), float(pt[1])
                sz = (float(pt[2]) - 0.02) if scree_has_z else (z_interp(Z, x_min, x_max, y_min, y_max, sx, sy) - 0.02)
                ob_s = bpy.data.objects.new(f"ScreeStone_{si}", proto_cache["scree_slab"])
                ob_s.location = (sx, sy, sz)
                ob_s.rotation_euler = (
                    float(rng_s.uniform(-0.25, 0.25)),
                    float(rng_s.uniform(-0.25, 0.25)),
                    float(rng_s.uniform(0.0, 2.0 * math.pi)),
                )
                rs = float(rng_s.uniform(0.28, 0.65))
                ob_s.scale = (rs, rs * float(rng_s.uniform(0.8, 1.25)), rs * float(rng_s.uniform(0.6, 1.0)))
                bpy.context.collection.objects.link(ob_s)

        cobble_pts = scatter.get("cobble_xyz", [])
        if cobble_pts:
            # Angular limestone/granite cobbles with world noise & crevice AO grounding.
            cob_mat = bpy.data.materials.new("AlpineCobbleScatterMat")
            cob_mat.use_nodes = True
            cnt = cob_mat.node_tree
            cnt.nodes.clear()
            c_out = cnt.nodes.new("ShaderNodeOutputMaterial")
            c_bsdf = cnt.nodes.new("ShaderNodeBsdfPrincipled")
            cnt.links.new(c_bsdf.outputs["BSDF"], c_out.inputs["Surface"])
            c_tc = cnt.nodes.new("ShaderNodeTexCoord")
            cob_src = (spec.get("layers") or {}).get("cobble") or {"diff": spec["rock_diff"], "nor": spec.get("rock_nor"), "arm": spec.get("rock_arm"), "tile_m": 1.6, "sat": 0.90, "val": 1.15}
            cc_tex, cn_tex, cr_tex = _add_uv_pbr_layer(cnt, c_tc.outputs["Object"], None, float(cob_src.get("tile_m", 1.6)), cob_src, -600, 200, box_proj=True)
            c_var_n = cnt.nodes.new("ShaderNodeTexNoise")
            c_var_n.inputs["Scale"].default_value = 3.4
            cnt.links.new(c_tc.outputs["Object"], c_var_n.inputs["Vector"])
            c_var_r = cnt.nodes.new("ShaderNodeMapRange")
            c_var_r.inputs["To Min"].default_value = 0.68
            c_var_r.inputs["To Max"].default_value = 1.28
            cnt.links.new(c_var_n.outputs["Fac"], c_var_r.inputs["Value"])
            c_mul = cnt.nodes.new("ShaderNodeMix")
            c_mul.data_type = "RGBA"
            c_mul.blend_type = "MULTIPLY"
            c_mul.inputs["Factor"].default_value = 0.85
            cnt.links.new(cc_tex, c_mul.inputs[6])
            cnt.links.new(c_var_r.outputs["Result"], c_mul.inputs[7])

            c_nmap = cnt.nodes.new("ShaderNodeNormalMap")
            c_nmap.inputs["Strength"].default_value = 0.75
            cnt.links.new(cn_tex, c_nmap.inputs["Color"])
            cnt.links.new(c_mul.outputs[2], c_bsdf.inputs["Base Color"])
            cnt.links.new(cr_tex, c_bsdf.inputs["Roughness"])
            cnt.links.new(c_nmap.outputs["Normal"], c_bsdf.inputs["Normal"])

            rng_c = np.random.default_rng(1414)
            bm0 = bmesh.new()
            bmesh.ops.create_icosphere(bm0, subdivisions=1, radius=1.0)
            base_v = np.array([v.co[:] for v in bm0.verts], dtype=np.float64)
            base_f = np.array([[v.index for v in f.verts] for f in bm0.faces], dtype=np.int32)
            bm0.free()
            shapes_v = []
            for _s_idx in range(3):
                jitter = rng_c.uniform(0.70, 1.32, size=(len(base_v), 3))
                sv = base_v * jitter
                sv[:, 2] *= 0.48
                shapes_v.append(sv.astype(np.float32))

            n_stones = len(cobble_pts)
            nv = len(base_v)
            pts_arr = np.asarray(cobble_pts, dtype=np.float64)
            scales = pts_arr[:, 3] if pts_arr.shape[1] >= 4 else rng_c.uniform(0.07, 0.24, size=n_stones)
            yaws = rng_c.uniform(0.0, 2.0 * math.pi, size=n_stones)
            tilts = rng_c.uniform(-0.22, 0.22, size=(n_stones, 2))
            cy_a, sy_a = np.cos(yaws), np.sin(yaws)
            all_v = np.empty((n_stones, nv, 3), dtype=np.float32)
            all_f = np.empty((n_stones, len(base_f), 3), dtype=np.int32)
            for si in range(n_stones):
                sv = shapes_v[si % 3] * float(scales[si])
                rx = sv[:, 0] * float(cy_a[si]) - sv[:, 1] * float(sy_a[si])
                ry = sv[:, 0] * float(sy_a[si]) + sv[:, 1] * float(cy_a[si])
                rz = sv[:, 2] + float(tilts[si, 0]) * rx + float(tilts[si, 1]) * ry
                all_v[si, :, 0] = rx + float(pts_arr[si, 0])
                all_v[si, :, 1] = ry + float(pts_arr[si, 1])
                all_v[si, :, 2] = rz + float(pts_arr[si, 2]) - 0.14 * float(scales[si])
                all_f[si] = base_f + si * nv
            cob_me = bpy.data.meshes.new("CobbleScatterMesh")
            cob_me.from_pydata(all_v.reshape(-1, 3).tolist(), [], all_f.reshape(-1, 3).tolist())
            cob_me.materials.append(cob_mat)
            cob_me.update()
            cob_ob = bpy.data.objects.new("CobbleScatterAll", cob_me)
            bpy.context.collection.objects.link(cob_ob)

        meadow_pts = scatter.get("meadow_grass_xyz", [])
        if meadow_pts:
            # Backlit translucent 3D 9-blade meadow tufts with sunlit warm-olive -> emerald variation.
            mg_mat = bpy.data.materials.new("AlpineMeadowGrassMat")
            mg_mat.use_nodes = True
            mnt = mg_mat.node_tree
            mnt.nodes.clear()
            m_out = mnt.nodes.new("ShaderNodeOutputMaterial")
            m_bsdf = mnt.nodes.new("ShaderNodeBsdfPrincipled")
            m_bsdf.inputs["Roughness"].default_value = 0.44
            m_bsdf.inputs["Subsurface Weight"].default_value = 0.0
            if "Specular IOR Level" in m_bsdf.inputs:
                m_bsdf.inputs["Specular IOR Level"].default_value = 0.28
            m_bsdf.inputs["Emission Strength"].default_value = 0.0

            m_attr = mnt.nodes.new("ShaderNodeAttribute")
            m_attr.attribute_name = "BladeGrad"
            m_sep = mnt.nodes.new("ShaderNodeSeparateColor")
            mnt.links.new(m_attr.outputs["Color"], m_sep.inputs["Color"])

            m_mix = mnt.nodes.new("ShaderNodeMix")
            m_mix.data_type = "RGBA"
            mnt.links.new(m_sep.outputs["Red"], m_mix.inputs["Factor"])
            m_mix.inputs[6].default_value = (0.056, 0.125, 0.024, 1.0)
            m_mix.inputs[7].default_value = (0.215, 0.385, 0.058, 1.0)

            m_tc = mnt.nodes.new("ShaderNodeTexCoord")
            m_noise = mnt.nodes.new("ShaderNodeTexNoise")
            m_noise.inputs["Scale"].default_value = 0.085
            m_noise.inputs["Detail"].default_value = 4.0
            mnt.links.new(m_tc.outputs["Object"], m_noise.inputs["Vector"])
            m_nr = mnt.nodes.new("ShaderNodeMapRange")
            m_nr.inputs["From Min"].default_value = 0.25
            m_nr.inputs["From Max"].default_value = 0.75
            m_nr.inputs["To Min"].default_value = 0.78
            m_nr.inputs["To Max"].default_value = 1.24
            mnt.links.new(m_noise.outputs["Fac"], m_nr.inputs["Value"])

            m_hv = mnt.nodes.new("ShaderNodeMapRange")
            m_hv.inputs["From Min"].default_value = 0.0
            m_hv.inputs["From Max"].default_value = 1.0
            m_hv.inputs["To Min"].default_value = 0.78
            m_hv.inputs["To Max"].default_value = 1.22
            mnt.links.new(m_sep.outputs["Green"], m_hv.inputs["Value"])

            m_mul1 = mnt.nodes.new("ShaderNodeMix")
            m_mul1.data_type = "RGBA"
            m_mul1.blend_type = "MULTIPLY"
            m_mul1.inputs["Factor"].default_value = 0.85
            mnt.links.new(m_mix.outputs[2], m_mul1.inputs[6])
            mnt.links.new(m_nr.outputs["Result"], m_mul1.inputs[7])

            m_mul2 = mnt.nodes.new("ShaderNodeMix")
            m_mul2.data_type = "RGBA"
            m_mul2.blend_type = "MULTIPLY"
            m_mul2.inputs["Factor"].default_value = 0.80
            mnt.links.new(m_mul1.outputs[2], m_mul2.inputs[6])
            mnt.links.new(m_hv.outputs["Result"], m_mul2.inputs[7])
            mnt.links.new(m_mul2.outputs[2], m_bsdf.inputs["Base Color"])

            m_tr = mnt.nodes.new("ShaderNodeBsdfTranslucent")
            m_tr_col = mnt.nodes.new("ShaderNodeMix")
            m_tr_col.data_type = "RGBA"
            m_tr_col.blend_type = "MULTIPLY"
            m_tr_col.inputs["Factor"].default_value = 1.0
            mnt.links.new(m_mul2.outputs[2], m_tr_col.inputs[6])
            m_tr_col.inputs[7].default_value = (1.30, 1.28, 0.72, 1.0)
            mnt.links.new(m_tr_col.outputs[2], m_tr.inputs["Color"])
            m_sh = mnt.nodes.new("ShaderNodeMixShader")
            m_sh.inputs["Fac"].default_value = 0.30
            mnt.links.new(m_bsdf.outputs["BSDF"], m_sh.inputs[1])
            mnt.links.new(m_tr.outputs["BSDF"], m_sh.inputs[2])
            mnt.links.new(m_sh.outputs["Shader"], m_out.inputs["Surface"])

            tmpl_v: list[list[float]] = []
            tmpl_f: list[list[int]] = []
            tmpl_h: list[float] = []
            rng_tm = np.random.default_rng(771)
            for bi in range(9):
                az_b = bi * (2.0 * math.pi / 9.0) + float(rng_tm.uniform(-0.24, 0.24))
                r_b = float(rng_tm.uniform(0.015, 0.085))
                h_b = float(rng_tm.uniform(0.090, 0.235))
                lean_b = float(rng_tm.uniform(0.055, 0.145))
                ca, sa = math.cos(az_b), math.sin(az_b)
                nx_b, ny_b = -sa, ca
                bx, by = r_b * ca, r_b * sa
                v0 = len(tmpl_v)
                tmpl_v.extend([
                    [bx - 0.0072 * nx_b, by - 0.0072 * ny_b, 0.0],
                    [bx + 0.0072 * nx_b, by + 0.0072 * ny_b, 0.0],
                    [bx + 0.42 * lean_b * ca - 0.0040 * nx_b, by + 0.42 * lean_b * sa - 0.0040 * ny_b, 0.56 * h_b],
                    [bx + 0.42 * lean_b * ca + 0.0040 * nx_b, by + 0.42 * lean_b * sa + 0.0040 * ny_b, 0.56 * h_b],
                    [bx + lean_b * ca, by + lean_b * sa, h_b],
                ])
                tmpl_h.extend([0.0, 0.0, 0.56, 0.56, 1.0])
                tmpl_f.extend([[v0, v0 + 1, v0 + 3], [v0, v0 + 3, v0 + 2], [v0 + 2, v0 + 3, v0 + 4]])

            tv = np.asarray(tmpl_v, dtype=np.float32)
            tf = np.asarray(tmpl_f, dtype=np.int32)
            th = np.asarray(tmpl_h, dtype=np.float32)
            mg_arr = np.asarray(meadow_pts, dtype=np.float64)
            n_clumps = len(mg_arr)
            rng_mg = np.random.default_rng(2026)
            sc_mg = mg_arr[:, 3].astype(np.float32) if mg_arr.shape[1] >= 4 else rng_mg.uniform(0.75, 1.35, size=n_clumps).astype(np.float32)
            yaw_mg = mg_arr[:, 4].astype(np.float32) if mg_arr.shape[1] >= 5 else rng_mg.uniform(0.0, 2.0 * math.pi, size=n_clumps).astype(np.float32)
            cy_m = np.cos(yaw_mg)[:, None]
            sy_m = np.sin(yaw_mg)[:, None]

            sx_v = tv[None, :, 0] * sc_mg[:, None]
            sy_v = tv[None, :, 1] * sc_mg[:, None]
            sz_v = tv[None, :, 2] * sc_mg[:, None]
            all_v = np.empty((n_clumps, len(tv), 3), dtype=np.float32)
            all_v[:, :, 0] = sx_v * cy_m - sy_v * sy_m + mg_arr[:, 0:1].astype(np.float32)
            all_v[:, :, 1] = sx_v * sy_m + sy_v * cy_m + mg_arr[:, 1:2].astype(np.float32)
            all_v[:, :, 2] = sz_v + (mg_arr[:, 2:3] - 0.025).astype(np.float32)
            all_f = tf[None, :, :] + (np.arange(n_clumps, dtype=np.int32) * len(tv))[:, None, None]

            hue_j = rng_mg.uniform(0.0, 1.0, size=(n_clumps, 1)).astype(np.float32)
            cols = np.zeros((n_clumps, len(tv), 4), dtype=np.float32)
            cols[:, :, 0] = th[None, :]
            cols[:, :, 1] = hue_j
            cols[:, :, 3] = 1.0

            nv_tot, nf_tot = n_clumps * len(tv), n_clumps * len(tf)
            mg_me = bpy.data.meshes.new("MeadowGrassMesh")
            mg_me.vertices.add(nv_tot)
            mg_me.vertices.foreach_set("co", np.ascontiguousarray(all_v).ravel())
            mg_me.loops.add(nf_tot * 3)
            mg_me.loops.foreach_set("vertex_index", np.ascontiguousarray(all_f).ravel())
            mg_me.polygons.add(nf_tot)
            mg_me.polygons.foreach_set("loop_start", np.arange(0, nf_tot * 3, 3, dtype=np.int32))
            mg_me.polygons.foreach_set("loop_total", np.full(nf_tot, 3, dtype=np.int32))
            mg_me.update(calc_edges=True)
            b_attr = mg_me.color_attributes.new(name="BladeGrad", type="FLOAT_COLOR", domain="POINT")
            b_attr.data.foreach_set("color", np.ascontiguousarray(cols).ravel())
            mg_me.materials.append(mg_mat)
            mg_ob = bpy.data.objects.new("MeadowGrassAll", mg_me)
            mg_ob.visible_shadow = False
            bpy.context.collection.objects.link(mg_ob)

        flower_pts = scatter.get("wildflower_xyz", [])
        if flower_pts:
            wf_mat = bpy.data.materials.new("AlpineWildflowerMat")
            wf_mat.use_nodes = True
            wnt = wf_mat.node_tree
            wnt.nodes.clear()
            w_out = wnt.nodes.new("ShaderNodeOutputMaterial")
            w_bsdf = wnt.nodes.new("ShaderNodeBsdfPrincipled")
            w_bsdf.inputs["Roughness"].default_value = 0.45
            w_bsdf.inputs["Subsurface Weight"].default_value = 0.0
            w_bsdf.inputs["Emission Strength"].default_value = 0.0
            w_attr = wnt.nodes.new("ShaderNodeAttribute")
            w_attr.attribute_name = "FlowerCol"
            wnt.links.new(w_attr.outputs["Color"], w_bsdf.inputs["Base Color"])
            w_tr = wnt.nodes.new("ShaderNodeBsdfTranslucent")
            wnt.links.new(w_attr.outputs["Color"], w_tr.inputs["Color"])
            w_sh = wnt.nodes.new("ShaderNodeMixShader")
            w_sh.inputs["Fac"].default_value = 0.24
            wnt.links.new(w_bsdf.outputs["BSDF"], w_sh.inputs[1])
            wnt.links.new(w_tr.outputs["BSDF"], w_sh.inputs[2])
            wnt.links.new(w_sh.outputs["Shader"], w_out.inputs["Surface"])

            fv_list: list[list[float]] = [
                [-0.0038, 0.0, 0.0], [0.0038, 0.0, 0.0], [0.0022, 0.0, 0.148], [-0.0022, 0.0, 0.148],
                [0.0, 0.0, 0.152],
            ]
            ff_list: list[list[int]] = [[0, 1, 2], [0, 2, 3]]
            is_pet = [0, 0, 0, 0, 1]
            for pk in range(5):
                ang_o = pk * (2.0 * math.pi / 5.0)
                ang_i = ang_o + (math.pi / 5.0)
                fv_list.append([0.023 * math.cos(ang_o), 0.023 * math.sin(ang_o), 0.158])
                fv_list.append([0.009 * math.cos(ang_i), 0.009 * math.sin(ang_i), 0.153])
                is_pet.extend([1, 1])
            for pk in range(5):
                io = 5 + 2 * pk
                ii = io + 1
                ip = 5 + 2 * ((pk + 4) % 5) + 1
                ff_list.append([4, ip, io])
                ff_list.append([4, io, ii])

            fv = np.asarray(fv_list, dtype=np.float32)
            ff = np.asarray(ff_list, dtype=np.int32)
            ip_mask = np.asarray(is_pet, dtype=np.bool_)
            wf_arr = np.asarray(flower_pts, dtype=np.float64)
            n_wf = len(wf_arr)
            rng_wf = np.random.default_rng(3131)
            sc_wf = wf_arr[:, 4].astype(np.float32) if wf_arr.shape[1] >= 5 else rng_wf.uniform(0.75, 1.35, size=n_wf).astype(np.float32)
            yaw_wf = rng_wf.uniform(0.0, 2.0 * math.pi, size=n_wf).astype(np.float32)
            cy_w = np.cos(yaw_wf)[:, None]
            sy_w = np.sin(yaw_wf)[:, None]

            vx_w = fv[None, :, 0] * sc_wf[:, None]
            vy_w = fv[None, :, 1] * sc_wf[:, None]
            vz_w = fv[None, :, 2] * sc_wf[:, None]
            wf_v = np.empty((n_wf, len(fv), 3), dtype=np.float32)
            wf_v[:, :, 0] = vx_w * cy_w - vy_w * sy_w + wf_arr[:, 0:1].astype(np.float32)
            wf_v[:, :, 1] = vx_w * sy_w + vy_w * cy_w + wf_arr[:, 1:2].astype(np.float32)
            wf_v[:, :, 2] = vz_w + (wf_arr[:, 2:3] - 0.015).astype(np.float32)
            wf_f = ff[None, :, :] + (np.arange(n_wf, dtype=np.int32) * len(fv))[:, None, None]

            palette = np.array([
                [0.95, 0.74, 0.06, 1.0],
                [0.96, 0.95, 0.90, 1.0],
                [0.18, 0.34, 0.92, 1.0],
                [0.82, 0.24, 0.50, 1.0],
            ], dtype=np.float32)
            cids = np.clip(wf_arr[:, 3].astype(np.int32) if wf_arr.shape[1] >= 4 else (np.arange(n_wf) % 4), 0, 3)
            wf_cols = np.empty((n_wf, len(fv), 4), dtype=np.float32)
            wf_cols[:, ~ip_mask, :] = np.array([0.055, 0.145, 0.032, 1.0], dtype=np.float32)
            wf_cols[:, ip_mask, :] = palette[cids][:, None, :]

            nv_w, nf_w = n_wf * len(fv), n_wf * len(ff)
            wf_me = bpy.data.meshes.new("AlpineWildflowerMesh")
            wf_me.vertices.add(nv_w)
            wf_me.vertices.foreach_set("co", np.ascontiguousarray(wf_v).ravel())
            wf_me.loops.add(nf_w * 3)
            wf_me.loops.foreach_set("vertex_index", np.ascontiguousarray(wf_f).ravel())
            wf_me.polygons.add(nf_w)
            wf_me.polygons.foreach_set("loop_start", np.arange(0, nf_w * 3, 3, dtype=np.int32))
            wf_me.polygons.foreach_set("loop_total", np.full(nf_w, 3, dtype=np.int32))
            wf_me.update(calc_edges=True)
            f_attr = wf_me.color_attributes.new(name="FlowerCol", type="FLOAT_COLOR", domain="POINT")
            f_attr.data.foreach_set("color", np.ascontiguousarray(wf_cols).ravel())
            wf_me.materials.append(wf_mat)
            wf_ob = bpy.data.objects.new("AlpineWildflowersAll", wf_me)
            wf_ob.visible_shadow = False
            bpy.context.collection.objects.link(wf_ob)

        # GPU-instanced PolyHaven photogrammetry grass clumps, ferns, dandelions, boulders & crags.
        no_shadow_keys = {"grass_medium_01", "grass_medium_02", "dandelion_01", "stone_01"}
        for gi, inst in enumerate(scatter.get("gltf_instances", [])):
            gkey = str(inst[0])
            me = gltf_protos.get(gkey)
            if me is None:
                continue
            ob = bpy.data.objects.new(f"Gltf_{gi}_{gkey}", me)
            ob.location = (float(inst[1]), float(inst[2]), float(inst[3]))
            ob.rotation_euler = (float(inst[4]), float(inst[5]), float(inst[6]))
            ob.scale = (float(inst[7]), float(inst[8]), float(inst[9]))
            ob.visible_shadow = gkey not in no_shadow_keys
            bpy.context.collection.objects.link(ob)

        build_robot_and_ribbons(
            spec["thunder_mesh_dir"],
            clip_end=float(spec.get("clip_end", 400.0)),
            ribbon_scale=float(spec.get("ribbon_scale", 1.0)),
            ribbon_emission=float(spec.get("ribbon_emission", 1.6)),
        )

    def update_ribbon(name: str, pts_xyz: list[list[float]]) -> None:
        robj = state["ribbon_objs"].get(name)
        if robj is None:
            return
        cdata = robj.data
        cdata.splines.clear()
        clean_pts: list[list[float]] = []
        for p in pts_xyz:
            if not clean_pts:
                clean_pts.append(p)
            else:
                q = clean_pts[-1]
                if ((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2) >= 0.020:
                    clean_pts.append(p)
        if pts_xyz and clean_pts and pts_xyz[-1] is not clean_pts[-1]:
            q = clean_pts[-1]
            p = pts_xyz[-1]
            if ((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2) >= 0.0025:
                clean_pts.append(p)
        if len(clean_pts) < 2:
            robj.hide_render = True
            return
        robj.hide_render = False
        spline = cdata.splines.new("NURBS")
        spline.points.add(len(clean_pts) - 1)
        for i, p in enumerate(clean_pts):
            spline.points[i].co = (float(p[0]), float(p[1]), float(p[2]), 1.0)
        spline.use_endpoint_u = True
        spline.order_u = min(4, len(clean_pts))

    def handle_render_frame(req: dict[str, Any]) -> bytes:
        scene = bpy.context.scene
        scene.render.resolution_x = int(req.get("width", 1280))
        scene.render.resolution_y = int(req.get("height", 720))
        scene.cycles.samples = int(req.get("samples", 16))
        cam_obj = state["camera_obj"]
        assert cam_obj is not None
        fovy_deg = float(req.get("fovy_deg", 52.0))
        cam_obj.data.sensor_fit = "VERTICAL"
        cam_obj.data.sensor_height = 24.0
        cam_obj.data.lens = 12.0 / math.tan(math.radians(fovy_deg) * 0.5)

        mode = req["mode"]
        if mode == "onboard":
            scene.cycles.max_bounces = 2
            scene.cycles.diffuse_bounces = 1
            scene.cycles.glossy_bounces = 1
            scene.cycles.transmission_bounces = 2
            scene.cycles.transparent_max_bounces = 4
            scene.cycles.sample_clamp_direct = 3.5
            scene.render.use_compositing = False
            for ob in state["robot_objs"].values():
                ob.hide_render = True
            for ob in state["ribbon_objs"].values():
                ob.hide_render = True
            c2w_op = Matrix(req["c2w_optical"])
            flip_cv_gl = Matrix.Diagonal((1.0, -1.0, -1.0, 1.0))
            cam_obj.matrix_world = c2w_op @ flip_cv_gl
        elif mode == "chase":
            scene.cycles.max_bounces = 4
            scene.cycles.diffuse_bounces = 2
            scene.cycles.glossy_bounces = 2
            scene.cycles.transmission_bounces = 3
            scene.cycles.transparent_max_bounces = 6
            scene.cycles.sample_clamp_direct = 0.0
            scene.render.use_compositing = True
            for ob in state["robot_objs"].values():
                ob.hide_render = False
            bxf = req.get("body_transforms", {})
            for bname, arr12 in bxf.items():
                ob = state["robot_objs"].get(bname)
                if ob is None:
                    continue
                x, y, z, r00, r01, r02, r10, r11, r12, r20, r21, r22 = arr12
                ob.matrix_world = Matrix(
                    (
                        (r00, r01, r02, x),
                        (r10, r11, r12, y),
                        (r20, r21, r22, z),
                        (0.0, 0.0, 0.0, 1.0),
                    )
                )
            ribbons = req.get("ribbons", {})
            for rname in ("baseline", "global", "traveled"):
                update_ribbon(rname, ribbons.get(rname, []))

            look = Vector(req["lookat"])
            dist = float(req["distance"])
            az = math.radians(float(req["azimuth_deg"]))
            el = math.radians(float(req["elevation_deg"]))
            fwd = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
            eye = look - dist * fwd
            cam_rot = (look - eye).normalized().to_track_quat("-Z", "Y").to_matrix().to_4x4()
            cam_rot.translation = eye
            cam_obj.matrix_world = cam_rot
        else:
            raise ValueError(f"Unknown render mode: {mode!r}")

        tmp_png = state["tmp_png"]
        scene.render.filepath = str(tmp_png)
        bpy.ops.render.render(write_still=True)
        return tmp_png.read_bytes()

    setup_cycles_optix()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", int(port)))
    srv.listen(2)
    print(f"[blender_bridge] Listening on 127.0.0.1:{port}", flush=True)

    conn, _ = srv.accept()
    try:
        while True:
            try:
                req, _ = _recv_frame(conn)
            except ConnectionError:
                break
            cmd = req.get("cmd")
            try:
                if cmd == "ping":
                    _send_frame(conn, {"ok": True, "engine": bpy.context.scene.render.engine})
                elif cmd == "init_scene":
                    t0 = time.perf_counter()
                    handle_init_scene(req["spec"])
                    _send_frame(conn, {"ok": True, "init_s": round(time.perf_counter() - t0, 3)})
                elif cmd == "render_frame":
                    t0 = time.perf_counter()
                    png = handle_render_frame(req)
                    _send_frame(conn, {"ok": True, "render_s": round(time.perf_counter() - t0, 3)}, png)
                elif cmd == "shutdown":
                    _send_frame(conn, {"ok": True})
                    break
                else:
                    _send_frame(conn, {"ok": False, "error": f"Unknown cmd {cmd!r}"})
            except Exception as exc:
                import traceback
                _send_frame(conn, {"ok": False, "error": f"{exc}\n{traceback.format_exc()}"})
    finally:
        conn.close()
        srv.close()


if __name__ == "__main__":
    import argparse

    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    args.work_dir.mkdir(parents=True, exist_ok=True)
    _run_blender_server(args.port, args.work_dir)
