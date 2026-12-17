"""Build a 17-link articulated Cycles rig from the DOSO Thunder R35 flagship Blender model.

Maps every sculpted shell, V082 front helmet, TPU rail, COB side light, battery LED,
armored leg shroud, and honeycomb wheel from R35_上部TPU橡胶嵌条_整机.blend into exact
MuJoCo body-local coordinates so every frame of real motion.jsonl articulates cleanly.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

DEFAULT_R35_BLEND = pathlib.Path(
    r"d:\inovxio\robotmodel\thunder\02_子系统与电路\侧灯与护壳\38_上部TPU橡胶嵌条_R35\R35_上部TPU橡胶嵌条_整机.blend"
)


def parse_args() -> argparse.Namespace:
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Build 17-link articulated ThunderV4 R35 rig .blend.")
    parser.add_argument("--r35-blend", type=pathlib.Path, default=DEFAULT_R35_BLEND)
    parser.add_argument(
        "--nominal-json",
        type=pathlib.Path,
        default=pathlib.Path(
            r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\r35_nominal_transforms.json"
        ),
    )
    parser.add_argument(
        "--clouds-npz",
        type=pathlib.Path,
        default=pathlib.Path(
            r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\r35_link_clouds.npz"
        ),
    )
    parser.add_argument(
        "--out-blend",
        type=pathlib.Path,
        default=pathlib.Path(
            r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\thunder_r35_rig.blend"
        ),
    )
    return parser.parse_args(argv)


def classify_named_object(name: str) -> str | None:
    """Map named R35 CAD armor objects directly to their owning MuJoCo body link."""
    nl = name.lower()
    if name == "robot_thunderv4":
        return None
    if name in ("StudioPreview_Ground",):
        return "__DROP__"
    for lp, body_lp in (("fl_", "FL"), ("fr_", "FR"), ("rl_", "RL"), ("rr_", "RR")):
        if nl.startswith(lp):
            if "calf" in nl or "r14_adhesive" in nl or "r15_rubber" in nl:
                return f"{body_lp}_calf"
            if "thigh" in nl or "r20_" in nl or "r27_" in nl:
                return f"{body_lp}_thigh"
    if nl.startswith("r06_original_"):
        for lp, body_lp in (("_fl_", "FL"), ("_fr_", "FR"), ("_rl_", "RL"), ("_rr_", "RR")):
            if lp in nl:
                if nl.endswith("_1"):
                    return f"{body_lp}_hip"
                if nl.endswith("_2"):
                    return f"{body_lp}_thigh"
                if nl.endswith("_3"):
                    return f"{body_lp}_calf"
    return "base_link"


def split_skeleton_into_bodies(
    skel_obj: bpy.types.Object,
    clouds: dict[str, np.ndarray],
) -> dict[str, bpy.types.Object]:
    """Split robot_thunderv4 by connected mesh islands (preserving all 7 material indices)."""
    me = skel_obj.data
    n_v = len(me.vertices)
    v_local = np.empty(n_v * 3, dtype=np.float32)
    me.vertices.foreach_get("co", v_local)
    v_local = v_local.reshape(-1, 3)

    mw = np.array(skel_obj.matrix_world, dtype=np.float64)
    v_world = (v_local @ mw[:3, :3].T) + mw[:3, 3]

    # Fast Union-Find over mesh edges so unbroken CAD components never tear at joints
    parent = np.arange(n_v, dtype=np.int32)

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = int(parent[x])
        return x

    n_e = len(me.edges)
    e_v = np.empty(n_e * 2, dtype=np.int32)
    me.edges.foreach_get("vertices", e_v)
    e_v = e_v.reshape(-1, 2)
    for a, b in e_v:
        ra, rb = find(int(a)), find(int(b))
        if ra != rb:
            if ra < rb:
                parent[rb] = ra
            else:
                parent[ra] = rb
    for i in range(n_v):
        find(i)
    roots = parent

    quad_links = {
        (True, True): ["FL_hip", "FL_thigh", "FL_calf", "FL_foot"],
        (True, False): ["FR_hip", "FR_thigh", "FR_calf", "FR_foot"],
        (False, True): ["RL_hip", "RL_thigh", "RL_calf", "RL_foot"],
        (False, False): ["RR_hip", "RR_thigh", "RR_calf", "RR_foot"],
    }
    sub_clouds = {k: pts[:: max(1, len(pts) // 400)] for k, pts in clouds.items()}

    # Pre-assign every connected island root to one of the 17 MuJoCo bodies
    uniq_roots, inverse = np.unique(roots, return_inverse=True)
    root_to_body: list[str] = []
    # Gather vertex indices per root cleanly
    order = np.argsort(inverse)
    sorted_inv = inverse[order]
    splits = np.flatnonzero(np.diff(sorted_inv)) + 1
    groups = np.split(order, splits)

    for g_idx in groups:
        pts = v_world[g_idx]
        c = pts.mean(axis=0)
        z_max = float(pts[:, 2].max())
        # Central torso, handles, battery bays, and rear LiDAR heatsink belong strictly to base_link
        if abs(c[1]) <= 0.145 and c[2] >= 0.365:
            root_to_body.append("base_link")
            continue
        quad_key = (bool(c[0] >= 0.0), bool(c[1] >= 0.0))
        lp = "FL" if quad_key == (True, True) else "FR" if quad_key == (True, False) else "RL" if quad_key == (False, True) else "RR"
        if z_max < 0.228 and abs(c[1]) >= 0.195:
            root_to_body.append(f"{lp}_foot")
            continue
        # Compare subsampled island points against the quadrant's 4 leg links + base_link
        sample_pts = pts[:: max(1, len(pts) // 24)]
        cands = ["base_link"] + quad_links[quad_key]
        best_b = cands[0]
        best_d = 1e9
        for cb in cands:
            cpts = sub_clouds[cb]
            diff = sample_pts[:, None, :] - cpts[None, :, :]
            md = float(np.sqrt((diff * diff).sum(axis=-1)).min(axis=1).mean())
            if md < best_d:
                best_d = md
                best_b = cb
        root_to_body.append(best_b)

    root_to_body_idx = {b: i for i, b in enumerate(sorted({b for b in root_to_body}))}
    body_list = sorted(root_to_body_idx.keys())
    vert_body_id = np.array([root_to_body_idx[root_to_body[r]] for r in inverse], dtype=np.int32)

    # Extract polygons and partition them by first vertex's body assignment
    n_p = len(me.polygons)
    poly_mat = np.empty(n_p, dtype=np.int32)
    me.polygons.foreach_get("material_index", poly_mat)
    poly_smooth = np.empty(n_p, dtype=bool)
    me.polygons.foreach_get("use_smooth", poly_smooth)

    # Build clean vertex-face lists per target body
    polys_by_body: dict[str, list[tuple[tuple[int, ...], int, bool]]] = {b: [] for b in body_list}
    for pidx, poly in enumerate(me.polygons):
        vids = tuple(poly.vertices)
        b_name = body_list[int(vert_body_id[vids[0]])]
        polys_by_body[b_name].append((vids, int(poly_mat[pidx]), bool(poly_smooth[pidx])))

    mats = [s.material for s in skel_obj.material_slots]
    out_objs: dict[str, bpy.types.Object] = {}
    for b_name, plist in polys_by_body.items():
        if not plist:
            continue
        used_verts = sorted({vid for vids, _, _ in plist for vid in vids})
        remap = {old_v: new_i for new_i, old_v in enumerate(used_verts)}
        sub_verts = v_world[used_verts].tolist()
        sub_faces = [tuple(remap[v] for v in vids) for vids, _, _ in plist]

        new_mesh = bpy.data.meshes.new(f"Skel_{b_name}")
        new_mesh.from_pydata(sub_verts, [], sub_faces)
        for mat in mats:
            new_mesh.materials.append(mat)
        for idx, (_, midx, sm) in enumerate(plist):
            p = new_mesh.polygons[idx]
            p.material_index = midx
            p.use_smooth = sm
        new_mesh.update()

        new_obj = bpy.data.objects.new(f"Skel_{b_name}", new_mesh)
        bpy.context.scene.collection.objects.link(new_obj)
        out_objs[b_name] = new_obj
        print(f"  [Split] {b_name:12s}: {len(sub_verts):6d} verts, {len(sub_faces):6d} faces")
    return out_objs


def bake_world_into_body_local(obj: bpy.types.Object, inv_T: Matrix) -> None:
    """Transform mesh vertices directly from R35 world space into exact MuJoCo body-local space."""
    me = obj.data
    n_v = len(me.vertices)
    v_co = np.empty(n_v * 3, dtype=np.float32)
    me.vertices.foreach_get("co", v_co)
    v_co = v_co.reshape(-1, 3)

    xform = inv_T @ obj.matrix_world
    m4 = np.array(xform, dtype=np.float64)
    v_out = (v_co @ m4[:3, :3].T) + m4[:3, 3]
    me.vertices.foreach_set("co", v_out.astype(np.float32).ravel())
    me.update()
    obj.matrix_world = Matrix.Identity(4)


def enhance_r35_materials() -> None:
    """Calibrate R35 Blender 5 materials cleanly for Blender 4.5 Cycles AgX + bright showroom contrast."""
    # Add rich studio sheen & calibrated emissive punch without washing out silver bodywork
    for m in bpy.data.materials:
        if not m.use_nodes:
            continue
        for n in m.node_tree.nodes:
            if n.bl_idname == "ShaderNodeBsdfPrincipled":
                if m.name == "emissive_battery_led_green":
                    n.inputs["Emission Strength"].default_value = 5.5
                elif m.name == "R34_opal_PC_status_light":
                    n.inputs["Emission Color"].default_value = (0.45, 0.86, 1.0, 1.0)
                    n.inputs["Emission Strength"].default_value = 3.2
                elif m.name == "Adhesive display amber":
                    n.inputs["Base Color"].default_value = (0.82, 0.30, 0.04, 1.0)
                    n.inputs["Roughness"].default_value = 0.28
                    n.inputs["Coat Weight"].default_value = 0.65
                elif m.name == "V081_head_silver":
                    n.inputs["Base Color"].default_value = (0.64, 0.68, 0.72, 1.0)
                    n.inputs["Metallic"].default_value = 0.70
                    n.inputs["Roughness"].default_value = 0.28
                    n.inputs["Coat Weight"].default_value = 0.25
                elif m.name == "R26_satin_titanium_continuous_shell":
                    n.inputs["Base Color"].default_value = (0.48, 0.51, 0.54, 1.0)
                    n.inputs["Metallic"].default_value = 0.62
                    n.inputs["Roughness"].default_value = 0.28
                    n.inputs["Coat Weight"].default_value = 0.22
                elif m.name == "silver":
                    n.inputs["Base Color"].default_value = (0.44, 0.49, 0.55, 1.0)
                    n.inputs["Metallic"].default_value = 0.72
                    n.inputs["Roughness"].default_value = 0.28
                elif m.name == "R49_Titanium_BlueGrey_Guard":
                    n.inputs["Base Color"].default_value = (0.20, 0.28, 0.35, 1.0)
                    n.inputs["Metallic"].default_value = 0.68
                    n.inputs["Roughness"].default_value = 0.28


def main() -> None:
    args = parse_args()
    nom_data = json.loads(args.nominal_json.read_text(encoding="utf-8"))
    transforms = {k: Matrix(v) for k, v in nom_data["transforms"].items()}
    clouds_npz = np.load(args.clouds_npz)
    clouds = {k: clouds_npz[k] for k in clouds_npz.files}

    bpy.ops.wm.open_mainfile(filepath=str(args.r35_blend))

    # Strip studio preview floor/cameras/lights
    for obj in list(bpy.data.objects):
        if obj.type != "MESH" or obj.name == "StudioPreview_Ground":
            bpy.data.objects.remove(obj, do_unlink=True)

    # Make single-user meshes before baking world transforms
    for obj in list(bpy.data.objects):
        if obj.type == "MESH" and obj.data.users > 1:
            obj.data = obj.data.copy()

    # Bucket named objects into their target MuJoCo links
    buckets: dict[str, list[bpy.types.Object]] = {b: [] for b in transforms}
    skel_obj = bpy.data.objects.get("robot_thunderv4")
    if skel_obj is None:
        raise RuntimeError("robot_thunderv4 not found in R35 blend")

    for obj in list(bpy.data.objects):
        if obj.type != "MESH" or obj == skel_obj:
            continue
        # Drop hidden prototype variants (e.g. superseded DOSO_Body_170mm_positive / hidden R34 cutouts)
        # Keep R34_22 opal PC status light bars enabled with crisp icy glow on both sides!
        if obj.name.startswith("R34_22_"):
            obj.hide_render = False
            obj.hide_viewport = False
        elif obj.hide_render or obj.hide_viewport or obj.name == "DOSO_Flat_Side_Paint_220mm":
            bpy.data.objects.remove(obj, do_unlink=True)
            continue
        target_b = classify_named_object(obj.name)
        if target_b == "__DROP__":
            bpy.data.objects.remove(obj, do_unlink=True)
        elif target_b in buckets:
            buckets[target_b].append(obj)

    # Mirror the flagship +Y R31/R32/R34/R35 flank assembly cleanly via 180-deg Z rotation onto -Y
    # so BOTH left and right flanks show right-reading DOSO typography, glowing side lights & TPU rails!
    mirrored_clones: list[bpy.types.Object] = []
    for obj in list(buckets["base_link"]):
        if obj.name.startswith(("R31_", "R32_", "R34_22_", "R35_")):
            clone = obj.copy()
            clone.data = obj.data.copy()
            clone.name = f"{obj.name}_RightMirror"
            bpy.context.scene.collection.objects.link(clone)
            # Rotate 180 deg around Z centered at torso X midpoint (-0.002) -> keeps det=+1 & forward-reading text
            rot_z = Matrix.Translation((-0.004, 0.0, 0.0)) @ Matrix.Rotation(np.pi, 4, "Z")
            clone.matrix_world = rot_z @ obj.matrix_world
            mirrored_clones.append(clone)
    buckets["base_link"].extend(mirrored_clones)

    # Split robot_thunderv4 cleanly into its 17 mechanical components
    skel_parts = split_skeleton_into_bodies(skel_obj, clouds)
    for b_name, sobj in skel_parts.items():
        buckets[b_name].append(sobj)
    bpy.data.objects.remove(skel_obj, do_unlink=True)

    enhance_r35_materials()

    # Transform each bucket into body-local coordinates and join into 17 crisp articulated objects: R35_<body_name>
    rig_col = bpy.data.collections.new("ThunderV4_R35_Rig")
    bpy.context.scene.collection.children.link(rig_col)

    for b_name, objs in buckets.items():
        if not objs:
            continue
        inv_T = transforms[b_name].inverted()
        for o in objs:
            bake_world_into_body_local(o, inv_T)
        bpy.ops.object.select_all(action="DESELECT")
        for o in objs:
            o.select_set(True)
        bpy.context.view_layer.objects.active = objs[0]
        if len(objs) > 1:
            bpy.ops.object.join()
        merged = bpy.context.view_layer.objects.active
        merged.name = f"R35_{b_name}"
        merged.data.name = f"R35_{b_name}_Mesh"
        merged.hide_render = False
        merged.hide_viewport = False
        merged.rotation_mode = "QUATERNION"
        for c in list(merged.users_collection):
            c.objects.unlink(merged)
        rig_col.objects.link(merged)
        print(f"[Rig] Built {merged.name:18s} ({len(merged.data.vertices):7d} verts, {len(merged.material_slots):2d} mats)")

    # Remove any stray unused meshes/collections
    for c in list(bpy.context.scene.collection.children):
        if c != rig_col:
            bpy.context.scene.collection.children.unlink(c)
    bpy.ops.outliner.orphans_purge(do_recursive=True)

    args.out_blend.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(args.out_blend))
    print(f"[Done] Saved 17-link articulated R35 rig -> {args.out_blend}")


if __name__ == "__main__":
    main()
