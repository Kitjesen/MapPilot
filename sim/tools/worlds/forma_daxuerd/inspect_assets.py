"""Inspect exact mesh hierarchies, dimensions, and materials of downloaded assets inside Blender."""

from __future__ import annotations

import json
from pathlib import Path

import bpy  # type: ignore[import-not-found]
from mathutils import Vector  # type: ignore[import-not-found]

ROOT = Path("build/daxuerd-urban-ue/external_assets").resolve()
OUT = Path("build/daxuerd-urban-ue/asset_bounds_inspection.json").resolve()


def _import_any(fp: Path) -> None:
    suf = fp.suffix.lower()
    if suf in (".gltf", ".glb"):
        bpy.ops.import_scene.gltf(filepath=str(fp))
    elif suf == ".obj":
        bpy.ops.wm.obj_import(filepath=str(fp))
    elif suf == ".dae":
        if hasattr(bpy.ops.wm, "collada_import"):
            bpy.ops.wm.collada_import(filepath=str(fp))


def main() -> None:
    inv = json.loads((ROOT / "asset_inventory.json").read_text(encoding="utf-8"))
    report: dict[str, object] = {}

    for a in inv["assets"]:
        if a["kind"] not in ("model", "vehicle"):
            continue
        bpy.ops.wm.read_factory_settings(use_empty=True)
        if a["kind"] == "model":
            _import_any(ROOT / a["entry_file"])
        else:
            meshes = [ROOT / m for m in a["mesh_files"] if "collision" not in m.lower()]
            if not meshes:
                meshes = [ROOT / m for m in a["mesh_files"]]
            # Prefer .obj over .dae when both exist for the same vehicle.
            objs_only = [m for m in meshes if m.suffix.lower() == ".obj"]
            for m in (objs_only or meshes):
                _import_any(m)

        objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
        bpy.context.view_layer.update()
        parts = []
        tot_verts = 0
        tot_tris = 0
        gmin = [1e9, 1e9, 1e9]
        gmax = [-1e9, -1e9, -1e9]
        for o in objs:
            corners = [o.matrix_world @ Vector(c) for c in o.bound_box]
            b0 = [min(p[i] for p in corners) for i in range(3)]
            b1 = [max(p[i] for p in corners) for i in range(3)]
            sz = [round(b1[i] - b0[i], 3) for i in range(3)]
            for i in range(3):
                gmin[i] = min(gmin[i], b0[i])
                gmax[i] = max(gmax[i], b1[i])
            tot_verts += len(o.data.vertices)
            tot_tris += sum(max(0, len(p.vertices) - 2) for p in o.data.polygons)
            parts.append({
                "name": o.name,
                "min": [round(x, 3) for x in b0],
                "max": [round(x, 3) for x in b1],
                "size": sz,
                "mats": [m.name for m in o.data.materials if m],
            })
        aid = a["id"]
        gsize = [round(gmax[i] - gmin[i], 3) for i in range(3)] if objs else []
        report[aid] = {
            "mesh_count": len(objs),
            "verts": tot_verts,
            "tris": tot_tris,
            "global_min": [round(x, 3) for x in gmin] if objs else [],
            "global_max": [round(x, 3) for x in gmax] if objs else [],
            "global_size": gsize,
            "parts": parts[:32],
        }
        print(f"ASSET {aid}: meshes={len(objs)} tris={tot_tris} size={gsize}", flush=True)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"WROTE {OUT}", flush=True)


if __name__ == "__main__":
    main()
