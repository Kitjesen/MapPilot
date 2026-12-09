"""Tests for the LingTu Real2Sim MuJoCo 4.1.0 Filament PBR pipeline."""

from __future__ import annotations

import json
import math
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.tools.worlds.real2sim_mj41 import (
    architecture_fit,
    assets_procedural,
    colliders,
    evaluator_masked,
    filament_renderer,
    pbr_materials,
    pipeline,
)
from sim.tools.worlds.real2sim_mj41.contracts import (
    BuildingSpec,
    CameraSpec,
    CarSpec,
    CylinderSpec,
    FenceSpec,
    HedgeSpec,
    RenderOptions,
    SceneBlueprint,
    TreeSpec,
)
from sim.tools.worlds.real2sim_mj41.stage1_ingest import _extract_fences, ingest_point_cloud, read_pcd
from sim.tools.worlds.real2sim_mj41.world_package_export import export_world_package


def _write_ascii_pcd(path: Path, pts: np.ndarray) -> None:
    header = (
        "# .PCD v0.7 - synthetic test cloud\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {len(pts)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\n"
        "DATA ascii\n"
    )
    lines = [header] + [f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n" for p in pts]
    path.write_text("".join(lines), encoding="ascii")


def _write_binary_pcd(path: Path, pts: np.ndarray) -> None:
    header = (
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {len(pts)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\n"
        "DATA binary\n"
    ).encode("ascii")
    arr = np.zeros((len(pts), 4), dtype="<f4")
    arr[:, :3] = pts.astype("<f4")
    path.write_bytes(header + arr.tobytes())


def _make_rotated_building_points(cx: float, cy: float, hx: float, hy: float, yaw_rad: float, wall_h: float = 4.2) -> np.ndarray:
    """Sample dense exterior wall points of a rotated rectangular building."""
    pts = []
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    rot = np.array([[c, -s], [s, c]], dtype=np.float32)
    zs = np.linspace(0.7, wall_h, 12)
    for t in np.linspace(-hx, hx, 24):
        for z in zs:
            pts.append([t, -hy, z])
            pts.append([t, hy, z])
    for t in np.linspace(-hy, hy, 18):
        for z in zs:
            pts.append([-hx, t, z])
            pts.append([hx, t, z])
    arr = np.asarray(pts, dtype=np.float32)
    arr[:, :2] = arr[:, :2] @ rot.T + np.array([cx, cy], dtype=np.float32)
    return arr


def _make_synthetic_street_fixture(root: Path) -> tuple[SceneBlueprint, Path, np.ndarray]:
    """Create a fast synthetic street scene with ground, angled building, car, tree, hedge, and Stage 1 refs."""
    stage1_dir = root / "stage1"
    (stage1_dir / "reference").mkdir(parents=True, exist_ok=True)
    (stage1_dir / "depth_metric").mkdir(parents=True, exist_ok=True)

    bounds = (-4.0, 28.0, -14.0, 14.0)
    g_res = 0.5
    nx = int(math.ceil((bounds[1] - bounds[0]) / g_res)) + 1
    ny = int(math.ceil((bounds[3] - bounds[2]) / g_res)) + 1
    xs = bounds[0] + np.arange(nx, dtype=np.float32) * g_res
    ys = bounds[2] + np.arange(ny, dtype=np.float32) * g_res
    xx, yy = np.meshgrid(xs, ys, indexing="ij")
    z_grid = (0.04 * np.sin(xx * 0.12)).astype(np.float32)
    cls_grid = np.where(np.abs(yy) <= 4.0, 0, np.where(np.abs(yy) <= 6.5, 1, 2)).astype(np.uint8)
    valid_grid = np.ones((nx, ny), dtype=bool)
    hf_npz = stage1_dir / "heightfield.npz"
    np.savez_compressed(hf_npz, z_grid=z_grid, cls_grid=cls_grid, valid_grid=valid_grid, g_res=np.float32(g_res))

    bldg_pts = _make_rotated_building_points(12.0, 9.0, 4.0, 2.5, math.radians(28.0), wall_h=4.4)
    bldg_npy = stage1_dir / "building_points.npy"
    np.save(bldg_npy, bldg_pts)

    path = [(float(x), 0.0, float(0.04 * math.sin(x * 0.12))) for x in np.linspace(0.0, 24.0, 25)]
    cameras = [
        CameraSpec("camera_0", (12.0, 0.0, 1.2), 14.0, -135.0, -18.0, 46.0),
        CameraSpec("camera_1", (12.0, 0.0, 1.2), 18.0, -45.0, -22.0, 46.0),
        CameraSpec("camera_2", (12.0, 0.0, 1.2), 18.0, 45.0, -22.0, 46.0),
        CameraSpec("camera_3", (12.0, 0.0, 1.2), 24.0, 135.0, -32.0, 46.0),
    ]
    bp = SceneBlueprint(
        scene_id="synthetic_street",
        bounds=bounds,
        z_apron=-0.25,
        robot=(2.0, 0.0, float(0.04 * math.sin(2.0 * 0.12)), 0.0),
        cameras=cameras,
        buildings=[
            BuildingSpec(pos=(12.0, 9.0, 0.0), hx=4.0, hy=2.5, wall_h=4.4, yaw=math.radians(28.0), has_roof=True, roof_h=1.4),
        ],
        fences=[FenceSpec(pos=(12.0, -6.8, 0.0), hx=5.0, hy=0.22, h=1.4)],
        cars=[
            CarSpec(pos=(10.0, 3.2, 0.78), gz=0.0, half=(2.2, 0.92, 0.76), yaw=0.05, quat=(math.cos(0.025), 0.0, 0.0, math.sin(0.025)), body_type="sedan", paint=0),
            CarSpec(pos=(18.0, -3.2, 0.88), gz=0.0, half=(2.3, 0.96, 0.88), yaw=-0.05, quat=(math.cos(-0.025), 0.0, 0.0, math.sin(-0.025)), body_type="suv", paint=1),
        ],
        trees=[TreeSpec(pos=(6.0, -8.5, 0.0), h=5.0, crown_r=1.8, trunk_r=0.16, seed=1)],
        hedges=[HedgeSpec(pos=(18.0, 7.5, 0.0), rx=0.9, ry=0.9, h=1.2, seed=2)],
        poles=[CylinderSpec(kind="pole", pos=(8.0, -5.0, 2.0), gz=0.0, rad=0.08, half_h=2.0, pts=30)],
        trunks=[CylinderSpec(kind="trunk", pos=(6.0, -8.5, 1.2), gz=0.0, rad=0.16, half_h=1.2, pts=50)],
        path=path,
        stage1_dir=str(stage1_dir),
        building_points_path=str(bldg_npy),
        source_dataset="synthetic_fixture",
    )
    bp.save(stage1_dir / "scene_blueprint.json")

    # Synthetic reference RGB/depth maps (160x90) matching the 4 cameras.
    for ordinal, ref_idx in enumerate((0, 10, 21, 31)):
        rgb = np.full((90, 160, 3), 120, dtype=np.uint8)
        dep = np.full((90, 160), 14.0, dtype=np.float32)
        dep[:20, :] = 0.0  # sky region
        Image.fromarray(rgb).save(stage1_dir / "reference" / f"frame_{ordinal:02d}.jpg")
        np.save(stage1_dir / "depth_metric" / f"depth_{ref_idx:02d}.npy", dep)
    return bp, hf_npz, bldg_pts


def _verify_obj_mesh(path: Path) -> tuple[int, int]:
    verts, uvs, faces = 0, 0, 0
    for line in path.read_text(encoding="ascii").splitlines():
        if line.startswith("v "):
            vals = [float(x) for x in line.split()[1:4]]
            if not all(math.isfinite(v) for v in vals):
                raise AssertionError(f"Non-finite vertex in {path}: {vals}")
            verts += 1
        elif line.startswith("vt "):
            vals = [float(x) for x in line.split()[1:3]]
            if not all(math.isfinite(v) for v in vals):
                raise AssertionError(f"Non-finite UV in {path}: {vals}")
            uvs += 1
        elif line.startswith("f "):
            faces += 1
    if verts < 3 or faces < 1 or uvs < 3:
        raise AssertionError(f"Degenerate OBJ mesh {path}: v={verts}, vt={uvs}, f={faces}")
    return verts, faces


class TestReal2SimMj41(unittest.TestCase):
    def test_contracts_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            _make_synthetic_street_fixture(Path(tmp))
            loaded = SceneBlueprint.load(Path(tmp) / "stage1" / "scene_blueprint.json")
            self.assertEqual(loaded.scene_id, "synthetic_street")
            self.assertEqual(len(loaded.buildings), 1)
            self.assertAlmostEqual(loaded.buildings[0].yaw, math.radians(28.0), places=4)
            self.assertEqual(len(loaded.cars), 2)

    def test_stage1_generic_pcd_ingest_ascii_and_binary(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Ground plane + building wall + overhead bridge deck at z=2.5m.
            gx, gy = np.meshgrid(np.linspace(-6, 6, 30), np.linspace(-6, 6, 30), indexing="ij")
            ground = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])
            wall = _make_rotated_building_points(3.5, 4.0, 1.8, 1.2, 0.4, wall_h=3.6)
            ox, oy = np.meshgrid(np.linspace(-2.0, 2.0, 14), np.linspace(-2.0, 2.0, 14), indexing="ij")
            overhang = np.column_stack([ox.ravel(), oy.ravel(), np.full(ox.size, 2.5)])
            cloud = np.vstack([ground, wall, overhang]).astype(np.float32)

            ascii_pcd = root / "cloud_ascii.pcd"
            bin_pcd = root / "cloud_bin.pcd"
            _write_ascii_pcd(ascii_pcd, cloud)
            _write_binary_pcd(bin_pcd, cloud)

            _, xyz_a, _ = read_pcd(ascii_pcd)
            _, xyz_b, extras_b = read_pcd(bin_pcd)
            self.assertEqual(xyz_a.shape, cloud.shape)
            self.assertEqual(xyz_b.shape, cloud.shape)
            self.assertIn("intensity", extras_b)

            out_dir = root / "stage1_out"
            bp = ingest_point_cloud(ascii_pcd, out_dir, mode="generic", scene_id="generic_bridge")
            self.assertTrue((out_dir / "heightfield.npz").is_file())
            self.assertTrue((out_dir / "reference" / "frame_00.jpg").is_file())
            self.assertTrue((out_dir / "depth_metric" / "depth_31.npy").is_file())
            self.assertTrue(Path(bp.building_points_path).is_file())
            self.assertTrue(bp.overhang_points_path and Path(bp.overhang_points_path).is_file())

    def test_pbr_materials_and_procedural_assets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            tex_dir = root / "textures"
            tex_files = pbr_materials.generate_pbr_suite(tex_dir, size=256)
            self.assertGreaterEqual(len(tex_files), 18)
            mat_xml, light_xml = pbr_materials.build_material_and_lighting_xml(tex_dir)
            joined = "\n".join(mat_xml)
            self.assertIn('role="rgb"', joined)
            self.assertIn('role="normal"', joined)
            self.assertIn('role="orm"', joined)
            self.assertNotIn("colorspace", joined)
            self.assertGreaterEqual(len(light_xml), 1)

            for btype in ("sedan", "suv", "hatch"):
                parts = assets_procedural.generate_vehicle_mesh_set(btype, root / f"veh_{btype}")
                self.assertGreaterEqual(len(parts), 4)
                for p in parts.values():
                    _verify_obj_mesh(p)

            tree_parts = assets_procedural.generate_tree_mesh_set(root / "tree0", variant=0)
            self.assertGreaterEqual(len(tree_parts), 2)
            for p in tree_parts.values():
                _verify_obj_mesh(p)

            hedge_parts = assets_procedural.generate_hedge_mesh_set(root / "hedge0", variant=0)
            self.assertGreaterEqual(len(hedge_parts), 1)
            for p in hedge_parts.values():
                _verify_obj_mesh(p)

    def test_oriented_architecture_fit(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bp, hf_npz, bldg_pts = _make_synthetic_street_fixture(root)
            with np.load(hf_npz) as hf:
                z_grid = hf["z_grid"].copy()
                g_res = float(hf["g_res"])
            fitted = architecture_fit.fit_oriented_buildings(
                bldg_pts, z_grid, bp.bounds, g_res, fallback_buildings=bp.buildings
            )
            self.assertGreaterEqual(len(fitted), 1)
            # Check orientation is non-Manhattan (within 12 deg of 28 deg mod 90 deg).
            best_err = min(
                abs(((math.degrees(b.yaw) - 28.0 + 45.0) % 90.0) - 45.0)
                for b in fitted
            )
            self.assertLess(best_err, 12.0, f"Expected oriented building near 28 deg, got {[math.degrees(b.yaw) for b in fitted]}")
            meshes, _ = architecture_fit.build_architecture_meshes(fitted, root / "arch_meshes")
            self.assertTrue(any(k.startswith("bldg_wall_") for k in meshes))
            self.assertTrue(any(k.startswith("roof_") for k in meshes))
            for p in meshes.values():
                _verify_obj_mesh(p)

    def test_overhang_colliders_allow_underpass(self) -> None:
        gx, gy = np.meshgrid(np.linspace(-3.0, 3.0, 16), np.linspace(-3.0, 3.0, 16), indexing="ij")
        floor_pts = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])
        xs = np.linspace(-3.0, 3.0, 16)
        ys = np.linspace(-3.0, 3.0, 16)
        zs = np.array([2.4, 2.6, 2.8])
        xx, yy, zz = np.meshgrid(xs, ys, zs, indexing="ij")
        ceil_pts = np.stack([xx.ravel(), yy.ravel(), zz.ravel()], axis=-1)
        cloud = np.vstack([floor_pts, ceil_pts]).astype(np.float32)

        boxes = colliders.build_overhang_colliders(cloud, min_clearance_m=1.1)
        self.assertGreaterEqual(len(boxes), 1)
        for b in boxes:
            bottom_z = b.pos[2] - b.half[2]
            self.assertGreater(bottom_z, 1.5, f"Overhang collider blocks underpass: bottom_z={bottom_z}")

    def test_oriented_fence_and_car_anti_overlap(self) -> None:
        # Angled 32-deg brick garden wall should extract as a single oriented segment, not parallel slices.
        angle = math.radians(32.0)
        ca, sa = math.cos(angle), math.sin(angle)
        pts = []
        for s in np.linspace(-4.0, 4.0, 48):
            for z in np.linspace(0.4, 1.6, 8):
                pts.append([10.0 + s * ca, 2.0 + s * sa, z])
        wall_pts = np.asarray(pts, dtype=np.float32)
        z_grid = np.zeros((41, 41), dtype=np.float32)
        fences = _extract_fences(wall_pts, z_grid, (0.0, 20.0, -10.0, 10.0), 0.5)
        self.assertEqual(len(fences), 1, f"Expected 1 continuous angled fence, got {len(fences)}: {fences}")
        ang_err = abs(math.degrees(math.atan2(math.sin(fences[0].yaw - angle), math.cos(fences[0].yaw - angle))))
        ang_err = min(ang_err, 180.0 - ang_err)
        self.assertLess(ang_err, 6.0)
        self.assertGreater(fences[0].hx, 3.0)

        # Hedge overlapping a parked car OBB is pruned; overlapping tree trunk is pushed clear.
        car = CarSpec(
            pos=(10.0, 3.0, 0.7),
            gz=0.0,
            half=(2.2, 0.92, 0.70),
            yaw=0.0,
            quat=(1.0, 0.0, 0.0, 0.0),
        )
        trees = [TreeSpec(pos=(10.0, 3.2, 0.0), h=4.5, crown_r=1.6, trunk_r=0.16)]
        hedges = [
            HedgeSpec(pos=(10.2, 3.1, 0.0), rx=0.8, ry=0.8, h=1.1),
            HedgeSpec(pos=(10.2, -5.0, 0.0), rx=0.8, ry=0.8, h=1.1),
        ]
        clean_trees, clean_hedges = assets_procedural.filter_vegetation_against_cars(
            trees, hedges, [car], (0.0, 20.0, -10.0, 10.0)
        )
        self.assertEqual(len(clean_hedges), 1)
        self.assertAlmostEqual(clean_hedges[0].pos[1], -5.0, places=2)
        self.assertEqual(len(clean_trees), 1)
        self.assertGreater(abs(clean_trees[0].pos[1] - car.pos[1]), car.half[1] + 0.8)

    def test_end_to_end_filament_eval_stage3_and_portable_world_package(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bp, hf_npz, bldg_pts = _make_synthetic_street_fixture(root)

            # Build Round 3 assets + colliders
            ab = assets_procedural.build_scene_assets(bp, root / "assets_r3", mode="round3", building_pts=bldg_pts)
            r3_buildings = ab.buildings or bp.buildings
            cb = colliders.build_collider_bundle(bp, hf_npz, root / "colliders", buildings=r3_buildings, show_colliders=False)

            vis_xml = root / "vis.xml"
            vis_xml.write_text(pipeline.compose_scene_xml(bp, ab, None, show_visual=True, show_colliders=False), encoding="utf-8")
            final_xml = root / "final.xml"
            final_xml.write_text(pipeline.compose_scene_xml(bp, ab, cb, show_visual=True, show_colliders=False), encoding="utf-8")
            probe_xml = root / "probe.xml"
            probe_xml.write_text(
                pipeline.compose_scene_xml(bp, ab, cb, show_visual=True, show_colliders=False, include_free_probe=True),
                encoding="utf-8",
            )

            # Verify Filament PBR subprocess isolation across TWO back-to-back renders (zero MaterialInstance asserts!)
            opts = RenderOptions(width=160, height=90, render_depth=True)
            rgbs1, deps1 = filament_renderer.render_scene_views(vis_xml, bp.cameras, root / "render1", options=opts)
            self.assertEqual(len(rgbs1), 4)
            self.assertEqual(len(deps1), 4)
            rgbs2, _ = filament_renderer.render_scene_views(vis_xml, bp.cameras[:1], root / "render2", options=RenderOptions(width=160, height=90, render_depth=False))
            self.assertEqual(len(rgbs2), 1)
            self.assertGreater(np.asarray(Image.open(rgbs1[0])).std(), 5.0)

            # Verify upgraded masked Stage 2 evaluator
            ev = evaluator_masked.evaluate_round(Path(bp.stage1_dir), root / "render1", root / "eval1", "synthetic_r3")
            self.assertTrue(math.isfinite(ev.depth_mae_mean_m))
            self.assertTrue(math.isfinite(ev.masked_depth_mae_mean_m))
            self.assertGreaterEqual(ev.foreground_iou_mean, 0.0)
            self.assertLessEqual(ev.foreground_iou_mean, 1.0)
            self.assertEqual(len(ev.views), 4)

            # Verify Stage 3 physics verification (check_static + clearance + stance + overhang)
            s3 = colliders.run_stage3_verification(
                final_xml, probe_xml, bp, root / "stage3", duration_s=1.0, settle_s=0.25
            )
            self.assertTrue(s3.static_probe_passed, f"Stage 3 check_static failed: {s3.to_dict()}")
            self.assertLess(s3.static_probe_drift_m, 0.02)
            self.assertTrue(s3.overhang_test_passed, f"Overhang verification failed: {s3.overhang_test_details}")
            self.assertTrue(s3.quadruped_stance_passed, f"Quadruped stance failed: {s3.quadruped_stance_details}")

            # Export portable LingTu World Package, relocate it, delete original build dir, and prove portability!
            pkg_src = export_world_package(
                source_mjcf=final_xml,
                blueprint=bp,
                heightfield_npz=hf_npz,
                target_dir=root / "pkg_orig",
                world_id="synthetic_street_v1",
                buildings=r3_buildings,
                eval_summaries={"synthetic_r3": ev},
                stage3_report=s3,
            )
            with tempfile.TemporaryDirectory() as relocated_tmp:
                pkg_relocated = Path(relocated_tmp) / "synthetic_street_v1"
                shutil.copytree(pkg_src, pkg_relocated)
                shutil.rmtree(root / "assets_r3")
                shutil.rmtree(root / "colliders")

                manifest_text = (pkg_relocated / "world.package.yaml").read_text(encoding="utf-8")
                self.assertIn("schema: lingtu.sim.world-package.v1", manifest_text)
                self.assertIn("mjcf: physics/synthetic_street_v1.xml", manifest_text)
                proj = json.loads((pkg_relocated / "visual" / "world.visual-projection.json").read_text(encoding="utf-8"))
                self.assertEqual(proj["schema"], "lingtu.sim.world-visual-projection.v1")
                self.assertGreaterEqual(len(proj["terrain"]["assets"]), 3)

                relocated_mjcf = pkg_relocated / "physics" / "synthetic_street_v1.xml"
                model = mujoco.MjModel.from_xml_path(str(relocated_mjcf))
                self.assertGreater(model.ngeom, 5)

                smoke = pipeline.run_quadruped_smoke_test(relocated_mjcf, bp, sim_duration_s=2.8, settle_s=0.35)
                self.assertTrue(smoke["passed"], f"Quadruped smoke test failed: {smoke}")


if __name__ == "__main__":
    unittest.main()
