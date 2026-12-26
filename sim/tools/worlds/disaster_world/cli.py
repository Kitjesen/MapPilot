"""CLI entrypoint to generate photorealistic DisasterWorld-style 3D scenes & LingTu packages (v2)."""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

from .asset_prep import prepare_procedural_templates
from .layout import generate_plan, write_damage_map_svg
from .schema import SceneConfig

DEFAULT_BLENDER = Path(r"C:\Program Files\Blender Foundation\Blender 4.5\blender.exe")


def _find_blender(explicit: str | None) -> Path:
    if explicit:
        return Path(explicit)
    which = shutil.which("blender")
    if which:
        return Path(which)
    if DEFAULT_BLENDER.is_file():
        return DEFAULT_BLENDER
    raise FileNotFoundError("Blender 4.5 executable not found; pass --blender <path>")


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate photorealistic 1 km DisasterWorld scenes + LingTu packages.")
    ap.add_argument("--disaster", choices=["earthquake", "fire", "hurricane", "tornado"], default="earthquake")
    ap.add_argument("--locality", choices=["urban", "suburban"], default="urban")
    ap.add_argument("--level", type=int, choices=[0, 1, 2, 3], default=3)
    ap.add_argument("--size", type=float, default=1000.0)
    ap.add_argument("--terrain", choices=["flat", "gentle", "rolling", "hilly"], default="gentle")
    ap.add_argument("--seed", type=int, default=20261224)
    ap.add_argument("--survivors", type=int, default=48)
    ap.add_argument("--secondary-fire", action="store_true", default=False)
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--no-lingtu-package", action="store_true")
    ap.add_argument("--save-blend", action="store_true")
    ap.add_argument("--render-cycles", action="store_true", help="Render 4 RTX Cycles OptiX hero stills.")
    ap.add_argument("--cycles-samples", type=int, default=48)
    ap.add_argument("--preview-glb", action="store_true", help="Export lightweight <30MB scene_preview.glb.")
    ap.add_argument("--skip-full-glb", action="store_true", help="Skip exporting heavy full-res scene.glb.")
    ap.add_argument("--skip-usdc", action="store_true", help="Skip exporting heavy geometry.usdc.")
    ap.add_argument("--blender", type=str, default=None)
    ap.add_argument("--out-dir", type=str, default=None)
    args = ap.parse_args()

    cfg = SceneConfig(
        disaster=args.disaster,
        locality=args.locality,
        level=args.level,
        size_m=args.size,
        terrain=args.terrain,
        seed=args.seed,
        survivor_count=args.survivors,
        secondary_fire=args.secondary_fire,
        physics_frames=96,
    )

    repo_root = Path(__file__).resolve().parents[4]
    out_dir = Path(args.out_dir).resolve() if args.out_dir else (repo_root / "sim" / "output" / "disaster_world" / cfg.world_slug())
    out_dir.mkdir(parents=True, exist_ok=True)
    cache_dir = repo_root / "sim" / "output" / "disaster_world" / "_asset_cache"

    print(f"[1/4] Generating non-uniform 1 km layout & disaster field: {cfg.world_slug()}", flush=True)
    plan = generate_plan(cfg)
    plan_path = out_dir / "plan.json"
    plan_path.write_text(json.dumps(plan, indent=2), encoding="utf-8")
    write_damage_map_svg(plan, out_dir / "damage_map.svg")
    print("      Summary:", json.dumps(plan["summary"], ensure_ascii=False), flush=True)

    if args.plan_only:
        print(f"Plan-only complete: {out_dir}")
        return

    print("[2/4] Preparing 1024px multi-channel PBR maps & sculpted car/tree/CC0 templates", flush=True)
    prepare_procedural_templates(repo_root, cache_dir, pbr_size=1024)
    tpl_path = cache_dir / "asset_templates.json"

    blender_exe = _find_blender(args.blender)
    builder_py = Path(__file__).resolve().parent / "blender_builder.py"
    print(f"[3/4] Running Blender 4.5 photorealistic build + terrain Bullet settling + BVH raycast via {blender_exe}", flush=True)
    cmd = [
        str(blender_exe),
        "--background",
        "--python-exit-code",
        "1",
        "--python",
        str(builder_py),
        "--",
        "--plan",
        str(plan_path),
        "--templates",
        str(tpl_path),
        "--out-dir",
        str(out_dir),
        "--cycles-samples",
        str(args.cycles_samples),
    ]
    if args.save_blend:
        cmd.append("--save-blend")
    if args.render_cycles:
        cmd.append("--render-cycles")
    if args.preview_glb:
        cmd.append("--preview-glb")
    if args.skip_full_glb:
        cmd.append("--skip-full-glb")
    if args.skip_usdc:
        cmd.append("--skip-usdc")
    proc = subprocess.run(cmd, check=False)
    if proc.returncode != 0:
        sys.exit(proc.returncode)

    # Re-read plan updated with BVH-verified candidates & variants, and refresh SVG damage map!
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    write_damage_map_svg(plan, out_dir / "damage_map.svg")
    build_meta = json.loads((out_dir / "build_meta.json").read_text(encoding="utf-8"))
    print(
        f"      Exported GLB={build_meta['glb_bytes']/1e6:.2f}MB, "
        f"PreviewGLB={build_meta.get('preview_glb_bytes', 0)/1e6:.2f}MB, "
        f"USDC={build_meta['geometry_usdc_bytes']/1e6:.2f}MB, "
        f"SettledDebris={build_meta['settled_debris_count']}, "
        f"CyclesRenders={len(build_meta.get('cycles_renders', []))}",
        flush=True,
    )

    if not args.no_lingtu_package:
        from .lingtu_export import export_lingtu_packages

        print("[4/4] Packaging full-parity LingTu WorldPackage & ScenarioPackage", flush=True)
        paths = export_lingtu_packages(plan, build_meta, repo_root)
        print(f"      WorldPackage:    {paths['world_dir']}", flush=True)
        print(f"      ScenarioPackage: {paths['scenario_dir']}", flush=True)


if __name__ == "__main__":
    main()
