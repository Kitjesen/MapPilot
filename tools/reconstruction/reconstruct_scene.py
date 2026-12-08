#!/usr/bin/env python3
"""LingTu 3D Scene Builder CLI (CPU structural GLB + RTX 5090 1:1 video 3DGS).

Examples:
  # 1) Check local/workstation GPU and 3DGS toolchain readiness
  python tools/reconstruction/reconstruct_scene.py --check

  # 2) Zero-GPU architectural scene.glb from any saved map.pcd
  python tools/reconstruction/reconstruct_scene.py --pcd maps/office/map.pcd --output-dir maps/office

  # 3) RTX 5090 1:1 video reconstruction aligned onto metric map.pcd
  python tools/reconstruction/reconstruct_scene.py --video walk.mp4 --pcd maps/office/map.pcd --output-dir maps/office

  # 4) Convert and Sim(3)-align an existing 3DGS .ply into scene.splat + scene.glb
  python tools/reconstruction/reconstruct_scene.py --ply raw_gs.ply --pcd maps/office/map.pcd --output-dir maps/office
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT_DIR / "src"
for _path in (ROOT_DIR, SRC_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Build LingTu Web 3D scene assets (scene.glb + scene.splat).",
    )
    parser.add_argument("--check", action="store_true", help="Inspect GPU & toolchain readiness and exit")
    parser.add_argument("--pcd", type=Path, help="Input metric LingTu map.pcd")
    parser.add_argument("--video", type=Path, help="Input RGB video (.mp4/.mov) for 5090 1:1 3DGS reconstruction")
    parser.add_argument("--ply", type=Path, help="Existing 3DGS .ply to align and pack into scene.splat")
    parser.add_argument("--output-dir", type=Path, help="Target map directory for scene.glb / scene.splat")
    parser.add_argument("--cell-size", type=float, default=0.14, help="Structural mesh XY resolution in meters")
    parser.add_argument("--max-height", type=float, default=2.6, help="Maximum wall height above floor in meters")
    parser.add_argument("--fps", type=float, default=2.0, help="Frame extraction rate for video input")
    parser.add_argument("--max-frames", type=int, default=240, help="Max keyframes extracted from video")
    parser.add_argument("--iterations", type=int, default=15000, help="3DGS training iterations on GPU")
    parser.add_argument("--method", default="splatfacto", help="nerfstudio method (splatfacto / splatfacto-big)")
    parser.add_argument("--max-splats", type=int, default=500000, help="Max Gaussians packed into scene.splat")
    parser.add_argument("--no-align", action="store_true", help="Skip Sim(3)+ICP alignment onto --pcd")
    return parser


def main(argv: list[str] | None = None) -> int:
    from perception.reconstruction.structural_mesh import (
        StructuralMeshConfig,
        build_structural_glb_from_pcd,
    )
    from tools.reconstruction.video_scene_pipeline import (
        VideoReconOptions,
        probe_toolchain,
        reconstruct_from_video,
    )

    args = build_parser().parse_args(argv)
    if args.check:
        print(json.dumps(probe_toolchain().to_dict(), indent=2))
        return 0

    if not args.pcd and not args.video and not args.ply:
        print("Specify --check, --pcd, --video, or --ply.", file=sys.stderr)
        return 2

    out_dir = args.output_dir
    if out_dir is None:
        if args.pcd is not None:
            out_dir = args.pcd.parent
        elif args.video is not None:
            out_dir = args.video.parent / f"{args.video.stem}_scene"
        else:
            out_dir = args.ply.parent

    mesh_cfg = StructuralMeshConfig(
        cell_size_m=float(args.cell_size),
        max_wall_height_m=float(args.max_height),
    )

    if args.video is None and args.ply is None:
        stats = build_structural_glb_from_pcd(args.pcd, out_dir, config=mesh_cfg)
        print(
            json.dumps(
                {
                    "ok": True,
                    "mode": "cpu_structural_glb",
                    "mesh_path": str(stats.output_path),
                    "manifest_path": str(out_dir / "scene_manifest.json"),
                    **stats.to_manifest_entry(),
                },
                indent=2,
            )
        )
        return 0

    opts = VideoReconOptions(
        target_fps=float(args.fps),
        max_frames=int(args.max_frames),
        max_iterations=int(args.iterations),
        method=str(args.method),
        max_splats=int(args.max_splats),
        align_to_pcd=not bool(args.no_align),
        mesh_config=mesh_cfg,
    )
    summary = reconstruct_from_video(
        args.video or args.ply,
        out_dir,
        reference_pcd_path=args.pcd,
        existing_ply_path=args.ply,
        options=opts,
    )
    print(json.dumps({"ok": True, **summary.to_dict()}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
