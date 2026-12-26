"""CLI entry point for pure-simulation VLN dataset generation."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

# Support direct invocation: `python sim/scripts/vln/generate_dataset.py ...`
_REPO_ROOT = str(Path(__file__).resolve().parents[3])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from sim.tools.vln_sim.contracts import CameraModelSpec, read_json
from sim.tools.vln_sim.pipeline import generate_vln_dataset

_CAMERA_PRESETS: dict[str, CameraModelSpec] = {
    "pinhole": CameraModelSpec(model="pinhole", width=480, height=270, hfov_deg=110.0),
    "fisheye": CameraModelSpec(model="fisheye", width=480, height=270, hfov_deg=140.0),
    "panorama": CameraModelSpec(model="panorama", width=512, height=256, hfov_deg=360.0),
}


def _resolve_camera(
    raw: str,
    *,
    width: int | None = None,
    height: int | None = None,
    hfov_deg: float | None = None,
) -> CameraModelSpec:
    if raw in _CAMERA_PRESETS:
        base = _CAMERA_PRESETS[raw]
    else:
        path = Path(raw)
        if not path.is_file():
            raise ValueError(
                f"unknown camera preset {raw!r}; expected one of {sorted(_CAMERA_PRESETS)} or a JSON file"
            )
        base = CameraModelSpec.from_dict(read_json(path))

    return CameraModelSpec(
        model=base.model,
        width=int(width) if width is not None else base.width,
        height=int(height) if height is not None else base.height,
        hfov_deg=float(hfov_deg) if hfov_deg is not None else base.hfov_deg,
        mount_xyz=base.mount_xyz,
        mount_pitch_deg=base.mount_pitch_deg,
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate sharded pure-simulation VLN episodes with Z-buffered labels."
    )
    parser.add_argument(
        "--worlds",
        nargs="+",
        default=["office_floor_3000m2"],
        help="Built-in world IDs (e.g. office_floor_3000m2 factory_park_hf).",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        default=1,
        help="Number of mutated seeds per world.",
    )
    parser.add_argument(
        "--episodes",
        type=int,
        default=4,
        help="Target episodes per mutated world seed.",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path("artifacts/vln_dataset"),
        help="Output directory for shards/, index.jsonl, qa/, and summary.json.",
    )
    parser.add_argument(
        "--camera",
        type=str,
        default="pinhole",
        help="Camera preset (pinhole|fisheye|panorama) or path to a CameraModelSpec JSON.",
    )
    parser.add_argument("--width", type=int, default=None, help="Optional camera width override.")
    parser.add_argument("--height", type=int, default=None, help="Optional camera height override.")
    parser.add_argument("--hfov", type=float, default=None, help="Optional horizontal FOV override.")
    parser.add_argument(
        "--backend",
        choices=("auto", "filament", "classic"),
        default="auto",
        help="MuJoCo offscreen render backend.",
    )
    parser.add_argument(
        "--gait-bank",
        type=str,
        default=None,
        help="Path to .npz gait bank, or 'thunder' / 'analytic' (default: auto Thunder V4).",
    )
    parser.add_argument("--base-seed", type=int, default=20261225, help="Base RNG seed.")
    parser.add_argument("--obstacle-count", type=int, default=None, help="Random obstacles per world.")
    parser.add_argument("--crowd-count", type=int, default=None, help="Pedestrian actors per world.")
    parser.add_argument("--no-detour", action="store_true", help="Disable two-pass adversarial blocks.")
    parser.add_argument("--no-depth", action="store_true", help="Disable depth rendering and Z-buffer.")
    parser.add_argument("--no-isp", action="store_true", help="Disable ISP camera degradation.")
    parser.add_argument("--speed", type=float, default=0.8, help="Nominal walking speed (m/s).")
    parser.add_argument("--keep-work-dir", action="store_true", help="Preserve intermediate _work files.")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    camera = _resolve_camera(
        args.camera, width=args.width, height=args.height, hfov_deg=args.hfov
    )
    overrides: dict[str, Any] = {}
    if args.obstacle_count is not None:
        overrides["obstacle_count"] = int(args.obstacle_count)
    if args.crowd_count is not None:
        overrides["crowd_count"] = int(args.crowd_count)
    if args.no_detour:
        overrides["adversarial_block_enabled"] = False

    summary = generate_vln_dataset(
        args.worlds,
        seeds_per_world=args.seeds,
        episodes_per_world=args.episodes,
        out_dir=args.out_dir,
        camera=camera,
        recipe_overrides=overrides or None,
        gait_bank=args.gait_bank,
        backend=args.backend,
        render_depth=not args.no_depth,
        base_seed=args.base_seed,
        isp_enabled=not args.no_isp,
        speed_mps=args.speed,
        keep_work_dir=args.keep_work_dir,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
