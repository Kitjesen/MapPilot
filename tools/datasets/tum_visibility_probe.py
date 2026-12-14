"""Test visibility of an earlier RGB-D surface. No object identity or motion decisions."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any, cast

import numpy as np
from PIL import Image
from tools.datasets.tum_rgbd_probe import INTRINSICS, _associate, _indexed, _nearest_pose, _poses

from memory.spatial.visibility import reference_points, review_change, review_surface


def probe(
    sequence: Path,
    reference: int,
    patch: tuple[int, int, int, int],
    *,
    start: int,
    stop: int,
    step: int,
    margin_m: float,
    range_m: float,
    anchor_patch: tuple[int, int, int, int] | None = None,
) -> dict[str, Any]:
    """Run the same geometric review for a half-open range of TUM Freiburg 1 frame pairs."""
    pairs = _associate(_indexed(sequence / "rgb.txt"), _indexed(sequence / "depth.txt"), 0.02)
    poses = _poses(sequence / "groundtruth.txt")
    k = INTRINSICS
    intrinsics = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1]])

    def frame(index: int) -> tuple[np.ndarray, np.ndarray]:
        pair = pairs[index]
        pose = _nearest_pose(cast(float, pair["rgb_timestamp"]), poses, 0.05)
        if pose is None:
            raise ValueError(f"no matching pose for pair {index}")
        with Image.open(str(pair["depth"])) as image:
            depth = np.asarray(image, dtype=np.float64) / k["depth_scale"]
        return depth, pose[1]

    if margin_m < 0 or range_m <= 0 or step <= 0 or not (0 <= reference < start < stop <= len(pairs)):
        raise ValueError("expected positive step and depth range, nonnegative margin, and reference < start < stop")
    initial, transform = frame(reference)
    points = reference_points(initial, intrinsics, transform, patch)
    anchor = reference_points(initial, intrinsics, transform, anchor_patch) if anchor_patch else None
    frames: list[dict[str, Any]] = []
    for index in range(start, stop, step):
        depth, transform = frame(index)
        review = review_surface(points, depth, intrinsics, transform, margin_m=margin_m, range_m=range_m)
        row = {"pair": index, "status": review["status"], "counts": review["counts"]}
        if anchor is not None:
            nearby = review_surface(anchor, depth, intrinsics, transform, margin_m=margin_m, range_m=range_m)
            row.update(
                change=review_change(review, nearby, margin_m=margin_m),
                delta_m=review["delta_m"],
                anchor_delta_m=nearby["delta_m"],
                anchor_counts=nearby["counts"],
            )
        frames.append(row)
    result: dict[str, Any] = {
        "sequence": sequence.name,
        "reference": reference,
        "patch_xyxy": patch,
        "reference_points": len(points),
        "margin_m": margin_m,
        "range_m": range_m,
        "counts": dict(Counter(f["status"] for f in frames)),
        "frames": frames,
    }
    if anchor is not None:
        result.update(
            anchor_patch_xyxy=anchor_patch,
            anchor_points=len(anchor),
            changes=dict(Counter(f["change"] for f in frames)),
        )
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence", type=Path)
    parser.add_argument("--reference", type=int, required=True)
    parser.add_argument("--patch", type=int, nargs=4, required=True, metavar=("X0", "Y0", "X1", "Y1"))
    parser.add_argument(
        "--anchor-patch",
        type=int,
        nargs=4,
        metavar=("X0", "Y0", "X1", "Y1"),
        help="Nearby stable surface in the reference frame for distinguishing clearance from a shared depth shift.",
    )
    parser.add_argument("--start", type=int, required=True)
    parser.add_argument("--stop", type=int, required=True)
    parser.add_argument("--step", type=int, default=1)
    parser.add_argument("--margin-m", type=float, required=True)
    parser.add_argument("--range-m", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = probe(
        args.sequence,
        args.reference,
        tuple(args.patch),
        start=args.start,
        stop=args.stop,
        step=args.step,
        margin_m=args.margin_m,
        range_m=args.range_m,
        anchor_patch=tuple(args.anchor_patch) if args.anchor_patch else None,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print(json.dumps(result.get("changes", result["counts"])))


if __name__ == "__main__":
    main()
