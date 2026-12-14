"""Replay the Bonn removing_nonobstructing_box sequence against a marked box face and floor patch."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from collections.abc import Callable
from pathlib import Path
from typing import Any
from zipfile import ZipFile

import cv2
import numpy as np
from tools.datasets.tum_visibility_probe import reference_points, review_change, review_surface

# Bonn publishes intrinsics for registered RGB and depth. Coordinates below are rectified pixels.
K = np.array([[542.822841, 0, 315.593520], [0, 542.576870, 237.756098], [0, 0, 1.0]])
DISTORTION = np.array([0.039903, -0.099343, -0.000730, -0.000144, 0.0])
REFERENCE = 98
BOX = (295, 356, 343, 391)
FLOOR = (128, 366, 167, 397)
WINDOWS = {"before": (99, 170), "covered": (190, 210), "transition": (211, 269), "after": (295, 405)}


def _camera_estimator(
    gray: np.ndarray, depth: np.ndarray
) -> Callable[[np.ndarray], tuple[np.ndarray, int, float] | None]:
    # The marker trajectory is not an optical camera pose. Register against the fixed room,
    # excluding the movable box in the reference image from the pose correspondences.
    mask = np.full_like(gray, 255)
    mask[273:470, 178:433] = 0
    sift = cv2.SIFT.create()
    rectified = np.zeros(5)
    keys, features = sift.detectAndCompute(gray, mask)
    full_frame = np.full_like(gray, 255)
    uv = np.array([key.pt for key in keys])
    u, v = np.rint(uv).astype(int).T
    z = depth[v, u]
    rays = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(K).T
    cloud = (rays * z[:, None])[z > 0]
    features = features[z > 0]
    matcher = cv2.BFMatcher()

    def estimate(frame: np.ndarray) -> tuple[np.ndarray, int, float] | None:
        keys, desc = sift.detectAndCompute(frame, full_frame)
        if desc is None or len(desc) < 2:
            return None
        pairs = matcher.knnMatch(features, desc, k=2)
        good = [a for a, b in pairs if a.distance < 0.75 * b.distance]
        if len(good) < 6:
            return None
        xyz = cloud[[a.queryIdx for a in good]]
        uv = np.array([keys[a.trainIdx].pt for a in good])
        ok, r, t, idx = cv2.solvePnPRansac(
            xyz, uv, K, rectified, iterationsCount=200, reprojectionError=3.0, confidence=0.999, flags=cv2.SOLVEPNP_EPNP
        )
        if not ok or idx is None or len(idx) < 6:
            return None
        xyz, uv = xyz[idx[:, 0]], uv[idx[:, 0]]
        r, t = cv2.solvePnPRefineLM(xyz, uv, K, rectified, r, t)
        transform = np.eye(4)
        transform[:3, :3] = cv2.Rodrigues(r)[0].T
        transform[:3, 3] = -transform[:3, :3] @ t[:, 0]
        predicted = cv2.projectPoints(xyz, r, t, K, rectified)[0].reshape(-1, 2)
        error = np.linalg.norm(predicted - uv, axis=1)
        return transform, len(idx), float(np.median(error))

    return estimate


def probe(archive: Path, *, margin_m: float = 0.02) -> dict[str, Any]:
    """Apply the fixed replay protocol to the original ZIP without extracting the images."""
    prefix = "rgbd_bonn_removing_nonobstructing_box/"
    mx, my = cv2.initUndistortRectifyMap(K, DISTORTION, np.eye(3), K, (640, 480), cv2.CV_32FC1)
    rows: list[dict[str, Any]] = []
    with ZipFile(archive) as source:

        def names(channel: str) -> list[str]:
            return sorted(n for n in source.namelist() if n.startswith(prefix + channel + "/") and n.endswith(".png"))

        rgb, depths = names("rgb"), names("depth")
        if len(rgb) < 428 or not depths:
            raise ValueError(f"Expected the original {prefix} RGB-D recording")
        times = np.array([float(Path(n).stem) for n in depths])
        stamps = [float(Path(n).stem) for n in rgb]

        def frame(i: int) -> tuple[np.ndarray, np.ndarray, float]:
            j = int(np.argmin(abs(times - stamps[i])))
            if abs(times[j] - stamps[i]) >= 0.02:
                raise ValueError(f"Missing corresponding depth at RGB frame {i}")
            gray = cv2.imdecode(np.frombuffer(source.read(rgb[i]), np.uint8), cv2.IMREAD_GRAYSCALE)
            raw = cv2.imdecode(np.frombuffer(source.read(depths[j]), np.uint8), cv2.IMREAD_UNCHANGED)
            depth = cv2.remap(raw, mx, my, cv2.INTER_NEAREST).astype(float) / 5000
            return cv2.remap(gray, mx, my, cv2.INTER_LINEAR), depth, float(times[j])

        image, initial, _ = frame(REFERENCE)
        target, anchor = (reference_points(initial, K, np.eye(4), patch) for patch in (BOX, FLOOR))
        estimate = _camera_estimator(image, initial)
        for i in range(REFERENCE, 428):
            gray, depth, stamp = frame(i)
            row: dict[str, Any] = {
                "id": i,
                "t": round(stamps[i] - stamps[0], 4),
                "stamp": stamps[i],
                "depth_stamp": stamp,
                "raw": "no_pose",
                "result": "no_pose",
            }
            pose = estimate(gray)
            if pose is not None:
                tf, inliers, error = pose
                a, b = (review_surface(p, depth, K, tf, margin_m=margin_m, range_m=4.0) for p in (target, anchor))
                row.update(
                    inliers=inliers,
                    error_px=round(error, 3),
                    tf=tf.tolist(),
                    target=a,
                    anchor=b,
                    raw=a["status"],
                    result=review_change(a, b, margin_m=margin_m),
                )
            rows.append(row)
    groups = {}
    for name, (lo, hi) in WINDOWS.items():
        batch = [r for r in rows if lo <= r["id"] <= hi]
        groups[name] = {
            "first": lo,
            "last": hi,
            "total": len(batch),
            "counts": dict(Counter(r["result"] for r in batch)),
            "raw": dict(Counter(r["raw"] for r in batch)),
        }
    return {
        "sequence": prefix.rstrip("/"),
        "reference": REFERENCE,
        "patch": BOX,
        "anchor": FLOOR,
        "intrinsics": K.tolist(),
        "distortion": DISTORTION.tolist(),
        "margin_m": margin_m,
        "source": "https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset/",
        "pose": "SIFT and PnP using depth of the reference room, excluding the box.",
        "groups": groups,
        "records": rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    cv2.setRNGSeed(1212)
    result = probe(args.archive)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result) + "\n", encoding="utf8")
    print(json.dumps(result["groups"], indent=2))


if __name__ == "__main__":
    main()
