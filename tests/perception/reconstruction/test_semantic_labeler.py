"""Precision and parity tests for vectorized SemanticLabeler.label_cloud."""

from __future__ import annotations

import json

import numpy as np

from perception.reconstruction.semantic_labeler import LABEL_BACKGROUND, SemanticLabeler


def _ref_nearest_label(points: np.ndarray, objects: list[dict]) -> list[str]:
    out = [LABEL_BACKGROUND] * len(points)
    for j in range(len(points)):
        best_dist = float("inf")
        best_label = LABEL_BACKGROUND
        for obj in objects:
            dist = float(np.linalg.norm(points[j].astype(np.float64) - np.asarray(obj["position"], dtype=np.float64)))
            if dist < obj["radius"] and dist < best_dist:
                best_dist = dist
                best_label = obj["label"]
        out[j] = best_label
    return out


# Overlapping objects with negative coords, exact ties, and repeated labels match nearest-within-radius.
def test_overlapping_objects_nearest() -> None:
    objs = [
        {"label": "chair", "position": [-1.0, 0.0, 0.0], "extent": [1.0, 1.0, 1.0]},  # radius 1.5
        {"label": "table", "position": [1.0, 0.0, 0.0], "extent": [1.0, 1.0, 1.0]},   # radius 1.5
        {"label": "chair", "position": [3.0, 0.0, 0.0], "extent": [0.8, 0.8, 0.8]},   # radius 1.2
        {"label": "lamp", "position": [2.4, 0.0, 0.0], "extent": [0.8, 0.8, 0.8]},    # radius 1.2
    ]
    labeler = SemanticLabeler()
    assert labeler.update_from_scene_graph(json.dumps({"objects": objs})) == 4

    pts = np.array(
        [
            [-1.2, 0.0, 0.0],  # inside first chair
            [0.0, 0.0, 0.0],   # exact tie between chair (-1) and table (+1) -> earlier wins ("chair")
            [0.2, 0.0, 0.0],   # closer to table
            [2.9, 0.0, 0.0],   # closer to second chair than lamp -> must stay "chair"
            [2.5, 0.0, 0.0],   # closer to lamp than second chair
            [10.0, 0.0, 0.0],  # outside all radii -> background
        ],
        dtype=np.float32,
    )
    xyzrgb = np.hstack([pts, np.zeros((len(pts), 3), dtype=np.float32)])

    got_6 = labeler.label_cloud(xyzrgb)
    got_3 = labeler.label_cloud(pts)
    expected = ["chair", "chair", "table", "chair", "lamp", LABEL_BACKGROUND]
    assert got_6 == expected
    assert got_3 == expected

    # Randomized parity check across 500 points and 12 overlapping objects.
    rng = np.random.default_rng(99)
    rand_objs = [
        {
            "label": f"cls_{i}",
            "position": rng.uniform(-2.0, 2.0, size=3).tolist(),
            "extent": rng.uniform(0.4, 1.5, size=3).tolist(),
        }
        for i in range(12)
    ]
    labeler.update_from_scene_graph(json.dumps({"objects": rand_objs}))
    rand_pts = rng.uniform(-3.0, 3.0, size=(500, 3)).astype(np.float32)
    assert labeler.label_cloud(rand_pts) == _ref_nearest_label(rand_pts, labeler._objects)
