"""Evidence for a past surface must survive occlusion and missing depth."""

import numpy as np
import pytest
from PIL import Image
from tools.datasets.tum_visibility_probe import probe, reference_points, review_change, review_surface

K = np.array([[20, 0, 10], [0, 20, 10], [0, 0, 1.0]])
ORIGIN = np.eye(4)


@pytest.mark.parametrize(
    ("depth", "status"),
    [
        (0.6, "blocked"),
        (1.01, "surface"),
        (1.3, "through"),
        (0, "unknown"),
        (float("nan"), "unknown"),
        (3, "unknown"),
    ],
)
def test_old_surface(depth, status):
    points = reference_points(np.ones((21, 21)), K, ORIGIN, (8, 8, 12, 12))
    result = review_surface(points, np.full((21, 21), depth), K, ORIGIN, margin_m=0.02, range_m=2.5)
    assert result["status"] == status and result["counts"] == {status: 25}


def test_shifted_camera():
    reference = np.ones((21, 21))
    reference[10, 10] = 0
    points = reference_points(reference, K, ORIGIN, (8, 8, 12, 12))
    # Translating the camera 25 cm shifts this patch five pixels to the left.
    pose = np.eye(4)
    pose[0, 3] = 0.25
    current = np.full((21, 21), 1.5)
    current[:, 3:8] = 1
    current[:, 3:5] = 0.5
    result = review_surface(points, current, K, pose, margin_m=0.02, range_m=2.5)
    assert result["status"] == "partial"
    assert result["counts"] == {"blocked": 10, "surface": 14}
    pose[0, 3] = 1.0
    assert review_surface(points, current, K, pose, margin_m=0.02, range_m=2.5)["status"] == "outside"


def test_no_reference_depth():
    points = reference_points(np.zeros((21, 21)), K, ORIGIN, (8, 8, 12, 12))
    assert review_surface(points, np.ones((21, 21)), K, ORIGIN, margin_m=0.02, range_m=2.5)["status"] == "unknown"


def test_turned_away():
    points = reference_points(np.ones((21, 21)), K, ORIGIN, (8, 8, 12, 12))
    pose = np.diag([-1, 1, -1, 1])
    assert review_surface(points, np.ones((21, 21)), K, pose, margin_m=0.02, range_m=2.5)["status"] == "outside"


@pytest.mark.parametrize(
    ("observed", "support", "result"),
    [
        (1.03, 1.03, "unresolved"),
        (1.25, 1.03, "clear_patch"),
        (1.25, 0.0, "unresolved"),
        (1.25, 0.7, "unresolved"),
        (0.7, 1.0, "blocked"),
    ],
)
def test_relative_depth(observed, support, result):
    points = reference_points(np.ones((21, 21)), K, ORIGIN, (8, 8, 12, 12))
    target, nearby = [
        review_surface(points, np.full((21, 21), d), K, ORIGIN, margin_m=0.02, range_m=2.5) for d in (observed, support)
    ]
    assert review_change(target, nearby, margin_m=0.02) == result


def test_anchor_replay(tmp_path):
    # The first revisit shifts the whole desk. The next changes only the target patch.
    frames = [np.full((12, 16), raw, dtype=np.uint16) for raw in (5000, 5250, 5000)]
    frames[2][:, :8] = 6200
    for i, depth in enumerate(frames):
        Image.fromarray(depth).save(tmp_path / f"{i}.png")
    index = "".join(f"{i} {i}.png\n" for i in range(3))
    (tmp_path / "rgb.txt").write_text(index)
    (tmp_path / "depth.txt").write_text(index)
    (tmp_path / "groundtruth.txt").write_text("".join(f"{i} 0 0 0 0 0 0 1\n" for i in range(3)))
    result = probe(
        tmp_path,
        0,
        (1, 2, 5, 6),
        start=1,
        stop=3,
        step=1,
        margin_m=0.02,
        range_m=2.5,
        anchor_patch=(9, 2, 13, 6),
    )
    assert result["counts"] == {"through": 2}
    assert result["changes"] == {"unresolved": 1, "clear_patch": 1}
    assert result["frames"][0]["anchor_counts"] == {"through": 25}
    assert result["frames"][1]["anchor_counts"] == {"surface": 25}
