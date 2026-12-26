"""Align the two local SemanticKITTI subsets for outdoor_local.rs. No label filtering."""

from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "datasets/slam/semantic-kitti-sample/raw/dataset/sequences"
OUT = ROOT / "build/outdoor-audit/local"


def matrix(values):
    result = np.eye(4)
    result[:3] = np.asarray(values).reshape(3, 4)
    return result


def prepare(seq: str):
    src = DATA / seq
    dest = OUT / seq
    dest.mkdir(parents=True, exist_ok=True)
    tr = next(x for x in (src / "calib.txt").read_text().splitlines() if x.startswith("Tr:"))
    extrinsic = matrix(np.fromstring(tr[3:], sep=" "))
    poses = np.loadtxt(src / "poses.txt")
    times = np.loadtxt(src / "times.txt")
    metadata = []
    for idx, file in enumerate(sorted((src / "velodyne").glob("*.bin"))):
        tf = np.linalg.inv(extrinsic) @ matrix(poses[idx]) @ extrinsic
        raw = np.fromfile(file, "<f4").reshape(-1, 4)[:, :3]
        labels = np.fromfile(src / "labels" / file.with_suffix(".label").name, "<u4") & 65535
        # Keep the full local planning extent with margin. Outside rays are cropped
        # here, so this measures geometric classification, not sensor fidelity.
        keep = np.sum(raw[:, :2] ** 2, axis=1) <= 10**2
        xyz = raw[keep].astype(np.float64) @ tf[:3, :3].T + tf[:3, 3]
        np.column_stack([xyz, labels[keep]]).astype("<f4").tofile(dest / file.name)
        yaw = np.arctan2(tf[1, 0], tf[0, 0])
        metadata.append([idx, times[idx] + 10, *tf[:3, 3], yaw])
    np.savetxt(dest / "poses.txt", metadata, fmt="%.12g")
    print(seq, len(metadata))


if __name__ == "__main__":
    for sequence in ("00", "08"):
        prepare(sequence)
