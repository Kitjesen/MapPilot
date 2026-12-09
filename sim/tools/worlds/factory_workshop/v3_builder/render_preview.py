"""Render multi-angle studio & robot-eye preview shots of factory_workshop@3.0.0."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path

import cv2
import mujoco
import numpy as np

os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0"

REPO_ROOT = Path(__file__).resolve().parents[5]
DEFAULT_XML = REPO_ROOT / "sim/packages/worlds/factory_workshop/3.0.0/physics/campus.xml"

# (filename, title, eye_xyz, lookat_xyz, fovy)
_VIEWS: tuple[tuple[str, str, tuple[float, float, float], tuple[float, float, float], float], ...] = (
    ("01_entrance_to_office.png", "1. Hallway -> Office Glass Portal", (61.5, 22.0, 0.85), (67.5, 26.2, 0.95), 58.0),
    ("02_office_lounge_interior.png", "2. Office & Lounge (Sofa / TV / Desks / Fridge)", (67.2, 31.8, 1.55), (67.8, 22.2, 0.85), 62.0),
    ("03_qc_lab_interior.png", "3. QC Metrology Lab (CMM / Scope / Blue Cart)", (76.2, 38.4, 1.60), (82.5, 32.5, 0.95), 62.0),
    ("04_loading_dock_interior.png", "4. Loading & Dispatch (Forklift / Drums / Pallets)", (93.5, 35.5, 1.75), (95.5, 23.0, 0.95), 62.0),
    ("05_electrical_server_room.png", "5. Electrical & Server Room (Racks / Switchgear)", (39.0, 58.8, 1.55), (39.0, 66.2, 1.10), 66.0),
    ("06_charging_bay.png", "6. Charging & Service Bay (Chargers / Green Cab)", (55.0, 58.2, 1.50), (55.0, 66.0, 1.05), 58.0),
    ("07_assembly_reception.png", "7. SW Assembly Line (Conveyor / Robot Arm)", (42.5, 29.2, 1.65), (35.5, 32.5, 0.95), 60.0),
    ("08_exterior_plaza_gazebo.png", "8. South Plaza & SE Break Gazebo", (61.0, 11.2, 1.95), (61.0, 19.3, 1.05), 62.0),
    ("09_se_gazebo_patio.png", "9. SE Break Gazebo Patio & Dock Apron", (102.6, 13.8, 2.40), (109.2, 6.8, 0.90), 58.0),
)


def _render_view(
    renderer: mujoco.Renderer,
    data: mujoco.MjData,
    eye: tuple[float, float, float],
    lookat: tuple[float, float, float],
    fovy: float,
) -> np.ndarray:
    dx, dy, dz = lookat[0] - eye[0], lookat[1] - eye[1], lookat[2] - eye[2]
    dist = max(0.2, math.sqrt(dx * dx + dy * dy + dz * dz))
    azimuth = math.degrees(math.atan2(dy, dx))
    horiz = max(1e-4, math.hypot(dx, dy))
    elevation = math.degrees(math.atan2(dz, horiz))

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = azimuth
    cam.elevation = elevation
    renderer._scene_option.geomgroup[2] = 1
    renderer._scene_option.geomgroup[4] = 0
    renderer.model.vis.global_.fovy = fovy
    renderer.update_scene(data, camera=cam)
    rgb = renderer.render()
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)


def _make_contact_sheet(tiles: list[tuple[str, np.ndarray]], out_path: Path) -> None:
    cols = 3
    rows = math.ceil(len(tiles) / cols)
    tw, th = 640, 360
    sheet = np.full((rows * th, cols * tw, 3), 24, dtype=np.uint8)
    for idx, (label, img) in enumerate(tiles):
        r, c = divmod(idx, cols)
        resized = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
        cv2.rectangle(resized, (0, 0), (tw, 30), (16, 20, 24), -1)
        cv2.putText(resized, label, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 244, 242), 1, cv2.LINE_AA)
        sheet[r * th : (r + 1) * th, c * tw : (c + 1) * tw] = resized
    cv2.imwrite(str(out_path), sheet)


def render_previews(xml_path: Path, out_dir: Path) -> list[str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height=720, width=1280)
    tiles: list[tuple[str, np.ndarray]] = []
    saved: list[str] = []
    try:
        for fname, title, eye, lookat, fovy in _VIEWS:
            bgr = _render_view(renderer, data, eye, lookat, fovy)
            p = out_dir / fname
            cv2.imwrite(str(p), bgr)
            tiles.append((title, bgr))
            saved.append(str(p))
    finally:
        renderer.close()

    sheet_path = out_dir / "v3_campus_showcase.png"
    _make_contact_sheet(tiles, sheet_path)
    saved.append(str(sheet_path))
    return saved


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    for p in render_previews(args.xml.resolve(), args.out_dir.resolve()):
        print(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
