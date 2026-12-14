"""Low-rate observation-goal proposals; native planning decides feasibility."""

import math
from dataclasses import dataclass

from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3


@dataclass(frozen=True)
class ObjectTarget:
    object_id: str
    label: str
    position: tuple[float, float, float]
    site: str = ""


@dataclass(frozen=True)
class ObservationRequest:
    instruction_epoch: int
    instruction: str
    target: ObjectTarget
    robot_pose: PoseStamped
    verification_task_id: str = ""


_LARGE_OR_MOUNTED_HINTS = (
    "bed",
    "sofa",
    "couch",
    "television",
    "tv",
    "monitor",
    "dining table",
    "table",
    "refrigerator",
    "fridge",
    "desk",
    "bathtub",
)


def dynamic_standoff_radii(
    target: ObjectTarget,
    robot: PoseStamped,
    base_standoff: float,
) -> tuple[float, ...]:
    """Compute progressive standoff radii adapted to target elevation and footprint."""
    del robot
    base = max(0.35, float(base_standoff))
    lbl = str(target.label or "").strip().lower()
    is_elevated = (
        math.isfinite(float(target.position[2]))
        and float(target.position[2]) >= 1.30
        and not any(tok in lbl for tok in ("refrigerator", "fridge"))
    )
    is_stand_screen = (
        not is_elevated
        and math.isfinite(float(target.position[2]))
        and float(target.position[2]) >= 0.95
        and any(tok in lbl for tok in ("television", "tv", "monitor"))
    )
    is_tall_lamp = (
        not is_elevated
        and math.isfinite(float(target.position[2]))
        and float(target.position[2]) >= 1.05
        and "lamp" in lbl
    )
    is_large = any(tok in lbl for tok in _LARGE_OR_MOUNTED_HINTS)

    raw: tuple[float, ...]
    if is_elevated:
        z = float(target.position[2])
        is_screen = any(tok in lbl for tok in ("television", "tv", "monitor"))
        if not is_screen and z >= 1.35:
            # High tabletop/dresser objects are occluded by the furniture edge at <= 1.05 m.
            fov_d = min(1.26, max(base + 0.48, 1.20, (z - 0.87) * 1.95))
            raw = (fov_d, min(base + 0.60, 1.32), min(base + 0.26, 0.98), base)
        else:
            fov_d = min(1.18, max(base + 0.26, 0.98, (z - 0.90) * 1.20))
            alt_d = min(base + 0.26, 0.98) if fov_d >= 1.10 else min(base + 0.48, 1.20)
            raw = (fov_d, alt_d, base, min(base + 0.60, 1.32))
    elif is_stand_screen:
        raw = (
            min(base + 0.33, 1.08),
            min(base + 0.48, 1.20),
            base,
            min(base + 0.60, 1.32),
        )
    elif is_tall_lamp:
        raw = (
            min(base + 0.48, 1.20),
            min(base + 0.60, 1.32),
            min(base + 0.26, 0.98),
            base,
        )
    elif is_large:
        raw = (
            base,
            min(base + 0.30, 1.05),
            min(base + 0.50, 1.22),
            min(base + 0.68, 1.40),
        )
    else:
        raw = (
            base,
            min(base + 0.30, 1.05),
            min(base + 0.50, 1.22),
        )

    radii: list[float] = []
    for dist_m in raw:
        if all(abs(dist_m - prev) >= 0.08 for prev in radii):
            radii.append(round(dist_m, 3))
    return tuple(radii)


def observation_candidates(target: ObjectTarget, robot: PoseStamped, standoff: float) -> list[PoseStamped]:
    """Propose poses facing the target at the current robot navigation height.

    These are hypotheses, not traversability or visibility decisions. Prefer
    the observed side of the object; native preview must admit a proposal.
    """
    x, y, z = target.position
    if not all(math.isfinite(v) for v in (x, y, z, robot.x, robot.y, robot.z, standoff)) or standoff <= 0:
        raise ValueError("observation coordinates and positive standoff must be finite")
    bearing = math.atan2(robot.y - y, robot.x - x)
    poses = []
    for offset in (0, -math.pi / 4, math.pi / 4, -math.pi / 2, math.pi / 2, -3 * math.pi / 4, 3 * math.pi / 4, math.pi):
        angle = bearing + offset
        px, py = x + standoff * math.cos(angle), y + standoff * math.sin(angle)
        poses.append(PoseStamped(
            Pose(Vector3(px, py, robot.z), Quaternion.from_yaw(math.atan2(y - py, x - px))),
            frame_id=robot.frame_id,
        ))
    return poses
