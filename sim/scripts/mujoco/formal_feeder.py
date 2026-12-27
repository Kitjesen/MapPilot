"""Product-owned MuJoCo physics and native sensor feeder.

The process is launched and stopped only by the simulation supervisor.  It
consumes identity from the direct-child environment, connects to the two
Product-owned native endpoints, and is the sole owner of MuJoCo stepping.
"""



from __future__ import annotations

import argparse
import json
import math
import os
import queue
import secrets
import shutil
import signal
import sys
import threading
import time
import traceback
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from typing import TYPE_CHECKING, Any, Callable, Iterator, Mapping, Sequence, cast


def _prepare_direct_script_import_path() -> None:
    if __package__ not in {None, ""}:
        return
    repository_root = Path(__file__).resolve().parents[3]
    source_root = repository_root / "src"
    script_root = Path(__file__).resolve().parent
    retained = [entry for entry in sys.path if Path(entry or ".").resolve() != script_root]
    sys.path[:] = [str(repository_root), str(source_root), *retained]


_prepare_direct_script_import_path()

from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.engine import resolve_scene_asset_paths
from sim.runtime.scenario.runtime import ScenarioClock, ScenarioRuntime
from sim.runtime.sensors.contracts import SensorStreamPlan
from sim.runtime.windows_timing import deadline_waiter
from sim.scripts.mujoco.driver_bridge_session import (
    DriverBridgeCommand,
    DriverBridgeSession,
    DriverBridgeStoppedEvidence,
)
from sim.scripts.mujoco.evidence import (
    FEEDER_STATUS_SCHEMA,
    MAX_ABS_TILT_RAD,
    MAX_BASE_HEIGHT_M,
    MAX_BASE_HEIGHT_SPAN_M,
    MAX_TRAJECTORY_SAMPLES,
    MIN_BASE_HEIGHT_M,
    MOTION_EVIDENCE_SCHEMA,
    publish_feeder_status,
    publish_motion_evidence,
)
from sim.scripts.mujoco.formal_gnss import FormalGnss, planned_gnss

if TYPE_CHECKING:
    from sim.scripts.mujoco.formal_measurements import FormalMeasurements, PlannedMeasurements
from sim.scripts.mujoco.native_runtime_endpoint import (
    CAMERA_ROLE,
    IMU_ROLE,
    LIDAR_ROLE,
    DriverBridgeClient,
    SensorPublisherClient,
)
from sim.scripts.mujoco.native_sensor_records import (
    CAMERA_RECORD_HEADER,
    encode_camera_depth,
    encode_camera_intrinsics,
    encode_camera_rgb,
    encode_gnss,
    encode_imu,
    encode_odom_prior,
    encode_registered_cloud,
    encode_scan,
    encode_simulation_clock,
)

from drivers.sim.mujoco.runtime import (
    DEFAULT_MID360_PATTERN,
    DEFAULT_MID360_SAMPLES_PER_FRAME,
    LiveViewer,
    build_engine,
)
from drivers.sim.mujoco.sensors import (
    lidar_pose_world,
    sensor_specific_force_body,
    world_xyzi_to_body_xyzi,
    world_xyzi_to_sensor_xyzi,
)
from lingtu.run_plan import RunPlan
from lingtu.sim.readiness import SIM_FEEDER_SCHEMA, validate_feeder_readiness
from lingtu.sim.stop import MOTION_STOP_SCHEMA, publish_motion_stop_evidence
from lingtu.sim.viewer_goal import ViewerGoal
from lingtu.sim.viewer_input import ViewerInput, viewer_input_from_run_plan
from lingtu.switch_contracts import is_product_session_id
from message.topics import TOPICS
from nav.adapters.native.operator_motion import NativeOperatorMotionClient
from runtime.msgs.geometry import Quaternion, Vector3
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import POINT_DTYPE, Imu, LivoxPointFrame
from runtime.tf.frames import topic_default_frame_id
from runtime.transport.camera_shm import ShmFrameWriter, StreamKind

_PROCESS_NAME = "mujoco_feeder"
_READINESS_NAME = "mujoco_feeder.ready.json"
_MOTION_EVIDENCE_NAME = "mujoco_feeder.motion.json"
_ENDPOINT_TIMEOUT_S = 2.0


def _visual_startup_timeout_s() -> float:
    raw = os.environ.get("LINGTU_VISUAL_STARTUP_TIMEOUT_S", "45")
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return 45.0
    return value if math.isfinite(value) and value > 0.0 else 45.0


_VISUAL_STARTUP_TIMEOUT_S = _visual_startup_timeout_s()
_HEARTBEAT_PERIOD_S = 0.05
_SCENARIO_SNAPSHOT_NAME = "scenario.current.json"
_SCENARIO_SNAPSHOT_PERIOD_NS = 50_000_000
_UINT32_MAX = (1 << 32) - 1
_REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
_SENSOR_ENDPOINTS = (
    (LIDAR_ROLE, "lidar.ready.json"),
    (IMU_ROLE, "imu.ready.json"),
    (CAMERA_ROLE, "camera.ready.json"),
)


def _read_navigation_status(path: Path, product_session_id: str) -> dict[str, Any]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        payload = None
    reason = "waiting for navigation status"
    if isinstance(payload, dict):
        try:
            age = time.time() - float(payload["stamp_s"])
            same_session = (payload.get("native_product") or {}).get("product_session_id") == product_session_id
            if same_session and 0 <= age <= 1.0:
                return payload
            reason = "navigation status stale" if same_session else "navigation status belongs to another session"
        except (KeyError, TypeError, ValueError):
            reason = "navigation status timestamp unavailable"
    return {"input_gate": {"ready": False, "reason": reason}}


class FormalFeederError(RuntimeError):
    """The formal feeder could not preserve its runtime contract."""


def _load_run_plan(environment: Mapping[str, str]) -> tuple[RunPlan, Path, str]:
    run_plan_value = str(environment.get("LINGTU_RUN_PLAN") or "")
    product_session_id = str(environment.get("LINGTU_PRODUCT_SESSION_ID") or "")
    if not run_plan_value or run_plan_value != run_plan_value.strip():
        raise FormalFeederError("LINGTU_RUN_PLAN is required")
    run_plan_path = Path(run_plan_value)
    if not run_plan_path.is_absolute():
        raise FormalFeederError("LINGTU_RUN_PLAN must be an absolute path")
    if not is_product_session_id(product_session_id):
        raise FormalFeederError("LINGTU_PRODUCT_SESSION_ID is invalid")
    return RunPlan.load(run_plan_path), run_plan_path.parent, product_session_id


def _publish_session_bytes(session_root: Path, filename: str, payload: bytes) -> Path:
    if not filename or Path(filename).name != filename:
        raise FormalFeederError("invalid session artifact filename")
    destination = session_root / filename
    temporary = destination.with_name(f".{filename}.{secrets.token_hex(8)}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o600)
        # Snapshot readers may briefly deny replacement on Windows. Request at
        # most 5 ms of retry delays, not the utility's 2 s default.
        from sim.runtime.coordinator.atomic_file import replace_file_with_retry

        replace_file_with_retry(temporary, destination, attempts=6, delay_s=.001, replace=os.replace)
    finally:
        temporary.unlink(missing_ok=True)
    return destination


def _session_id(value: str) -> str:
    if not value or value != value.strip():
        raise argparse.ArgumentTypeError("value must be non-empty trimmed text")
    return value


def _nonnegative_int(value: str) -> int:
    if not value.isascii() or not value.isdecimal():
        raise argparse.ArgumentTypeError("value must be a canonical non-negative integer")
    return int(value)


def _positive_int(value: str) -> int:
    parsed = _nonnegative_int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return parsed


def _finite_positive(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("value must be a finite positive number") from exc
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError("value must be a finite positive number")
    return parsed


def _frequency(minimum: float, maximum: float):
    def parse(value: str) -> float:
        parsed = _finite_positive(value)
        if not minimum <= parsed <= maximum:
            raise argparse.ArgumentTypeError(f"frequency must be in [{minimum:g}, {maximum:g}] Hz")
        return parsed

    return parse


def _zero_frequency(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("first-version odom prior rate must be 0") from exc
    if not math.isfinite(parsed) or parsed != 0.0 or math.copysign(1.0, parsed) < 0.0:
        raise argparse.ArgumentTypeError("first-version odom prior rate must be 0")
    return 0.0


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="lingtu-mujoco-feeder",
        description="Run the Product-owned MuJoCo physics and native sensor feeder.",
    )
    parser.add_argument("--session-id", type=_session_id)
    parser.add_argument("--model-generation", type=_nonnegative_int)
    parser.add_argument("--reset-generation", type=_nonnegative_int)
    parser.add_argument("--world")
    parser.add_argument("--start", default="")
    parser.add_argument("--drive-mode", choices=("kinematic", "policy"), default="policy")
    parser.add_argument("--mujoco-memory", default="")
    parser.add_argument("--mid360-pattern", type=Path, default=DEFAULT_MID360_PATTERN)
    parser.add_argument(
        "--mid360-samples-per-frame",
        type=_positive_int,
        default=DEFAULT_MID360_SAMPLES_PER_FRAME,
    )
    parser.add_argument(
        "--lidar-backend",
        choices=("mujoco_lidar", "ray_caster_lidar"),
        default="mujoco_lidar",
    )
    parser.add_argument(
        "--mujoco-lidar-backend",
        choices=("cpu", "taichi", "warp", "jax"),
        default="cpu",
    )
    parser.add_argument("--policy-path", type=Path)
    parser.add_argument("--max-linear-mps", type=_finite_positive, default=1.0)
    parser.add_argument("--max-angular-rps", type=_finite_positive, default=1.0)
    parser.add_argument("--imu-hz", type=_frequency(50.0, 500.0))
    parser.add_argument("--lidar-hz", type=_frequency(1.0, 30.0))
    parser.add_argument("--odom-prior-hz", type=_zero_frequency, default=0.0)
    parser.add_argument("--max-points", type=_positive_int, default=100_000)
    parser.add_argument(
        "--viewer",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Open the passive MuJoCo viewer; MUJOCO_VIEWER=1 enables it for a Product child.",
    )
    parser.add_argument("--viewer-hz", type=_finite_positive, default=30.0)
    return parser


def _request_stop(
    stop_event: threading.Event,
    _signum: int,
    _frame: Any,
) -> None:
    """Signal callback: record intent only; all shutdown work stays in main."""

    stop_event.set()


@contextmanager
def _installed_stop_handlers(stop_event: threading.Event) -> Iterator[None]:
    installed: list[tuple[signal.Signals, Any]] = []
    candidates = [signal.SIGTERM, signal.SIGINT]
    if hasattr(signal, "SIGBREAK"):
        candidates.append(signal.SIGBREAK)

    def handle(signum: int, frame: Any) -> None:
        _request_stop(stop_event, signum, frame)

    try:
        for candidate in candidates:
            previous = signal.getsignal(candidate)
            signal.signal(candidate, handle)
            installed.append((candidate, previous))
        yield
    finally:
        for candidate, previous in reversed(installed):
            signal.signal(candidate, previous)


def _stage_child_assets(
    staged_assets: dict[str, bytes],
    existing_assets: Mapping[str, bytes],
    child: Any,
    entity_id: str,
    model_path: Path,
) -> None:
    """Copy file-backed meshes and textures from an attached scenario child into staged_assets."""
    base_dir = model_path.parent.resolve()
    for collection_attr, dir_attr in (("meshes", "meshdir"), ("textures", "texturedir")):
        sub_dir = str(getattr(child, dir_attr, "") or "").strip()
        for item in getattr(child, collection_attr, ()):
            raw_file = str(getattr(item, "file", "") or "").strip()
            if not raw_file:
                continue
            rel = Path(*PurePosixPath(raw_file).parts)
            candidates = (
                [base_dir / sub_dir / rel, base_dir / rel] if sub_dir else [base_dir / rel]
            )
            source = next((cand.resolve() for cand in candidates if cand.is_file()), None)
            if source is None:
                raise FormalFeederError(
                    f"Missing MuJoCo scenario asset '{raw_file}' referenced by {model_path}"
                )
            payload = source.read_bytes()
            staged = f"scenario_assets/{entity_id}/{source.name}"
            taken = staged_assets.get(staged) or existing_assets.get(staged)
            if taken is not None and taken != payload:
                suffix_idx = 2
                while (
                    f"scenario_assets/{entity_id}/{source.stem}_{suffix_idx}{source.suffix}"
                    in staged_assets
                    or f"scenario_assets/{entity_id}/{source.stem}_{suffix_idx}{source.suffix}"
                    in existing_assets
                ):
                    suffix_idx += 1
                staged = f"scenario_assets/{entity_id}/{source.stem}_{suffix_idx}{source.suffix}"
            staged_assets[staged] = payload
            item.file = staged
        if hasattr(child, dir_attr):
            setattr(child, dir_attr, "")


class _Services:
    """Small dependency boundary for platform I/O and deterministic tests."""

    @staticmethod
    def create_camera_relay(**kwargs: Any) -> Any:
        from sim.scripts.mujoco.formal_camera_relay import FormalCameraRelay

        return FormalCameraRelay(**kwargs)

    @staticmethod
    def create_visual(*, plan: RunPlan, session_root: Path, product_session_id: str,
                      engine: Any, config: _RuntimeConfig) -> Any:
        from sim.scripts.mujoco.formal_visual import FormalVisual

        # ``mujoco_feeder`` is a support process and intentionally provides no
        # Product role.  RunPlan.process() resolves roles, so using it here
        # raises KeyError exactly when UE presentation is first enabled.  The
        # visual bridge needs the selected process identity instead.
        feeder = next(
            (
                process
                for process in plan.processes
                if process.name == _PROCESS_NAME or process.target == _PROCESS_NAME
            ),
            None,
        )
        command = feeder.command if feeder is not None else None
        editor = dict(command.env).get("LINGTU_UNREAL_EDITOR") if command is not None else None
        if not editor:
            raise FormalFeederError("Unreal presentation requires LINGTU_UNREAL_EDITOR in the RunPlan feeder command")
        return FormalVisual(plan, session_root, product_session_id, engine.measurement_state,
            editor=Path(editor), repo_root=_REPOSITORY_ROOT,
            model_generation=config.model_generation, reset_generation=config.reset_generation)

    @staticmethod
    def resolve_artifact(value: str) -> Path:
        candidate = (_REPOSITORY_ROOT / value).resolve()
        try:
            candidate.relative_to(_REPOSITORY_ROOT)
        except ValueError as exc:
            raise FormalFeederError("RunPlan simulation artifact escapes repository") from exc
        if not candidate.is_file():
            raise FormalFeederError(f"RunPlan simulation artifact is missing: {value}")
        return candidate

    @staticmethod
    def resolve_directory(value: str) -> Path:
        candidate = (_REPOSITORY_ROOT / value).resolve()
        try:
            candidate.relative_to(_REPOSITORY_ROOT)
        except ValueError as exc:
            raise FormalFeederError("RunPlan simulation directory escapes repository") from exc
        if not candidate.is_dir():
            raise FormalFeederError(f"RunPlan simulation directory is missing: {value}")
        return candidate

    @staticmethod
    def _strip_static_world_visuals(root: ET.Element) -> bool:
        """Remove only explicit world-body visuals excluded by the CPU LiDAR mask."""
        worldbody = root.find("worldbody")
        if worldbody is None or root.find(".//include") is not None:
            return False
        references = {
            value for node in root.iter() for key, value in node.attrib.items()
            if key != "name"
        }
        removed: list[ET.Element] = []
        for geom in worldbody.findall("geom"):
            if (
                geom.get("group") == "2"
                and geom.get("contype") == "0"
                and geom.get("conaffinity") == "0"
                and not len(geom)
                and geom.get("name") not in references
            ):
                worldbody.remove(geom)
                removed.append(geom)
        if not removed:
            return False
        asset = root.find("asset")
        if asset is not None:
            # Keep shared resources and references from defaults, bodies or sensors.
            for kind in ("mesh", "material", "texture"):
                candidates = {
                    node.attrib[kind] for removed_node in removed
                    for node in removed_node.iter() if kind in node.attrib
                }
                references = {
                    value for node in root.iter() for key, value in node.attrib.items()
                    if key == kind or (key == "objname" and node.get("objtype") == kind)
                }
                for node in asset.findall(kind):
                    name = node.get("name")
                    if name in candidates and name not in references:
                        asset.remove(node)
                        removed.append(node)
        return True

    @classmethod
    def snapshot_artifacts(
        cls,
        session_root: Path,
        config: _RuntimeConfig,
        *,
        retain_world_visuals: bool = True,
    ) -> tuple[Path, Path, Path]:
        required = {config.world, config.robot.policy}
        for _, artifact, manifest in config.robot.policy_profiles:
            required.update((artifact, manifest))
        world_source = cls.resolve_artifact(config.world)
        world_xml = ET.parse(world_source)
        stripped_world = None
        if not retain_world_visuals and cls._strip_static_world_visuals(world_xml.getroot()):
            stripped_world = ET.tostring(world_xml.getroot(), encoding="utf-8", xml_declaration=True)
        resolve_scene_asset_paths(world_xml.getroot(), world_source)
        for asset in world_xml.findall("./asset/*[@file]"):
            required.add(Path(asset.attrib["file"]).relative_to(_REPOSITORY_ROOT).as_posix())
        snapshot_root = session_root / (f".feeder-{secrets.token_hex(16)}")
        snapshot_root.mkdir(mode=0o700 if os.name != "nt" else 0o777)
        package_relative = PurePosixPath(config.robot.package_root)
        model_relative = PurePosixPath(config.robot.model)
        if (
            package_relative.is_absolute()
            or ".." in package_relative.parts
            or "\\" in config.robot.package_root
            or model_relative.parts[: len(package_relative.parts)] != package_relative.parts
        ):
            raise FormalFeederError("RunPlan robot package path is unsafe")
        package_source = cls.resolve_directory(config.robot.package_root)
        package_destination = snapshot_root / Path(*package_relative.parts)
        shutil.copytree(package_source, package_destination, copy_function=shutil.copy2)
        copied_packages = {package_relative}
        kinematic_entities = tuple(getattr(config, "kinematic_entities", ()))
        for entity in kinematic_entities:
            entity_package = PurePosixPath(entity.package_root)
            if entity_package in copied_packages:
                continue
            shutil.copytree(
                cls.resolve_directory(entity.package_root),
                snapshot_root / Path(*entity_package.parts),
                copy_function=shutil.copy2,
            )
            copied_packages.add(entity_package)
        for relative in sorted(required):
            relative_path = PurePosixPath(relative)
            if relative_path.is_absolute() or ".." in relative_path.parts or "\\" in relative:
                raise FormalFeederError(f"RunPlan simulation artifact path is unsafe: {relative}")
            source = cls.resolve_artifact(relative)
            destination = snapshot_root / Path(*relative_path.parts)
            destination.parent.mkdir(parents=True, exist_ok=True)
            with source.open("rb") as reader, destination.open("xb") as writer:
                if relative == config.world and stripped_world is not None:
                    writer.write(stripped_world)
                else:
                    while chunk := reader.read(1024 * 1024):
                        writer.write(chunk)
                writer.flush()
                os.fsync(writer.fileno())
        world_path = snapshot_root / Path(*PurePosixPath(config.world).parts)
        if kinematic_entities:
            world_path = cls.compose_scenario_world(
                world_path,
                tuple(
                    (
                        entity,
                        snapshot_root / Path(*PurePosixPath(entity.model).parts),
                    )
                    for entity in kinematic_entities
                ),
            )
        return (
            world_path,
            snapshot_root / Path(*PurePosixPath(config.robot.model).parts),
            snapshot_root / Path(*PurePosixPath(config.robot.policy).parts),
        )

    @staticmethod
    def compose_scenario_world(
        world_path: Path,
        entities: tuple[tuple[_KinematicEntityConfig, Path], ...],
    ) -> Path:
        import mujoco

        spec = mujoco.MjSpec.from_file(str(world_path))
        staged_assets: dict[str, bytes] = {}
        for entity, model_path in entities:
            child = mujoco.MjSpec.from_file(str(model_path))
            _stage_child_assets(staged_assets, spec.assets, child, entity.entity_id, model_path)
            frame = spec.worldbody.add_frame(
                name=f"{entity.entity_id}__frame",
                pos=entity.position_m,
                quat=entity.quaternion_wxyz,
            )
            spec.attach(child, prefix=f"{entity.entity_id}__", frame=frame)
        if staged_assets:
            spec.assets = {**spec.assets, **staged_assets}
        destination = world_path.with_name(f"{world_path.stem}.scenario.xml")
        destination.write_text(spec.to_xml(), encoding="utf-8")
        for name, payload in spec.assets.items():
            relative = PurePosixPath(name)
            if relative.is_absolute() or ".." in relative.parts:
                raise FormalFeederError(f"MuJoCo scenario asset path is invalid: {name}")
            target = destination.parent / Path(*relative.parts)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(payload)
        return destination

    @staticmethod
    def build_engine(**kwargs: Any) -> Any:
        return build_engine(**kwargs)

    @staticmethod
    def connect_sensor(
        path: Path,
        *,
        role: str,
        product_session_id: str,
        timeout_s: float,
    ) -> SensorPublisherClient:
        return SensorPublisherClient.connect(
            path,
            role=role,
            product_session_id=product_session_id,
            timeout_s=timeout_s,
        )

    @staticmethod
    def connect_driver(
        path: Path,
        *,
        product_session_id: str,
        timeout_s: float,
    ) -> DriverBridgeClient:
        return DriverBridgeClient.connect(
            path,
            product_session_id=product_session_id,
            timeout_s=timeout_s,
        )

    @staticmethod
    def create_camera_writer(
        path: Path,
        *,
        stream_kind: StreamKind,
        slot_capacity: int,
        source_generation: int,
    ) -> ShmFrameWriter:
        return ShmFrameWriter(
            path,
            stream_kind=stream_kind,
            slot_capacity=slot_capacity,
            source_generation=source_generation,
        )

    @staticmethod
    def connect_measurement_control(*, product_session_id: str, session_id: str):
        from drivers.sim.measurement.control_bridge import NativeSensorControlBridge

        return NativeSensorControlBridge(domain_id=int(os.environ.get("LINGTU_DDS_DOMAIN_ID", "0")),
            product_session_id=product_session_id, session_id=session_id, owner_mode=True)

    @staticmethod
    def create_session(
        driver: DriverBridgeClient,
        *,
        expected_product_session_id: str,
    ) -> DriverBridgeSession:
        return DriverBridgeSession(
            send_line=driver.send_line,
            recv_line=driver.recv_line,
            close=driver.close,
            expected_product_session_id=expected_product_session_id,
            operation_timeout_s=_ENDPOINT_TIMEOUT_S,
        )

    @staticmethod
    def driver_input_available(driver: DriverBridgeClient) -> bool:
        return driver.input_available()

    def command_available(
        self,
        session: DriverBridgeSession,
        driver: DriverBridgeClient,
    ) -> bool:
        if getattr(session, "_queued_command", None) is not None:
            return True
        return self.driver_input_available(driver)

    @staticmethod
    def monotonic() -> float:
        # CPython may expose a 15.625 ms ``monotonic`` clock on Windows,
        # which cannot schedule the Product's 200 Hz physics/IMU deadline.
        # ``perf_counter`` is monotonic too, but uses the high-resolution
        # performance counter required by this timing loop.
        return time.perf_counter()

    @staticmethod
    def wall_time() -> float:
        return time.time()

    @staticmethod
    def wait(stop_event: threading.Event, timeout_s: float) -> bool:
        return stop_event.wait(timeout_s)

    @staticmethod
    @contextmanager
    def wait_scope(
        stop_event: threading.Event,
    ) -> Iterator[Callable[[float], bool]]:
        with deadline_waiter(stop_event) as wait:
            yield wait

    @staticmethod
    def publish_readiness(
        session_root: Path,
        target: str,
        payload: dict[str, Any],
    ) -> Path:
        document = validate_feeder_readiness(payload)
        return _publish_session_bytes(
            session_root,
            target,
            json.dumps(document, allow_nan=False, separators=(",", ":")).encode(),
        )

    @staticmethod
    def publish_evidence(
        *,
        session_root: Path,
        target: str,
        payload: dict[str, Any],
    ) -> dict[str, Any]:
        return dict(
            publish_motion_stop_evidence(
                session_root=session_root,
                target=target,
                payload=payload,
                bound_publisher=lambda name, raw: _publish_session_bytes(session_root, name, raw),
            )
        )

    @staticmethod
    def publish_motion(
        *,
        session_root: Path,
        payload: dict[str, Any],
    ) -> dict[str, Any]:
        return dict(
            publish_motion_evidence(
                session_root=session_root,
                payload=payload,
                bound_publisher=lambda name, raw: _publish_session_bytes(session_root, name, raw),
            )
        )

    @staticmethod
    def publish_status(
        *,
        session_root: Path,
        payload: dict[str, Any],
    ) -> dict[str, Any]:
        return dict(
            publish_feeder_status(
                session_root=session_root,
                payload=payload,
                bound_publisher=lambda name, raw: _publish_session_bytes(session_root, name, raw),
            )
        )

    @staticmethod
    def publish_scenario(session_root: Path, payload: Mapping[str, Any]) -> Path:
        return _publish_session_bytes(
            session_root,
            _SCENARIO_SNAPSHOT_NAME,
            json.dumps(dict(payload), allow_nan=False, separators=(",", ":")).encode(),
        )


_SERVICES = _Services()


@dataclass(frozen=True)
class _Tick:
    now_s: float
    due_s: float
    skipped: int


@dataclass
class _StreamStats:
    expected_hz: float
    scheduled_count: int = 0
    published_count: int = 0
    dropped_count: int = 0
    max_lateness_s: float = 0.0
    _lock: threading.Lock = field(default_factory=threading.Lock, init=False, repr=False)

    def due(self, *, count: int, dropped: int, lateness_s: float) -> None:
        if count <= 0 or dropped < 0 or dropped > count:
            raise FormalFeederError("sensor schedule accounting is invalid")
        with self._lock:
            self.scheduled_count += count
            self.dropped_count += dropped
            self.max_lateness_s = max(self.max_lateness_s, max(0.0, lateness_s))

    def published(self) -> None:
        with self._lock:
            outstanding = self.scheduled_count - self.published_count - self.dropped_count
            if outstanding < 1:
                raise FormalFeederError("sensor publish accounting is invalid")
            self.published_count += 1

    def drop_current(self) -> None:
        with self._lock:
            outstanding = self.scheduled_count - self.published_count - self.dropped_count
            if outstanding < 1:
                raise FormalFeederError("sensor drop accounting is invalid")
            self.dropped_count += 1

    def drop_pending(self) -> None:
        with self._lock:
            outstanding = self.scheduled_count - self.published_count - self.dropped_count
            if outstanding > 0:
                self.dropped_count += outstanding

    def drop_one_if_pending(self) -> None:
        with self._lock:
            outstanding = self.scheduled_count - self.published_count - self.dropped_count
            if outstanding > 0:
                self.dropped_count += 1

    def payload(self, window_s: float) -> dict[str, Any]:
        with self._lock:
            actual_hz = self.published_count / window_s if window_s > 0.0 else 0.0
            return {
                "expected_hz": self.expected_hz,
                "scheduled_count": self.scheduled_count,
                "published_count": self.published_count,
                "dropped_count": self.dropped_count,
                "actual_hz": actual_hz,
                "max_schedule_lateness_ms": self.max_lateness_s * 1000.0,
            }


class _Status:
    _PUBLISH_PERIOD_S = 1.0

    def __init__(
        self,
        *,
        services: _Services,
        session_root: Path,
        product_session_id: str,
        product: str,
        started_s: float,
        streams: Mapping[str, _StreamStats],
        gnss: FormalGnss | None = None,
        measurements: FormalMeasurements | None = None,
        measurement_tx: _StreamStats | None = None,
    ) -> None:
        self._services = services
        self._session_root = session_root
        self._product_session_id = product_session_id
        self._product = product
        self._started_s = started_s
        self._streams = dict(streams)
        self._gnss = gnss
        self._measurements = measurements
        self._measurement_tx = measurement_tx
        self._sequence = 0
        self._next_publish_s = started_s
        self._window_s: float | None = None

    def begin(self, started_s: float) -> None:
        if not math.isfinite(started_s):
            raise FormalFeederError("status monotonic clock is invalid")
        self._started_s = started_s
        self._next_publish_s = started_s
        self._window_s = None

    def running(self, now_s: float, *, force: bool = False) -> None:
        if not force and now_s + 1e-12 < self._next_publish_s:
            return
        self._next_publish_s = now_s + self._PUBLISH_PERIOD_S
        self._publish("running", now_s)

    def finish(self, state: str, now_s: float) -> None:
        if self._window_s is None:
            self._window_s = max(0.0, now_s - self._started_s)
        self._publish(state, now_s)

    def _publish(self, state: str, now_s: float) -> None:
        window_s = self._window_s if self._window_s is not None else max(0.0, now_s - self._started_s)
        payload = {
            "schema": FEEDER_STATUS_SCHEMA,
            "product_session_id": self._product_session_id,
            "product": self._product,
            "process": _PROCESS_NAME,
            "state": state,
            "sequence": self._sequence,
            "updated_wall_ns": int(self._services.wall_time() * 1_000_000_000),
            "window_s": window_s,
            "streams": {name: stats.payload(window_s) for name, stats in sorted(self._streams.items())},
        }
        if self._gnss is not None:
            payload["gnss"] = self._gnss.evidence()
        if self._measurements is not None:
            payload["measurements"] = self._measurements.status()
        if self._measurement_tx is not None:
            payload["measurement_transport"] = {
                key: value for key, value in self._measurement_tx.payload(window_s).items()
                if key in {"scheduled_count", "published_count", "dropped_count"}
            }
        try:
            self._services.publish_status(session_root=self._session_root, payload=payload)
        except Exception as exc:
            _report_failure(FormalFeederError(f"feeder status publish failed: {exc}"))
            return
        self._sequence += 1


@dataclass
class _AbsoluteDeadline:
    period_s: float
    next_due_s: float

    @classmethod
    def start(cls, *, period_s: float, now_s: float) -> _AbsoluteDeadline:
        return cls(period_s=period_s, next_due_s=now_s + period_s)

    def wait_next(
        self,
        services: _Services,
        stop_event: threading.Event,
        *,
        wait: Callable[[float], bool] | None = None,
    ) -> _Tick | None:
        due_s = self.next_due_s
        now = services.monotonic()
        if not math.isfinite(now):
            raise FormalFeederError("monotonic clock is invalid")
        if now < self.next_due_s:
            wait_for = wait or (lambda timeout_s: services.wait(stop_event, timeout_s))
            if wait_for(self.next_due_s - now):
                return None
            now = services.monotonic()
            if not math.isfinite(now):
                raise FormalFeederError("monotonic clock is invalid")
        if stop_event.is_set():
            return None
        # Advance exactly one scheduled physics slot. If Windows delayed this
        # wake-up, subsequent calls return immediately until simulated time has
        # caught up instead of deleting physics and IMU samples.
        self.next_due_s = due_s + self.period_s
        return _Tick(now_s=now, due_s=due_s, skipped=0)


def _position(state: Any) -> tuple[float, float, float]:
    try:
        values = tuple(float(value) for value in state.position)
    except (AttributeError, TypeError, ValueError) as exc:
        raise FormalFeederError("MuJoCo state position is invalid") from exc
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise FormalFeederError("MuJoCo state position is invalid")
    return values


def _pose_metrics(state: Any) -> tuple[float, float, float]:
    position = _position(state)
    try:
        quaternion = tuple(float(value) for value in state.orientation)
    except (AttributeError, TypeError, ValueError) as exc:
        raise FormalFeederError("MuJoCo state orientation is invalid") from exc
    if len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion):
        raise FormalFeederError("MuJoCo state orientation is invalid")
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 1e-3:
        raise FormalFeederError("MuJoCo state orientation is invalid")
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch_sine = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_sine)
    return position[2], abs(roll), abs(pitch)


def _yaw(state: Any) -> float:
    try:
        x, y, z, w = (float(value) for value in state.orientation)
    except (AttributeError, TypeError, ValueError) as exc:
        raise FormalFeederError("MuJoCo state orientation is invalid") from exc
    if not all(math.isfinite(value) for value in (x, y, z, w)):
        raise FormalFeederError("MuJoCo state orientation is invalid")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 1e-3:
        raise FormalFeederError("MuJoCo state orientation is invalid")
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _require_stable_pose(state: Any, clearance_m: float) -> tuple[float, float, float]:
    _, abs_roll, abs_pitch = _pose_metrics(state)
    height = float(clearance_m)
    if (
        not math.isfinite(height)
        or height < MIN_BASE_HEIGHT_M
        or height > MAX_BASE_HEIGHT_M
        or abs_roll > MAX_ABS_TILT_RAD
        or abs_pitch > MAX_ABS_TILT_RAD
    ):
        raise FormalFeederError(
            "MuJoCo base pose is outside the stability gate; "
            f"clearance_m={height:.6f} abs_roll_rad={abs_roll:.6f} "
            f"abs_pitch_rad={abs_pitch:.6f} position_m={tuple(float(v) for v in state.position)}"
        )
    return height, abs_roll, abs_pitch


def _report_failure(exc: Exception) -> None:
    reason = " ".join(str(exc).split())[:512] or "unspecified"
    print(
        f"formal_feeder_failed type={type(exc).__name__} reason={reason}",
        file=sys.stderr,
        flush=True,
    )
    traceback.print_exception(type(exc), exc, exc.__traceback__, file=sys.stderr)


@dataclass
class _PhysicalMotionEvidence:
    start_position: tuple[float, float, float] | None = None
    end_position: tuple[float, float, float] | None = None
    path_length_xy_m: float = 0.0
    nonzero_command_count: int = 0
    nonzero_physics_steps: int = 0
    first_bridge_command_seq: int = 0
    last_bridge_command_seq: int = 0
    first_motion_step_seq: int = 0
    last_motion_step_seq: int = 0
    first_producer_boot_id: str = ""
    last_producer_boot_id: str = ""
    first_output_sequence: int = 0
    last_output_sequence: int = 0
    pose_sample_count: int = 0
    min_base_height_m: float = math.inf
    max_base_height_m: float = -math.inf
    max_abs_roll_rad: float = 0.0
    max_abs_pitch_rad: float = 0.0
    start_yaw_rad: float | None = None
    end_yaw_rad: float | None = None
    trajectory: list[list[float]] = field(default_factory=list)
    last_trace_step_seq: int = 0
    last_pose_step_seq: int = 0
    entity_contact_steps: int = 0
    first_contact_geom: str = ""
    first_contact: dict[str, Any] | None = None
    contacts_by_geom: dict[str, dict[str, Any]] = field(default_factory=dict)
    support_normal_disagreements: int = 0
    first_support_normal_disagreement: dict[str, Any] | None = None
    _contact_model: Any = field(default=None, init=False, repr=False, compare=False)
    _contact_base_body: str = field(default="", init=False, repr=False, compare=False)
    _contact_base_id: int = field(default=-1, init=False, repr=False, compare=False)
    _contact_geoms: list[tuple[bool, str, str, bool, bool]] = field(
        default_factory=list, init=False, repr=False, compare=False,
    )

    @staticmethod
    def _box_support_from_cached(
        r: Sequence[float],
        ep: Sequence[float],
        sz: tuple[float, float, float],
        rp: Sequence[float],
        point: Sequence[float],
        distance: float,
    ) -> bool | None:
        r0 = float(r[0]); r1 = float(r[1]); r2 = float(r[2])
        r3 = float(r[3]); r4 = float(r[4]); r5 = float(r[5])
        r6 = float(r[6]); r7 = float(r[7]); r8 = float(r[8])
        ex = float(ep[0]); ey = float(ep[1]); ez = float(ep[2])
        dx = float(point[0]) - ex
        dy = float(point[1]) - ey
        dz = float(point[2]) - ez
        l0 = r0 * dx + r3 * dy + r6 * dz
        l1 = r1 * dx + r4 * dy + r7 * dz
        l2 = r2 * dx + r5 * dy + r8 * dz
        s0, s1, s2 = sz

        # Locate the closest and second-closest faces without building lists or sorting tuples.
        min1_d = abs(l0 + s0)
        min1_axis = 0
        min1_sign = -1
        min2_d = math.inf
        for d, axis, sign in (
            (abs(l0 - s0), 0, 1),
            (abs(l1 + s1), 1, -1),
            (abs(l1 - s1), 1, 1),
            (abs(l2 + s2), 2, -1),
            (abs(l2 - s2), 2, 1),
        ):
            if d < min1_d:
                min2_d = min1_d
                min1_d = d
                min1_axis = axis
                min1_sign = sign
            elif d < min2_d:
                min2_d = d

        rounding = 8 * math.ulp(max(1.0, abs(l0), abs(l1), abs(l2), s0, s1, s2))
        # Penetrating contact positions lie between surfaces; an edge within
        # that depth does not identify a unique box face.
        if min2_d - min1_d <= max(rounding, abs(distance)):
            return None
        if min1_axis != 0 and abs(l0) > s0 + rounding:
            return None
        if min1_axis != 1 and abs(l1) > s1 + rounding:
            return None
        if min1_axis != 2 and abs(l2) > s2 + rounding:
            return None
        rdx = float(rp[0]) - ex
        rdy = float(rp[1]) - ey
        rdz = float(rp[2]) - ez
        if min1_axis == 0:
            normal_z = min1_sign * r6
            robot_axis = r0 * rdx + r3 * rdy + r6 * rdz
            size_axis = s0
        elif min1_axis == 1:
            normal_z = min1_sign * r7
            robot_axis = r1 * rdx + r4 * rdy + r7 * rdz
            size_axis = s1
        else:
            normal_z = min1_sign * r8
            robot_axis = r2 * rdx + r5 * rdy + r8 * rdz
            size_axis = s2
        return normal_z > .5 and min1_sign * robot_axis > size_axis

    @staticmethod
    def _box_support_contact(model: Any, data: Any, environment: int,
                             robot: int, point: Any, distance: float) -> bool | None:
        import mujoco

        if model.geom_type[environment] != mujoco.mjtGeom.mjGEOM_BOX:
            return None
        sz = model.geom_size[environment]
        return _PhysicalMotionEvidence._box_support_from_cached(
            data.geom_xmat[environment],
            data.geom_xpos[environment],
            (float(sz[0]), float(sz[1]), float(sz[2])),
            data.geom_xpos[robot],
            point,
            distance,
        )

    @staticmethod
    def _step_edge_support_contact(
        model: Any,
        data: Any,
        environment: int,
        robot: int,
        point: Any,
        distance: float,
        support_normal_z: float,
    ) -> bool:
        """Accept wheel/foot roll-over on a stair top-front edge without relaxing riser strikes."""
        import mujoco

        if support_normal_z <= 0.20 or model.geom_type[environment] != mujoco.mjtGeom.mjGEOM_BOX:
            return False
        rotation = data.geom_xmat[environment].reshape(3, 3)
        local = rotation.T @ (point - data.geom_xpos[environment])
        size = model.geom_size[environment]
        robot_local = rotation.T @ (data.geom_xpos[robot] - data.geom_xpos[environment])
        rounding = 8 * math.ulp(max(1.0, *map(abs, local), *size))
        edge_tol = max(rounding, abs(distance))
        for axis in range(3):
            for sign in (-1, 1):
                if sign * float(rotation[2, axis]) <= 0.5:
                    continue
                if abs(float(local[axis]) - sign * float(size[axis])) > edge_tol:
                    continue
                if any(
                    abs(float(local[other])) > float(size[other]) + edge_tol
                    for other in range(3) if other != axis
                ):
                    continue
                if sign * float(robot_local[axis]) > float(size[axis]):
                    return True
        return False

    def _contact_snapshot(self, model: Any, data: Any, index: int) -> dict[str, Any]:
        import numpy as np

        import mujoco

        contact = data.contact[index]
        a, b = int(contact.geom1), int(contact.geom2)
        robot = a if self._contact_geoms[a][0] else b
        environment = b if robot == a else a
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, force)
        geoms = [{
            "id": geom, "name": self._contact_geoms[geom][1], "type": int(model.geom_type[geom]),
            "size": [float(value) for value in model.geom_size[geom]],
            "position_m": [float(value) for value in data.geom_xpos[geom]],
            "rotation": [float(value) for value in data.geom_xmat[geom]],
        } for geom in (a, b)]
        return {
            "sim_time_s": float(data.time),
            "robot_geom": self._contact_geoms[robot][1],
            "robot_body": self._contact_geoms[robot][2],
            "environment_geom": self._contact_geoms[environment][1],
            "normal_to_robot_xyz": [float(value) * (-1 if robot == a else 1)
                                    for value in contact.frame[:3]],
            "position_m": [float(value) for value in contact.pos],
            "distance_m": float(contact.dist),
            "robot_position_m": [float(value) for value in data.xpos[self._contact_base_id]],
            "raw_contact": {
                "contact_index": index, "geom1": geoms[0], "geom2": geoms[1],
                "raw_normal_xyz": [float(value) for value in contact.frame[:3]],
                "efc_address": int(contact.efc_address),
                "force_local_6d": force.tolist(), "normal_force_n": float(force[0]),
                "qpos": [float(value) for value in data.qpos],
            },
        }

    def _record_geom_contact(self, name: str, robot_body: str, dist: float, sim_t: float) -> None:
        entry = self.contacts_by_geom.get(name)
        if entry is None:
            self.contacts_by_geom[name] = {
                "steps": 0,
                "first_sim_time_s": sim_t,
                "last_sim_time_s": sim_t,
                "min_distance_m": dist,
                "robot_bodies": [robot_body] if robot_body else [],
            }
            return
        if sim_t < float(entry["first_sim_time_s"]):
            entry["first_sim_time_s"] = sim_t
        if sim_t > float(entry["last_sim_time_s"]):
            entry["last_sim_time_s"] = sim_t
        if dist < float(entry["min_distance_m"]):
            entry["min_distance_m"] = dist
        if robot_body and robot_body not in entry["robot_bodies"]:
            entry["robot_bodies"].append(robot_body)
            entry["robot_bodies"].sort()

    def observe_contacts(self, model: Any, data: Any, base_body: str = "base_link") -> None:
        """Count non-support contacts and retain geometry/solver disagreements."""
        import mujoco

        ncon = int(data.ncon)
        if not ncon:
            return
        if self._contact_model is not model or self._contact_base_body != base_body:
            base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, base_body)
            robot_root = int(model.body_rootid[base_id])
            geom_types = getattr(model, "geom_type", None)
            geom_sizes = getattr(model, "geom_size", None)
            box_type = int(mujoco.mjtGeom.mjGEOM_BOX)
            geoms = []
            for geom_id in range(model.ngeom):
                body_id = int(model.geom_bodyid[geom_id])
                name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
                body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
                # The cart's passive support spheres are attached directly to its base.
                support_part = bool({"foot", "wheel"}.intersection(body_name.lower().split("_"))) or (
                    name in {"front_support", "rear_support"}
                )
                support_surface = (
                    name.startswith(("ground", "floor", "fw_r2_site_paving_", "step_", "fw_r2_upper_slab", "road_"))
                    or (name.startswith("ramp") and not name.startswith("ramp_post"))
                    or name.endswith(("_landing", "_ramp", "_raised_floor", "_ground"))
                    or "_ramp_" in name
                    or name in {"fw_r2_ground_floor", "tank_bund_floor"}
                )
                is_box = geom_types is not None and int(geom_types[geom_id]) == box_type
                box_size = (
                    (float(geom_sizes[geom_id][0]), float(geom_sizes[geom_id][1]), float(geom_sizes[geom_id][2]))
                    if (is_box and geom_sizes is not None)
                    else None
                )
                geoms.append((
                    int(model.body_rootid[body_id]) == robot_root,
                    name, body_name, support_part, support_surface, is_box, box_size,
                ))
            self._contact_model = model
            self._contact_base_body = base_body
            self._contact_base_id = base_id
            self._contact_geoms = geoms
        contact_geoms = self._contact_geoms
        contacts = data.contact
        geom1_arr = getattr(contacts, "geom1", None)
        collision = False
        hit_geoms: set[str] = set()
        sim_t = float(getattr(data, "time", 0.0) or 0.0)
        if geom1_arr is not None:
            geom1_list = geom1_arr[:ncon].tolist()
            geom2_list = contacts.geom2[:ncon].tolist()
            dist_list = contacts.dist[:ncon].tolist()
            frame_z_list = contacts.frame[:ncon, 2].tolist()
            pos_list: list[list[float]] | None = None
            geom_xmat = None
            geom_xpos = None
            env_box_cache: dict[int, tuple[list[float], list[float], tuple[float, float, float]]] = {}
            rpos_cache: dict[int, list[float]] = {}
            for index in range(ncon):
                a = geom1_list[index]
                b = geom2_list[index]
                geom_a = contact_geoms[a]
                geom_b = contact_geoms[b]
                if geom_a[0] == geom_b[0]:
                    continue
                robot_geom = a if geom_a[0] else b
                _, name, _, _, support_surface, env_is_box, box_size = geom_b if geom_a[0] else geom_a
                _, _, robot_body, support_part, _, _, _ = geom_a if geom_a[0] else geom_b
                dist = dist_list[index]
                support_normal_z = float(frame_z_list[index]) * (-1 if robot_geom == a else 1)
                if support_part and support_surface:
                    env_geom = b if robot_geom == a else a
                    normal_support = support_normal_z > 0.5
                    geometric_support = None
                    if env_is_box and box_size is not None:
                        if pos_list is None:
                            pos_list = contacts.pos[:ncon].tolist()
                            geom_xmat = data.geom_xmat
                            geom_xpos = data.geom_xpos
                        env_entry = env_box_cache.get(env_geom)
                        if env_entry is None:
                            env_entry = (
                                geom_xmat[env_geom].tolist(),
                                geom_xpos[env_geom].tolist(),
                                box_size,
                            )
                            env_box_cache[env_geom] = env_entry
                        rpos = rpos_cache.get(robot_geom)
                        if rpos is None:
                            rpos = geom_xpos[robot_geom].tolist()
                            rpos_cache[robot_geom] = rpos
                        geometric_support = self._box_support_from_cached(
                            env_entry[0], env_entry[1], env_entry[2], rpos, pos_list[index], dist,
                        )
                        if geometric_support is not None and geometric_support != normal_support:
                            self.support_normal_disagreements += 1
                            if self.first_support_normal_disagreement is None:
                                self.first_support_normal_disagreement = self._contact_snapshot(model, data, index)
                    if geometric_support is not None:
                        support = geometric_support
                    elif normal_support:
                        support = True
                    elif name.startswith("step_"):
                        if pos_list is None:
                            pos_list = contacts.pos[:ncon].tolist()
                        support = self._step_edge_support_contact(
                            model, data, env_geom, robot_geom,
                            pos_list[index], dist, support_normal_z)
                    else:
                        support = False
                    if support:
                        continue
                if dist <= 0:
                    collision = True
                    hit_geoms.add(name)
                    self._record_geom_contact(name, robot_body, float(dist), sim_t)
                    if self.first_contact is None:
                        self.first_contact_geom = name
                        self.first_contact = self._contact_snapshot(model, data, index)
        else:
            for index, contact in enumerate(contacts[:ncon]):
                a, b = int(contact.geom1), int(contact.geom2)
                geom_a, geom_b = contact_geoms[a], contact_geoms[b]
                if geom_a[0] == geom_b[0]:
                    continue
                robot_geom = a if geom_a[0] else b
                _, name, _, _, support_surface, _, _ = geom_b if geom_a[0] else geom_a
                _, _, robot_body, support_part, _, _, _ = geom_a if geom_a[0] else geom_b
                # MuJoCo's contact normal points from geom1 to geom2. Orient it toward
                # the robot so tread support is distinct from striking a stair riser.
                support_normal_z = float(contact.frame[2]) * (-1 if robot_geom == a else 1)
                if support_part and support_surface:
                    env_geom = b if robot_geom == a else a
                    normal_support = support_normal_z > 0.5
                    geometric_support = self._box_support_contact(
                        model, data, env_geom, robot_geom,
                        contact.pos, float(contact.dist))
                    if geometric_support is not None and geometric_support != normal_support:
                        self.support_normal_disagreements += 1
                        if self.first_support_normal_disagreement is None:
                            self.first_support_normal_disagreement = self._contact_snapshot(model, data, index)
                    if geometric_support is not None:
                        support = geometric_support
                    elif normal_support:
                        support = True
                    elif name.startswith("step_"):
                        support = self._step_edge_support_contact(
                            model, data, env_geom, robot_geom,
                            contact.pos, float(contact.dist), support_normal_z)
                    else:
                        support = False
                    if support:
                        continue
                if contact.dist <= 0:
                    collision = True
                    hit_geoms.add(name)
                    self._record_geom_contact(name, robot_body, float(contact.dist), sim_t)
                    if self.first_contact is None:
                        self.first_contact_geom = name
                        self.first_contact = self._contact_snapshot(model, data, index)
        if collision:
            self.entity_contact_steps += 1
            for geom_name in hit_geoms:
                self.contacts_by_geom[geom_name]["steps"] += 1

    def record_trace(self, state: Any, step_seq: int, *, force: bool = False) -> None:
        position = _position(state)
        yaw = _yaw(state)
        if self.trajectory and not force:
            previous = self.trajectory[-1]
            step_gap = step_seq - self.last_trace_step_seq
            distance = math.hypot(position[0] - previous[1], position[1] - previous[2])
            if step_gap < 20 and distance < 0.025:
                return
        self._append_trace(position, yaw, step_seq)

    def _append_trace(
        self,
        position: tuple[float, float, float],
        yaw: float,
        step_seq: int,
    ) -> None:
        self.trajectory.append([float(step_seq), *position, yaw])
        if len(self.trajectory) > MAX_TRAJECTORY_SAMPLES:
            self.trajectory[:] = self.trajectory[::2]
        self.last_trace_step_seq = step_seq

    def observe_pose(self, state: Any, clearance_m: float) -> None:
        height, abs_roll, abs_pitch = _require_stable_pose(state, clearance_m)
        self.pose_sample_count += 1
        self.min_base_height_m = min(self.min_base_height_m, height)
        self.max_base_height_m = max(self.max_base_height_m, height)
        self.max_abs_roll_rad = max(self.max_abs_roll_rad, abs_roll)
        self.max_abs_pitch_rad = max(self.max_abs_pitch_rad, abs_pitch)
        if self.max_base_height_m - self.min_base_height_m > MAX_BASE_HEIGHT_SPAN_M:
            raise FormalFeederError(
                "MuJoCo base height span exceeds the stability gate: "
                f"min={self.min_base_height_m:.6f} "
                f"max={self.max_base_height_m:.6f} current={height:.6f}"
            )

    def observe(
        self,
        command: DriverBridgeCommand,
        *,
        before: Any,
        after: Any,
        step_seq: int,
        clearance_m: float,
    ) -> None:
        try:
            self.observe_pose(after, clearance_m)
        except FormalFeederError as exc:
            raise FormalFeederError(
                f"{exc}; step={step_seq} kind={command.kind} "
                f"walk=({command.walk_x:.6f},{command.walk_y:.6f},"
                f"{command.walk_z:.6f})"
            ) from exc
        nonzero_nav = command.kind == "nav" and not (
            command.walk_x == 0.0 and command.walk_y == 0.0 and command.walk_z == 0.0
        )
        start = _position(before)
        end = _position(after)
        self.last_pose_step_seq = step_seq
        if self.start_position is None:
            if not nonzero_nav:
                return
            self.start_position = start
            self.start_yaw_rad = _yaw(before)
            self.first_bridge_command_seq = command.bridge_command_seq
            self.first_motion_step_seq = step_seq
            self.first_producer_boot_id = command.producer_boot_id
            self.first_output_sequence = command.output_sequence
            self.record_trace(before, max(0, step_seq - 1), force=True)
        self.path_length_xy_m += math.hypot(end[0] - start[0], end[1] - start[1])
        self.end_position = end
        self.end_yaw_rad = _yaw(after)
        self.record_trace(after, step_seq)
        if not nonzero_nav:
            return
        if command.bridge_command_seq != self.last_bridge_command_seq:
            self.nonzero_command_count += 1
        self.nonzero_physics_steps += 1
        self.last_bridge_command_seq = command.bridge_command_seq
        self.last_motion_step_seq = step_seq
        self.last_producer_boot_id = command.producer_boot_id
        self.last_output_sequence = command.output_sequence

    def payload(
        self,
        *,
        product_session_id: str,
        product: str,
        stopped: DriverBridgeStoppedEvidence,
    ) -> dict[str, Any]:
        if self.pose_sample_count <= 0:
            raise FormalFeederError("MuJoCo pose evidence is empty")
        observed = self.start_position is not None and self.end_position is not None
        if observed:
            assert self.start_position is not None and self.end_position is not None
            displacement = math.hypot(
                self.end_position[0] - self.start_position[0],
                self.end_position[1] - self.start_position[1],
            )
            start_position: list[float] | None = list(self.start_position)
            end_position: list[float] | None = list(self.end_position)
            if (
                not self.trajectory
                or math.hypot(
                    self.end_position[0] - self.trajectory[-1][1],
                    self.end_position[1] - self.trajectory[-1][2],
                )
                > 1e-9
            ):
                self._append_trace(
                    self.end_position,
                    float(self.end_yaw_rad or 0.0),
                    self.last_pose_step_seq,
                )
        else:
            displacement = 0.0
            start_position = None
            end_position = None
        return {
            "schema": MOTION_EVIDENCE_SCHEMA,
            "product_session_id": product_session_id,
            "product": product,
            "process": _PROCESS_NAME,
            "bridge_boot_id": stopped.bridge_boot_id,
            "controller_boot_id": stopped.controller_boot_id,
            "terminal_bridge_command_seq": stopped.bridge_command_seq,
            "terminal_applied_step_seq": stopped.applied_step_seq,
            "commanded_motion_observed": bool(observed),
            "nonzero_command_count": self.nonzero_command_count,
            "nonzero_physics_steps": self.nonzero_physics_steps,
            "first_bridge_command_seq": self.first_bridge_command_seq,
            "last_bridge_command_seq": self.last_bridge_command_seq,
            "first_motion_step_seq": self.first_motion_step_seq,
            "last_motion_step_seq": self.last_motion_step_seq,
            "first_producer_boot_id": self.first_producer_boot_id,
            "last_producer_boot_id": self.last_producer_boot_id,
            "first_output_sequence": self.first_output_sequence,
            "last_output_sequence": self.last_output_sequence,
            "start_position_m": start_position,
            "end_position_m": end_position,
            "net_displacement_xy_m": float(displacement),
            "path_length_xy_m": float(self.path_length_xy_m),
            "pose_sample_count": self.pose_sample_count,
            "min_base_height_m": float(self.min_base_height_m),
            "max_base_height_m": float(self.max_base_height_m),
            "max_abs_roll_rad": float(self.max_abs_roll_rad),
            "max_abs_pitch_rad": float(self.max_abs_pitch_rad),
            "start_yaw_rad": self.start_yaw_rad,
            "end_yaw_rad": self.end_yaw_rad,
            "trajectory": self.trajectory,
        }


@dataclass(frozen=True)
class _Subscan:
    monotonic_s: float
    sensor_points: Any
    world_points: Any


@dataclass(frozen=True)
class _LidarFrame:
    snapshot: Any
    state: Any
    monotonic_s: float
    wall_s: float
    sequence: int
    registered_sequence: int | None
    captured_at_s: float = field(default_factory=time.monotonic)


_LIDAR_STOP = object()


@dataclass(frozen=True)
class _RobotRuntimeConfig:
    instance_id: str
    package_root: str
    model: str
    initial_keyframe: str | None
    base_body: str
    lidar_body: str
    lidar_site: str
    position_m: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]
    policy: str
    policy_hz: float
    actuator_names: tuple[str, ...]
    policy_profiles: tuple[tuple[str, str, str], ...] = ()


class _PolicyProfiles:
    """Run a requested controller transition on the existing physics thread."""

    def __init__(self, engine: Any, policy_path: Path, config: _RobotRuntimeConfig) -> None:
        self.engine = engine
        snapshot_root = policy_path
        for _ in PurePosixPath(config.policy).parts:
            snapshot_root = snapshot_root.parent
        self.paths = {
            requirement: (snapshot_root / Path(*PurePosixPath(artifact).parts)).resolve()
            for requirement, artifact, _ in config.policy_profiles
        }
        self.labels = {str(policy_path.resolve()): config.policy}
        self.labels.update({
            str(self.paths[requirement]): artifact
            for requirement, artifact, _ in config.policy_profiles
        })
        self.task_id = ""
        self.requirement = ""
        self.phase = ""
        self.reason = ""
        self.target = ""
        self.previous = ""
        self.quiet_since: float | None = None
        self.last_publish_s = -math.inf
        self.events: list[dict[str, Any]] = []
        self._last_event: tuple[str, ...] | None = None

    def request(self, task_id: str, requirement: str) -> None:
        if requirement == "hold":
            if task_id != self.task_id:
                return
            self.requirement = requirement
            self.phase, self.reason = "waiting", "profile_paused"
            self.quiet_since = None
            return
        if (task_id, requirement) == (self.task_id, self.requirement):
            return
        if task_id != self.task_id:
            self.previous = "" if requirement == "restore" else self.engine.active_policy_path
        self.task_id, self.requirement = task_id, requirement
        self.quiet_since = None
        self.reason = "waiting_for_stop"
        if requirement == "restore":
            self.target = self.previous
        else:
            self.target = str(self.paths.get(requirement, ""))
        self.phase = "waiting"
        if not self.target:
            self.phase = "unsupported"
            self.reason = "previous_profile_unknown" if requirement == "restore" else "profile_not_configured"
        elif self.target == self.engine.active_policy_path:
            self.phase, self.reason = "ready", "policy_already_active"

    def step(self, session: Any, velocity: VelocityCommand, state: Any, now_s: float) -> bool:
        request = session.take_profile_request()
        if request is not None:
            self.request(request["task_id"], request["requirement"])
        if not self.task_id:
            return False
        actual = self.engine.active_policy_path
        sim_time = float(self.engine.sim_time)
        if self.requirement != "hold":
            if self.phase in {"waiting", "switching"}:
                quiet = (
                    max(abs(velocity.linear_x), abs(velocity.linear_y), abs(velocity.angular_z)) <= 1e-4
                    and float(np.linalg.norm(state.linear_velocity)) <= 0.04
                    and float(np.linalg.norm(state.angular_velocity)) <= 0.12
                )
                self.quiet_since = (
                    sim_time if quiet and self.quiet_since is None else self.quiet_since if quiet else None
                )
            settled = self.quiet_since is not None and sim_time - self.quiet_since >= 0.2
            if self.phase == "switching":
                if actual != self.target:
                    self.phase, self.reason = "unsupported", "profile_readback_mismatch"
                elif settled:
                    self.phase, self.reason = "ready", ""
            elif self.phase == "waiting":
                if settled:
                    try:
                        changed = self.engine.switch_policy(self.target)
                        self.phase = "switching"
                        self.reason = "policy_loaded" if changed else "policy_already_active"
                        if changed:
                            # A new standing pose/PD can move the body after loading.
                            # Observe its physical settling before releasing the bridge.
                            self.quiet_since = None
                    except Exception as exc:
                        self.phase, self.reason = "unsupported", f"policy_load_failed:{type(exc).__name__}"
        actual = self.engine.active_policy_path
        requested_label = self.labels.get(self.target, self.target)
        active_label = self.labels.get(actual, actual)
        event = (self.task_id, self.requirement, self.phase, requested_label, active_label, self.reason)
        event_changed = bool(event != self._last_event)
        if event_changed:
            self.events.append(dict(
                task_id=self.task_id, requirement=self.requirement, phase=self.phase,
                requested_profile=requested_label, active_profile=active_label,
                reason=self.reason, sim_time_s=sim_time,
            ))
            self._last_event = event
        if event_changed or now_s - self.last_publish_s >= 0.05:
            session.publish_profile_state(
                task_id=self.task_id, requirement=self.requirement, phase=self.phase,
                requested_profile=requested_label, active_profile=active_label, reason=self.reason,
            )
            self.last_publish_s = now_s
        return event_changed


@dataclass(frozen=True)
class _KinematicEntityConfig:
    entity_id: str
    package_root: str
    model: str
    attach_root: str
    position_m: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]


@dataclass(frozen=True)
class _RuntimeConfig:
    session_id: str
    model_generation: int
    reset_generation: int
    world: str
    physics_timestep_s: float
    step_period_s: float
    imu_hz: float | None
    lidar_hz: float | None
    sensors_enabled: bool
    camera_enabled: bool
    camera_hz: float | None
    sensor_roles: tuple[str, ...]
    publish_odom_prior: bool
    publish_registered_cloud_fixture: bool
    viewer_enabled: bool
    robot: _RobotRuntimeConfig
    scenario_plan: Mapping[str, Any] | None
    kinematic_entities: tuple[_KinematicEntityConfig, ...]
    gnss: SensorStreamPlan | None = None
    measurements: PlannedMeasurements | None = None
    camera_stream_rates: Mapping[str, float] | None = None
    visual_enabled: bool = False
    camera_source: str = "mujoco_camera"


class _ScenarioFeed:
    """Apply and publish one ScenarioRuntime snapshot from MuJoCo sim time."""

    def __init__(
        self,
        *,
        engine: Any,
        runtime: ScenarioRuntime,
        services: _Services,
        session_root: Path,
        config: _RuntimeConfig,
    ) -> None:
        self._engine = engine
        self._runtime = runtime
        self._services = services
        self._session_root = session_root
        self._config = config
        self._next_publish_ns = 0
        self._last_snapshot: Any | None = None
        self.write_failures = 0

    def start(self) -> None:
        self._apply(0)

    def before_step(self, period_s: float) -> None:
        sim_time_ns = int(round((float(self._engine.sim_time) + period_s) * 1_000_000_000))
        self._apply(sim_time_ns)

    def _apply(self, sim_time_ns: int) -> None:
        snapshot = self._last_snapshot
        if snapshot is None or snapshot.sim_time_ns != sim_time_ns:
            snapshot = self._runtime.snapshot(
                ScenarioClock(
                    session_id=self._config.session_id,
                    model_generation=self._config.model_generation,
                    reset_generation=self._config.reset_generation,
                    sim_time_ns=sim_time_ns,
                )
            )
            self._last_snapshot = snapshot
        self._engine.apply_scenario_snapshot(snapshot)
        if sim_time_ns >= self._next_publish_ns:
            self._next_publish_ns = sim_time_ns + _SCENARIO_SNAPSHOT_PERIOD_NS
            try:
                self._services.publish_scenario(self._session_root, snapshot.to_dict())
            except PermissionError as exc:
                # This snapshot is observational; the physical actor was already
                # updated. Retry the newest observation at the next publish slot.
                self.write_failures += 1
                if self.write_failures == 1 or self.write_failures % 20 == 0:
                    print(f"scenario_snapshot_publish_deferred count={self.write_failures} reason={exc}",
                          file=sys.stderr, flush=True)


@dataclass(frozen=True)
class _CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class _CameraTask:
    snapshot: Any
    wall_s: float
    counted: bool
    completed: threading.Event | None = None
    kinds: tuple[str, ...] | None = None
    pending_stats: dict[str, _StreamStats] = field(default_factory=dict)


class _CameraPipeline:
    """Selected camera streams sharing one bounded render queue and native seam."""

    _NAME = "front_camera"
    _FRAME_ID = "camera_link"
    _WIDTH = 640
    _HEIGHT = 480
    _STOP = object()
    _SHUTDOWN_TIMEOUT_S = 4.0

    def __init__(
        self,
        *,
        services: _Services,
        client: SensorPublisherClient,
        engine: Any,
        session_root: Path,
        started_s: float,
        started_wall_s: float,
        rate_hz: float,
        stats: _StreamStats | None = None,
        stream_rates: Mapping[str, float] | None = None,
        stream_stats: Mapping[str, _StreamStats] | None = None,
    ) -> None:
        if not math.isfinite(started_s):
            raise FormalFeederError("camera monotonic clock is invalid")
        if not math.isfinite(started_wall_s) or started_wall_s <= 0.0:
            raise FormalFeederError("camera wall clock is invalid")
        self._client = client
        self._engine = engine
        cameras = getattr(engine, "_cameras", None)
        camera = cameras.get(self._NAME) if isinstance(cameras, Mapping) else None
        if camera is None or not callable(getattr(camera, "render_snapshot", None)):
            raise FormalFeederError("MuJoCo snapshot camera is unavailable")
        self._camera: Any = camera
        self._started_s = started_s
        self._started_wall_s = started_wall_s
        self._period_s = 1.0 / _positive_finite(rate_hz, "camera rate_hz")
        self._stats = stats or _StreamStats(expected_hz=rate_hz)
        self._kinds = tuple(stream_rates) if stream_rates is not None else ("rgb", "depth")
        self._stream_stats = (
            {kind: (stream_stats or {}).get(kind) or _StreamStats(rate) for kind, rate in stream_rates.items()}
            if stream_rates is not None else None
        )
        self._periods = {
            kind: 1.0 / _positive_finite(rate, f"camera {kind} rate_hz")
            for kind, rate in (stream_rates or {}).items()
        }
        self._next_due = {kind: started_s + period for kind, period in self._periods.items()}
        self._next_due_s = started_s + self._period_s
        self._sequence = 0
        self._intrinsics_published = False
        self._writers: dict[str, ShmFrameWriter] = {}
        self._tasks: queue.Queue[_CameraTask | object] = queue.Queue(maxsize=1)
        self._failure_lock = threading.Lock()
        self._failure: BaseException | None = None
        self._closed = False
        source_generation = time.time_ns()
        try:
            if "rgb" in self._kinds:
                self._writers["color"] = services.create_camera_writer(
                    session_root / "camera_color.shm",
                    stream_kind=StreamKind.COLOR,
                    slot_capacity=self._WIDTH * self._HEIGHT * 3,
                    source_generation=source_generation,
                )
            if "depth" in self._kinds:
                self._writers["depth"] = services.create_camera_writer(
                    session_root / "camera_depth.shm",
                    stream_kind=StreamKind.DEPTH,
                    slot_capacity=self._WIDTH * self._HEIGHT * 2,
                    source_generation=source_generation,
                )
            self._writers["info"] = services.create_camera_writer(
                session_root / "camera_info.shm",
                stream_kind=StreamKind.INFO,
                slot_capacity=1,
                source_generation=source_generation,
            )
        except Exception:
            for writer in self._writers.values():
                writer.close()
            raise
        self._thread = threading.Thread(
            target=self._run,
            name="mujoco-camera-publisher",
            daemon=True,
        )
        self._thread.start()

    def publish_initial(self) -> None:
        completed = threading.Event()
        self._submit(
            _CameraTask(
                snapshot=self._engine.capture_state(),
                wall_s=self._started_wall_s,
                counted=False,
                completed=completed,
            )
        )
        completed.wait()
        self._raise_if_failed()

    def begin(self, *, started_s: float, started_wall_s: float) -> None:
        if not math.isfinite(started_s):
            raise FormalFeederError("camera monotonic clock is invalid")
        if not math.isfinite(started_wall_s) or started_wall_s <= 0.0:
            raise FormalFeederError("camera wall clock is invalid")
        self._started_s = started_s
        self._started_wall_s = started_wall_s
        self._next_due_s = started_s + self._period_s
        self._next_due = {kind: started_s + period for kind, period in self._periods.items()}

    def publish_due(
        self,
        *,
        monotonic_s: float,
        observed_s: float | None = None,
    ) -> None:
        self._raise_if_failed()
        if not math.isfinite(monotonic_s) or monotonic_s < self._started_s:
            raise FormalFeederError("camera monotonic time is invalid")
        observed = monotonic_s if observed_s is None else observed_s
        if not math.isfinite(observed) or observed < self._started_s:
            raise FormalFeederError("camera observation time is invalid")
        if self._stream_stats is not None:
            due_stats = {}
            for kind, period in self._periods.items():
                deadline = self._next_due[kind]
                if monotonic_s + 1e-12 < deadline:
                    continue
                skipped = max(0, math.floor((monotonic_s - deadline) / period))
                stats = self._stream_stats[kind]
                stats.due(count=skipped + 1, dropped=skipped, lateness_s=monotonic_s - deadline)
                self._next_due[kind] += (skipped + 1) * period
                due_stats[kind] = stats
            if due_stats:
                self._submit(_CameraTask(
                    snapshot=self._engine.capture_state(),
                    wall_s=self._started_wall_s + (observed - self._started_s),
                    counted=True, kinds=tuple(due_stats), pending_stats=due_stats,
                ))
            return
        if monotonic_s + 1e-12 < self._next_due_s:
            return
        skipped = max(
            0,
            math.floor((monotonic_s - self._next_due_s) / self._period_s),
        )
        self._stats.due(
            count=skipped + 1,
            dropped=skipped,
            lateness_s=max(0.0, monotonic_s - self._next_due_s),
        )
        self._next_due_s += (skipped + 1) * self._period_s
        wall_s = self._started_wall_s + (observed - self._started_s)
        self._submit(
            _CameraTask(
                snapshot=self._engine.capture_state(),
                wall_s=wall_s,
                counted=True,
            )
        )

    def _publish(self, task: _CameraTask) -> None:
        kinds = self._kinds if task.kinds is None else task.kinds
        frame = self._camera.render_snapshot(task.snapshot)
        if frame is None:
            raise FormalFeederError("MuJoCo camera returned no RGB-D frame")
        try:
            rgb = np.asarray(frame.rgb) if "rgb" in kinds else None
            depth = np.asarray(frame.depth) if "depth" in kinds else None
            fx, fy, cx, cy = (float(value) for value in frame.intrinsics)
        except (AttributeError, TypeError, ValueError) as exc:
            raise FormalFeederError("MuJoCo camera frame is invalid") from exc
        if rgb is not None and rgb.shape != (self._HEIGHT, self._WIDTH, 3):
            raise FormalFeederError("MuJoCo camera RGB shape drifted")
        if depth is not None and depth.shape != (self._HEIGHT, self._WIDTH):
            raise FormalFeederError("MuJoCo camera depth shape drifted")
        intrinsics = _CameraIntrinsics(
            self._WIDTH,
            self._HEIGHT,
            fx,
            fy,
            cx,
            cy,
        )
        next_sequence = self._sequence
        try:
            info = None
            if not self._intrinsics_published:
                info = encode_camera_intrinsics(
                    intrinsics,
                    timestamp_s=task.wall_s,
                    sequence=next_sequence,
                )
                next_sequence = _next_sequence(next_sequence, "camera")
            rgb_record = None
            if rgb is not None:
                rgb_record = encode_camera_rgb(
                    rgb,
                    intrinsics=intrinsics,
                    timestamp_s=task.wall_s,
                    sequence=next_sequence,
                )
                next_sequence = _next_sequence(next_sequence, "camera")
            depth_record = None
            if depth is not None:
                depth_record = encode_camera_depth(
                    depth,
                    intrinsics=intrinsics,
                    timestamp_s=task.wall_s,
                    sequence=next_sequence,
                )
                next_sequence = _next_sequence(next_sequence, "camera")
        except (TypeError, ValueError) as exc:
            raise FormalFeederError(f"MuJoCo camera frame is invalid: {exc}") from exc
        timestamp_ns = int(task.wall_s * 1_000_000_000)
        calibration: dict[str, Any] = {
            "timestamp_ns": timestamp_ns,
            "width": self._WIDTH,
            "height": self._HEIGHT,
            "frame_id": self._FRAME_ID,
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
        }
        if not self._intrinsics_published:
            assert info is not None
            self._client.write(info.wire)
            self._writers["info"].publish(
                **calibration,
                stride=0,
                encoding="camera_info",
                payload=b"",
            )
            self._intrinsics_published = True
        if rgb_record is not None:
            self._client.write(rgb_record.wire)
        if depth_record is not None and self._stream_stats is None:
            self._client.write(depth_record.wire)
        if rgb_record is not None:
            self._writers["color"].publish(
                **calibration,
                stride=self._WIDTH * 3,
                encoding="rgb8",
                payload=rgb_record.payload[CAMERA_RECORD_HEADER.size :],
            )
            if task.counted and self._stream_stats is not None:
                task.pending_stats.pop("rgb").published()
        if depth_record is not None:
            if self._stream_stats is not None:
                self._client.write(depth_record.wire)
            self._writers["depth"].publish(
                **calibration,
                stride=self._WIDTH * 2,
                encoding="16UC1",
                payload=depth_record.payload[CAMERA_RECORD_HEADER.size :],
            )
            if task.counted and self._stream_stats is not None:
                task.pending_stats.pop("depth").published()
        self._sequence = next_sequence

    def _submit(self, task: _CameraTask) -> None:
        if self._closed:
            raise FormalFeederError("camera pipeline is closed")
        self._raise_if_failed()
        try:
            self._tasks.put_nowait(task)
            return
        except queue.Full:
            try:
                previous = self._tasks.get_nowait()
            except queue.Empty:
                self._tasks.put_nowait(task)
                return
            self._tasks.task_done()
            if not isinstance(previous, _CameraTask):
                raise FormalFeederError("camera worker stop is already pending") from None
            if previous.counted:
                self._drop_task(previous)
            if previous.completed is not None:
                previous.completed.set()
        self._tasks.put_nowait(task)

    def _run(self) -> None:
        try:
            while True:
                queued = self._tasks.get()
                try:
                    if queued is self._STOP:
                        return
                    assert isinstance(queued, _CameraTask)
                    try:
                        self._publish(queued)
                    except BaseException as exc:
                        if queued.counted:
                            self._drop_task(queued)
                        self._set_failure(exc)
                        self._drop_queued_tasks()
                        return
                    if queued.counted and self._stream_stats is None:
                        self._stats.published()
                finally:
                    if isinstance(queued, _CameraTask) and queued.completed is not None:
                        queued.completed.set()
                    self._tasks.task_done()
        finally:
            try:
                self._camera.close()
            except BaseException as exc:
                self._set_failure(exc)

    def _drop_queued_tasks(self) -> None:
        while True:
            try:
                queued = self._tasks.get_nowait()
            except queue.Empty:
                return
            try:
                if isinstance(queued, _CameraTask):
                    if queued.counted:
                        self._drop_task(queued)
                    if queued.completed is not None:
                        queued.completed.set()
            finally:
                self._tasks.task_done()

    def _drop_task(self, task: _CameraTask) -> None:
        stats = tuple(task.pending_stats.values()) if self._stream_stats is not None else (self._stats,)
        for stream in stats:
            stream.drop_current()
        task.pending_stats.clear()

    def _set_failure(self, exc: BaseException) -> None:
        with self._failure_lock:
            if self._failure is None:
                self._failure = exc

    def _raise_if_failed(self) -> None:
        with self._failure_lock:
            failure = self._failure
        if failure is not None:
            raise FormalFeederError(f"camera worker failed: {failure}") from failure

    def close(self) -> None:
        if self._closed:
            self._raise_if_failed()
            return
        self._closed = True
        if self._thread.is_alive():
            try:
                self._tasks.put(self._STOP, timeout=self._SHUTDOWN_TIMEOUT_S)
            except queue.Full as exc:
                raise FormalFeederError("camera worker queue did not drain") from exc
            self._thread.join(timeout=self._SHUTDOWN_TIMEOUT_S)
        if self._thread.is_alive():
            raise FormalFeederError("camera worker did not stop")
        failed = False
        for writer in self._writers.values():
            try:
                writer.close()
            except Exception:
                failed = True
        if failed:
            raise FormalFeederError("camera SHM writer cleanup failed")
        self._raise_if_failed()


class _RecordPublisher:
    """Bounded single-writer queue for one native sensor endpoint."""

    _QUEUE_LIMIT = 512
    _SHUTDOWN_TIMEOUT_S = 4.0

    def __init__(
        self,
        *,
        name: str,
        client: SensorPublisherClient,
        stats: _StreamStats | None,
        write_lock: Any | None = None,
        latest_only: bool = False,
    ) -> None:
        self._name = name
        self._client = client
        self._stats = stats
        self._write_lock = write_lock
        self._latest_only = latest_only
        self._records: queue.Queue[bytes | object] = queue.Queue(
            maxsize=1 if latest_only else self._QUEUE_LIMIT
        )
        self._failure_lock = threading.Lock()
        self._failure: BaseException | None = None
        self._closed = False
        self._thread = threading.Thread(
            target=self._run,
            name=f"mujoco-{name}-publisher",
            daemon=True,
        )
        self._thread.start()

    def enqueue(self, wire: bytes) -> None:
        try:
            if self._closed:
                raise FormalFeederError(f"{self._name} publisher is closed")
            self.raise_if_failed()
            if self._latest_only:
                # Truth-mode samples supersede unsent samples. LTLIO IMU
                # records use the ordered queue instead.
                try:
                    self._records.get_nowait()
                    if self._stats is not None:
                        self._stats.drop_current()
                except queue.Empty:
                    pass
            self._records.put_nowait(wire)
        except Exception as exc:
            if self._stats is not None:
                self._stats.drop_one_if_pending()
            if isinstance(exc, queue.Full):
                raise FormalFeederError(
                    f"{self._name} publisher queue is full"
                ) from exc
            raise

    def raise_if_failed(self) -> None:
        with self._failure_lock:
            failure = self._failure
        if failure is not None:
            raise FormalFeederError(
                f"{self._name} publisher failed: {failure}"
            ) from failure

    def close(self) -> None:
        if self._closed:
            self.raise_if_failed()
            return
        self._closed = True
        if self._thread.is_alive():
            try:
                self._records.put(_LIDAR_STOP, timeout=self._SHUTDOWN_TIMEOUT_S)
            except queue.Full as exc:
                raise FormalFeederError(
                    f"{self._name} publisher queue did not drain"
                ) from exc
            self._thread.join(timeout=self._SHUTDOWN_TIMEOUT_S)
        if self._thread.is_alive():
            raise FormalFeederError(f"{self._name} publisher did not stop")
        self.raise_if_failed()

    def _run(self) -> None:
        while True:
            record = self._records.get()
            if record is _LIDAR_STOP:
                return
            try:
                if not isinstance(record, bytes):
                    raise FormalFeederError(
                        f"{self._name} publisher received an invalid record"
                    )
                if self._write_lock is None:
                    self._client.write(record)
                else:
                    with self._write_lock:
                        self._client.write(record)
                if self._stats is not None:
                    self._stats.published()
            except BaseException as exc:
                with self._failure_lock:
                    if self._failure is None:
                        self._failure = exc
                if self._stats is not None:
                    self._stats.drop_pending()
                return


class _LidarPublisher:
    """Scan immutable MuJoCo snapshots without stalling the physics clock."""

    _QUEUE_LIMIT = 1
    _SHUTDOWN_TIMEOUT_S = 4.0

    def __init__(
        self,
        *,
        client: SensorPublisherClient,
        engine: Any,
        samples_per_frame: int,
        max_points: int,
        publish_registered_cloud_fixture: bool,
        stats: _StreamStats,
        max_frame_age_s: float = 0.6,
    ) -> None:
        self._client = client
        self._engine = engine
        self._samples_per_frame = samples_per_frame
        self._max_points = max_points
        self._publish_registered_cloud_fixture = publish_registered_cloud_fixture
        self._stats = stats
        self._max_frame_age_s = max_frame_age_s
        self._write_lock = threading.Lock()
        self._odom_publisher = _RecordPublisher(
            name="odom",
            client=client,
            stats=None,
            write_lock=self._write_lock,
            latest_only=True,
        )
        self._tasks: queue.Queue[_LidarFrame | object] = queue.Queue(
            maxsize=self._QUEUE_LIMIT
        )
        self._failure_lock = threading.Lock()
        self._failure: BaseException | None = None
        self._closed = False
        self._thread = threading.Thread(
            target=self._run,
            name="mujoco-lidar-publisher",
            daemon=True,
        )
        self._thread.start()

    def enqueue_odom(self, wire: bytes) -> None:
        self._odom_publisher.enqueue(wire)

    def enqueue_frame(self, frame: _LidarFrame) -> None:
        try:
            self._enqueue(frame)
        except Exception:
            self._stats.drop_one_if_pending()
            raise

    def raise_if_failed(self) -> None:
        self._odom_publisher.raise_if_failed()
        with self._failure_lock:
            failure = self._failure
        if failure is not None:
            raise FormalFeederError(f"LiDAR publisher failed: {failure}") from failure

    def close(self) -> None:
        if self._closed:
            self.raise_if_failed()
            return
        self._closed = True
        odom_failure: BaseException | None = None
        try:
            self._odom_publisher.close()
        except BaseException as exc:
            odom_failure = exc
        if self._thread.is_alive():
            try:
                self._tasks.put(_LIDAR_STOP, timeout=self._SHUTDOWN_TIMEOUT_S)
            except queue.Full as exc:
                raise FormalFeederError("LiDAR publisher queue did not drain") from exc
            self._thread.join(timeout=self._SHUTDOWN_TIMEOUT_S)
        if self._thread.is_alive():
            raise FormalFeederError("LiDAR publisher did not stop")
        self.raise_if_failed()
        if odom_failure is not None:
            raise FormalFeederError(
                f"odometry publisher did not stop: {odom_failure}"
            ) from odom_failure

    def _enqueue(self, task: _LidarFrame) -> None:
        if self._closed:
            raise FormalFeederError("LiDAR publisher is closed")
        self.raise_if_failed()
        # Only the newest unsampled frame can usefully catch up with live time.
        try:
            self._tasks.get_nowait()
            self._stats.drop_current()
        except queue.Empty:
            pass
        self._tasks.put_nowait(task)

    def _run(self) -> None:
        while True:
            task = self._tasks.get()
            if task is _LIDAR_STOP:
                return
            try:
                if isinstance(task, _LidarFrame):
                    self._publish_frame(task)
                else:
                    raise FormalFeederError("LiDAR publisher received an invalid task")
            except BaseException as exc:
                with self._failure_lock:
                    if self._failure is None:
                        self._failure = exc
                if isinstance(task, _LidarFrame):
                    self._stats.drop_pending()
                return

    def _publish_frame(self, task: _LidarFrame) -> None:
        if time.monotonic() - task.captured_at_s > self._max_frame_age_s:
            self._stats.drop_current()
            return
        world_points = _bounded_xyzi(
            self._engine.get_lidar_points_from_snapshot(
                task.snapshot,
                sample_count=self._samples_per_frame,
                scan_duration_s=1.0 / self._stats.expected_hz,
            ),
            self._max_points,
        )
        sensor_points = _bounded_xyzi(
            world_xyzi_to_sensor_xyzi(
                self._engine,
                world_points,
                data=getattr(self._engine, "_lidar_data", None),
            ),
            self._max_points,
        )
        # Raycasting one frozen MuJoCo state is an instantaneous scan at this
        # physical tick, not a rolling scan acquired during the preceding period.
        scan = _Subscan(task.monotonic_s, sensor_points, world_points)
        frame = _build_livox_frame(
            (scan,),
            frame_start_s=task.monotonic_s,
            frame_timestamp_ns=int(task.wall_s * 1_000_000_000),
            sequence=task.sequence,
            max_points=self._max_points,
            scan_duration_ns=int(1_000_000_000 / self._stats.expected_hz),
        )
        scan_wire = encode_scan(frame).wire
        registered_wire: bytes | None = None
        if self._publish_registered_cloud_fixture:
            if task.registered_sequence is None:
                raise FormalFeederError("registered cloud sequence is missing")
            body_points = world_xyzi_to_body_xyzi(task.state, world_points)
            registered_wire = encode_registered_cloud(
                body_points,
                timestamp_ns=int(task.wall_s * 1_000_000_000),
                sequence=task.registered_sequence,
                sensor_origin_world=lidar_pose_world(
                    self._engine, data=getattr(self._engine, "_lidar_data", None)
                )[0],
            ).wire
        with self._write_lock:
            if time.monotonic() - task.captured_at_s > self._max_frame_age_s:
                self._stats.drop_current()
                return
            if registered_wire is not None:
                # Pair the scan with its captured truth pose, not a newer pose
                # from the physics thread while this scan was raycast.
                self._client.write(encode_odom_prior(
                    task.state, timestamp_s=task.wall_s,
                    sequence=cast(int, task.registered_sequence),
                ).wire)
            self._client.write(scan_wire)
            if registered_wire is not None:
                self._client.write(registered_wire)
        self._stats.published()


class _SensorPipeline:
    """One absolute-deadline IMU/LiDAR stream with honest frame drops."""

    def __init__(
        self,
        *,
        services: _Services,
        lidar: SensorPublisherClient,
        imu: SensorPublisherClient,
        engine: Any,
        imu_hz: float,
        lidar_hz: float,
        samples_per_frame: int,
        max_points: int,
        publish_odom_prior: bool,
        publish_registered_cloud_fixture: bool,
        started_s: float,
        started_wall_s: float,
        imu_stats: _StreamStats | None = None,
        lidar_stats: _StreamStats | None = None,
        max_frame_age_s: float = 0.6,
        gnss: FormalGnss | None = None,
    ) -> None:
        self._services = services
        self._lidar = lidar
        self._imu = imu
        self._engine = engine
        self._gnss = gnss
        self._imu_period_s = 1.0 / imu_hz
        self._lidar_period_s = 1.0 / lidar_hz
        self._imu_stats = imu_stats or _StreamStats(expected_hz=imu_hz)
        self._lidar_stats = lidar_stats or _StreamStats(expected_hz=lidar_hz)
        self._next_lidar_s = started_s + self._lidar_period_s
        if not math.isfinite(started_wall_s) or started_wall_s <= 0.0:
            raise FormalFeederError("wall clock is invalid")
        self._started_s = started_s
        self._started_wall_s = started_wall_s
        self._samples_per_frame = max(1, samples_per_frame)
        self._max_points = max_points
        self._publish_odom_prior = publish_odom_prior
        self._publish_registered_cloud_fixture = publish_registered_cloud_fixture
        self._imu_sequence = 0
        self._simulation_clock_sequence = 0
        self._odom_sequence = 0
        self._lidar_sequence = 0
        self._registered_sequence = 0
        self._imu_publisher = _RecordPublisher(
            name="imu",
            client=imu,
            stats=self._imu_stats,
        )
        self._lidar_publisher = _LidarPublisher(
            client=lidar,
            engine=engine,
            samples_per_frame=self._samples_per_frame,
            max_points=self._max_points,
            publish_registered_cloud_fixture=publish_registered_cloud_fixture,
            stats=self._lidar_stats,
            max_frame_age_s=max_frame_age_s,
        )

    def publish_step(self, state: Any, *, tick: _Tick) -> None:
        self._imu_publisher.raise_if_failed()
        self._lidar_publisher.raise_if_failed()
        monotonic_s = tick.due_s
        if not math.isfinite(monotonic_s) or monotonic_s < self._started_s:
            raise FormalFeederError("sensor monotonic time is invalid")
        # Each deadline advances exactly one fixed physics step, including
        # catch-up ticks. Delivery jitter must not change LTLIO's integration dt.
        wall_s = self._started_wall_s + (monotonic_s - self._started_s)
        imu = Imu(
            orientation=Quaternion(
                float(state.orientation[0]),
                float(state.orientation[1]),
                float(state.orientation[2]),
                float(state.orientation[3]),
            ),
            angular_velocity=Vector3(
                float(state.imu_gyro[0]),
                float(state.imu_gyro[1]),
                float(state.imu_gyro[2]),
            ),
            linear_acceleration=Vector3(*(float(value) for value in sensor_specific_force_body(state))),
            ts=wall_s,
            frame_id=topic_default_frame_id(TOPICS.imu),
        )
        self._imu_stats.due(
            count=tick.skipped + 1,
            dropped=tick.skipped,
            lateness_s=max(0.0, tick.now_s - tick.due_s),
        )
        clock_wire = encode_simulation_clock(
            float(self._engine.sim_time), sequence=self._simulation_clock_sequence,
        ).wire
        wire = clock_wire + encode_imu(imu, sequence=self._imu_sequence).wire
        if self._gnss is not None:
            sample = self._gnss.sample(self._engine, float(self._engine.sim_time))
            if sample is not None:
                wire += encode_gnss(sample).wire
        self._imu_publisher.enqueue(wire)
        self._simulation_clock_sequence = _next_sequence(
            self._simulation_clock_sequence, "simulation clock",
        )
        self._imu_sequence = _next_sequence(self._imu_sequence, "IMU")
        if self._publish_odom_prior:
            odom_wire = encode_odom_prior(
                state, timestamp_s=wall_s, sequence=self._odom_sequence,
            ).wire
            self._lidar_publisher.enqueue_odom(odom_wire)
            self._odom_sequence = _next_sequence(self._odom_sequence, "odometry")

        if monotonic_s + 1e-12 < self._next_lidar_s:
            return

        due_s = self._next_lidar_s
        due_count = max(
            1,
            math.floor((monotonic_s - due_s) / self._lidar_period_s) + 1,
        )
        self._lidar_stats.due(
            count=due_count,
            dropped=due_count if due_count > 1 else 0,
            lateness_s=max(0.0, tick.now_s - due_s),
        )
        if due_count > 1:
            for _ in range(due_count):
                self._lidar_sequence = _next_sequence(self._lidar_sequence, "LiDAR")
            self._next_lidar_s += due_count * self._lidar_period_s
            return

        try:
            snapshot = self._engine.capture_state()
        except Exception:
            self._lidar_stats.drop_current()
            raise
        self._lidar_publisher.enqueue_frame(
            _LidarFrame(
                snapshot=snapshot,
                state=state,
                monotonic_s=monotonic_s,
                wall_s=wall_s,
                sequence=self._lidar_sequence,
                registered_sequence=(
                    self._registered_sequence
                    if self._publish_registered_cloud_fixture
                    else None
                ),
            )
        )
        self._lidar_sequence = _next_sequence(self._lidar_sequence, "LiDAR")
        if self._publish_registered_cloud_fixture:
            self._registered_sequence = _next_sequence(self._registered_sequence, "registered cloud")
        self._next_lidar_s += self._lidar_period_s

    def close(self) -> None:
        failures: list[Exception] = []
        for publisher in (self._imu_publisher, self._lidar_publisher):
            try:
                publisher.close()
            except Exception as exc:
                failures.append(exc)
        if failures:
            raise FormalFeederError("sensor publisher cleanup failed") from failures[0]


def _next_sequence(value: int, label: str) -> int:
    if value >= _UINT32_MAX:
        raise FormalFeederError(f"{label} sequence exhausted")
    return value + 1


def _bounded_xyzi(points: Any, maximum: int) -> Any:
    array = np.asarray(points, dtype=np.float32)
    if array.size == 0:
        return np.zeros((0, 4), dtype=np.float32)
    if array.ndim != 2 or array.shape[1] < 3:
        raise FormalFeederError("MuJoCo LiDAR returned an invalid point array")
    if array.shape[1] == 3:
        array = np.column_stack((array, np.full((len(array),), 100.0, dtype=np.float32)))
    else:
        array = array[:, :4]
    if not bool(np.isfinite(array).all()):
        raise FormalFeederError("MuJoCo LiDAR returned non-finite points")
    if len(array) > maximum:
        stride = math.ceil(len(array) / maximum)
        array = array[::stride][:maximum]
    return array.astype(np.float32, copy=False)


def _build_livox_frame(
    subscans: Sequence[_Subscan],
    *,
    frame_start_s: float,
    frame_timestamp_ns: int,
    sequence: int,
    max_points: int,
    scan_duration_ns: int,
) -> LivoxPointFrame:
    nonempty = [sample for sample in subscans if len(sample.sensor_points)]
    if nonempty:
        points = np.concatenate([sample.sensor_points for sample in nonempty], axis=0)
        offsets = np.concatenate(
            [
                np.full(
                    (len(sample.sensor_points),),
                    max(0.0, sample.monotonic_s - frame_start_s),
                    dtype=np.float64,
                )
                for sample in nonempty
            ]
        )
    else:
        points = np.zeros((0, 4), dtype=np.float32)
        offsets = np.zeros((0,), dtype=np.float64)
    if len(points) > max_points:
        stride = math.ceil(len(points) / max_points)
        points = points[::stride][:max_points]
        offsets = offsets[::stride][:max_points]
    raw = np.zeros(len(points), dtype=POINT_DTYPE)
    if len(points):
        raw["x"] = points[:, 0]
        raw["y"] = points[:, 1]
        raw["z"] = points[:, 2]
        raw["intensity"] = points[:, 3]
        offset_ns = np.minimum(
            np.asarray(offsets * 1_000_000_000, dtype=np.uint64),
            max(0, scan_duration_ns - 1),
        )
        raw["offset_time_ns"] = offset_ns.astype(np.uint32)
    return LivoxPointFrame(
        points=raw,
        timestamp_ns=frame_timestamp_ns,
        sequence=sequence,
    )


def _velocity(
    command: DriverBridgeCommand,
    *,
    max_linear_mps: float,
    max_angular_rps: float,
) -> VelocityCommand:
    values = (command.walk_x, command.walk_y, command.walk_z)
    if not all(math.isfinite(value) and -1.0 <= value <= 1.0 for value in values):
        raise FormalFeederError("driver command is outside normalized bounds")
    return VelocityCommand(
        linear_x=command.walk_x * max_linear_mps,
        linear_y=command.walk_y * max_linear_mps,
        angular_z=command.walk_z * max_angular_rps,
    )


def _required_mapping(value: Any, field: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise FormalFeederError(f"RunPlan {field} must be an object")
    return value


def _required_text(value: Any, field: str) -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise FormalFeederError(f"RunPlan {field} must be a non-empty string")
    return value


def _positive_finite(value: Any, field: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, int | float)
        or not math.isfinite(float(value))
        or float(value) <= 0.0
    ):
        raise FormalFeederError(f"RunPlan {field} must be positive finite")
    return float(value)


def _finite_vector(value: Any, size: int, field: str) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) != size:
        raise FormalFeederError(f"RunPlan {field} must contain {size} numbers")
    if any(
        isinstance(item, bool) or not isinstance(item, int | float) or not math.isfinite(float(item)) for item in value
    ):
        raise FormalFeederError(f"RunPlan {field} must contain finite numbers")
    return tuple(float(item) for item in value)


def _single_sensor_stream(
    sensor_plan: dict[str, Any],
    stream_class: str,
) -> tuple[dict[str, Any], float]:
    streams = _required_mapping(
        sensor_plan.get("streams"),
        "launch.simulation.sensor_plan.streams",
    )
    values = streams.get(stream_class)
    if not isinstance(values, list) or len(values) != 1:
        raise FormalFeederError(f"RunPlan sensor_plan must declare exactly one {stream_class} stream")
    stream = _required_mapping(
        values[0],
        f"launch.simulation.sensor_plan.streams.{stream_class}[0]",
    )
    rate = _positive_finite(
        stream.get("rate_hz"),
        f"sensor_plan {stream_class} rate_hz",
    )
    return stream, rate


def _single_robot_config(
    *,
    physics_plan: dict[str, Any],
    control_plan: dict[str, Any],
    sensor_plan: dict[str, Any],
    sensors_enabled: bool,
) -> _RobotRuntimeConfig:
    robots = physics_plan.get("robots")
    if not isinstance(robots, list) or len(robots) != 1:
        raise FormalFeederError("formal feeder requires exactly one physics robot")
    robot = _required_mapping(robots[0], "physics_plan.robots[0]")
    package = _required_mapping(robot.get("package"), "physics_plan.robots[0].package")
    package_manifest = PurePosixPath(
        _required_text(package.get("manifest"), "physics_plan.robots[0].package.manifest")
    )
    instance_id = _required_text(
        robot.get("instance_id"),
        "physics_plan.robots[0].instance_id",
    )
    model = _required_mapping(robot.get("model"), "physics_plan.robots[0].model")
    spawn = _required_mapping(robot.get("spawn"), "physics_plan.robots[0].spawn")
    frames = robot.get("frames")
    if not isinstance(frames, list):
        raise FormalFeederError("RunPlan physics robot frames must be a list")
    body_names = [
        _required_text(frame.get("name"), "physics robot body frame name")
        for raw_frame in frames
        for frame in [_required_mapping(raw_frame, "physics robot frame")]
        if frame.get("role") == "body"
    ]
    if len(body_names) != 1:
        raise FormalFeederError("RunPlan physics robot must declare exactly one body frame")
    attach_root = _required_text(
        model.get("attach_root"),
        "physics robot model attach_root",
    )
    if attach_root != body_names[0]:
        raise FormalFeederError("RunPlan robot attach_root does not match its body frame")
    declared_frames = {
        _required_text(frame.get("name"), "physics robot frame name"): frame
        for raw_frame in frames
        for frame in [_required_mapping(raw_frame, "physics robot frame")]
    }

    controllers = control_plan.get("controllers")
    if not isinstance(controllers, list) or len(controllers) != 1:
        raise FormalFeederError("formal feeder requires exactly one robot controller")
    controller = _required_mapping(controllers[0], "control_plan.controllers[0]")
    if controller.get("instance_id") != instance_id:
        raise FormalFeederError("RunPlan controller does not own the physics robot")
    policy = _required_mapping(controller.get("policy"), "control_plan controller policy")
    profiles = _required_mapping(policy.get("profiles", {}), "controller policy profiles")
    if set(profiles) - {"stairs_up", "stairs_down"}:
        raise FormalFeederError("controller policy profiles must name stairs_up or stairs_down")
    policy_profiles = []
    for requirement, raw_profile in profiles.items():
        profile = _required_mapping(raw_profile, f"controller policy profiles.{requirement}")
        policy_profiles.append((
            requirement,
            _required_text(profile.get("artifact"), "profile artifact"),
            _required_text(profile.get("manifest"), "profile manifest"),
        ))
    timing = _required_mapping(controller.get("timing"), "control_plan controller timing")
    actuators = controller.get("actuator_channels")
    if (
        not isinstance(actuators, list)
        or not actuators
        or any(not isinstance(value, str) or not value or value != value.strip() for value in actuators)
        or len(set(actuators)) != len(actuators)
    ):
        raise FormalFeederError("RunPlan controller actuator_channels are invalid")

    lidar_body = ""
    lidar_site = ""
    if sensors_enabled:
        imu_stream, _ = _single_sensor_stream(sensor_plan, "imu")
        lidar_stream, _ = _single_sensor_stream(sensor_plan, "mid360")
        if imu_stream.get("instance_id") != instance_id or lidar_stream.get("instance_id") != instance_id:
            raise FormalFeederError("RunPlan sensor streams do not belong to the physics robot")
        lidar_frame = _required_text(
            lidar_stream.get("frame_id"),
            "sensor_plan mid360 frame_id",
        )
        namespace_prefix = f"{instance_id}/"
        if not lidar_frame.startswith(namespace_prefix):
            raise FormalFeederError("RunPlan mid360 frame is outside the robot namespace")
        lidar_body = lidar_frame[len(namespace_prefix) :]
        raycast_frame = _required_text(
            lidar_stream.get("raycast_frame_stable_id"),
            "sensor_plan mid360 raycast_frame_stable_id",
        )
        if not raycast_frame.startswith(namespace_prefix):
            raise FormalFeederError("RunPlan mid360 raycast frame is outside the robot namespace")
        lidar_site = raycast_frame[len(namespace_prefix) :]
    else:
        origins = [
            (
                _required_text(frame.get("name"), "physics sensor origin frame"),
                _required_text(
                    frame.get("parent_frame"),
                    "physics sensor origin parent",
                ),
            )
            for raw_frame in frames
            for frame in [_required_mapping(raw_frame, "physics robot frame")]
            if frame.get("role") == "sensor_origin"
        ]
        if len(origins) != 1:
            raise FormalFeederError("RunPlan physics robot must declare one sensor origin for engine binding")
        lidar_site, lidar_body = origins[0]
    if lidar_body not in declared_frames:
        raise FormalFeederError("RunPlan LiDAR body is not declared by the physics robot")
    site_frame = declared_frames.get(lidar_site)
    if site_frame is None or site_frame.get("role") != "sensor_origin":
        raise FormalFeederError("RunPlan LiDAR raycast frame is not a declared sensor origin")
    if site_frame.get("parent_frame") != lidar_body:
        raise FormalFeederError("RunPlan LiDAR raycast frame is not attached to the LiDAR body")

    position = _finite_vector(
        spawn.get("position_m"),
        3,
        "physics_plan robot spawn.position_m",
    )
    orientation = _finite_vector(
        spawn.get("quaternion_wxyz"),
        4,
        "physics_plan robot spawn.quaternion_wxyz",
    )
    quaternion_norm = math.sqrt(sum(value * value for value in orientation))
    if not math.isfinite(quaternion_norm) or abs(quaternion_norm - 1.0) > 1e-6:
        raise FormalFeederError("RunPlan robot spawn quaternion must be normalized")
    return _RobotRuntimeConfig(
        instance_id=instance_id,
        package_root=package_manifest.parent.as_posix(),
        model=_required_text(model.get("mjcf"), "physics robot model mjcf"),
        initial_keyframe=(
            None
            if model.get("initial_keyframe") is None
            else _required_text(
                model.get("initial_keyframe"),
                "physics robot model initial_keyframe",
            )
        ),
        base_body=body_names[0],
        lidar_body=lidar_body,
        lidar_site=lidar_site,
        position_m=(position[0], position[1], position[2]),
        quaternion_wxyz=(
            orientation[0],
            orientation[1],
            orientation[2],
            orientation[3],
        ),
        policy=_required_text(policy.get("artifact"), "controller policy artifact"),
        policy_hz=_positive_finite(
            timing.get("inference_hz"),
            "controller timing.inference_hz",
        ),
        actuator_names=tuple(actuators),
        policy_profiles=tuple(policy_profiles),
    )


def _run_plan_runtime_config(
    args: argparse.Namespace,
    plan: RunPlan,
) -> _RuntimeConfig:
    override_fields = {
        "session_id": "--session-id",
        "model_generation": "--model-generation",
        "reset_generation": "--reset-generation",
        "world": "--world",
        "imu_hz": "--imu-hz",
        "lidar_hz": "--lidar-hz",
    }
    supplied = [option for field, option in override_fields.items() if getattr(args, field) is not None]
    if str(args.start):
        supplied.append("--start")
    if args.policy_path is not None:
        supplied.append("--policy-path")
    if supplied:
        raise FormalFeederError(
            "Product RunPlan child rejects runtime identity or physics overrides: " + ", ".join(sorted(supplied))
        )
    if plan.env != "sim" or plan.controller != "subprocess":
        raise FormalFeederError("formal feeder RunPlan identity does not match direct-child identity")
    simulation = plan.simulation
    session = _required_mapping(
        simulation.get("session"),
        "launch.simulation.session",
    )
    runtime = _required_mapping(
        session.get("runtime"),
        "launch.simulation.session.runtime",
    )
    runtime_mode = _required_text(runtime.get("mode"), "simulation runtime mode")
    physics_plan = _required_mapping(
        simulation.get("physics_plan"),
        "launch.simulation.physics_plan",
    )
    session_id = _required_text(physics_plan.get("session_id"), "physics_plan session_id")
    world_entry = _required_mapping(
        physics_plan.get("world"),
        "launch.simulation.physics_plan.world",
    )
    world = _required_text(
        world_entry.get("mjcf"),
        "physics_plan world mjcf",
    )
    global_policy = _required_mapping(
        physics_plan.get("global_policy"),
        "launch.simulation.physics_plan.global_policy",
    )
    physics_timestep_s = _positive_finite(
        global_policy.get("timestep_s"),
        "physics_plan global_policy.timestep_s",
    )
    scenario_plan = simulation.get("scenario_plan")
    if scenario_plan is None:
        model_generation = 0
        reset_generation = 0
        kinematic_entities: tuple[_KinematicEntityConfig, ...] = ()
    else:
        scenario = _required_mapping(
            scenario_plan,
            "launch.simulation.scenario_plan",
        )
        raw_model_generation = scenario.get("model_generation")
        raw_reset_generation = scenario.get("reset_generation")
        if (
            isinstance(raw_model_generation, bool)
            or not isinstance(raw_model_generation, int)
            or raw_model_generation < 0
            or isinstance(raw_reset_generation, bool)
            or not isinstance(raw_reset_generation, int)
            or raw_reset_generation < 0
        ):
            raise FormalFeederError("RunPlan scenario generations are invalid")
        model_generation = raw_model_generation
        reset_generation = raw_reset_generation
        scenario_runtime = ScenarioRuntime.from_plan(scenario)
        bindings = dict(scenario_runtime.mujoco_kinematic_bindings)
        raw_entities = physics_plan.get("kinematic_entities", [])
        if not isinstance(raw_entities, list):
            raise FormalFeederError("physics_plan kinematic_entities must be a list")
        parsed_entities: list[_KinematicEntityConfig] = []
        for index, raw_entity in enumerate(raw_entities):
            entity = _required_mapping(
                raw_entity,
                f"physics_plan.kinematic_entities[{index}]",
            )
            entity_id = _required_text(entity.get("entity_id"), "kinematic entity_id")
            model = _required_mapping(entity.get("model"), "kinematic entity model")
            attach_root = _required_text(model.get("attach_root"), "kinematic attach_root")
            if bindings.get(entity_id) != f"{entity_id}/{attach_root}":
                raise FormalFeederError("scenario and physics kinematic entity bindings disagree")
            package = _required_mapping(entity.get("package"), "kinematic entity package")
            manifest = PurePosixPath(
                _required_text(package.get("manifest"), "kinematic entity package manifest")
            )
            transform = _required_mapping(
                entity.get("initial_transform"),
                "kinematic entity initial_transform",
            )
            position = _finite_vector(
                transform.get("position_m"),
                3,
                "kinematic entity position_m",
            )
            quaternion = _finite_vector(
                transform.get("quaternion_wxyz"),
                4,
                "kinematic entity quaternion_wxyz",
            )
            parsed_entities.append(
                _KinematicEntityConfig(
                    entity_id=entity_id,
                    package_root=manifest.parent.as_posix(),
                    model=_required_text(model.get("mjcf"), "kinematic entity model mjcf"),
                    attach_root=attach_root,
                    position_m=(position[0], position[1], position[2]),
                    quaternion_wxyz=(quaternion[0], quaternion[1], quaternion[2], quaternion[3]),
                )
            )
        if set(bindings) != {entity.entity_id for entity in parsed_entities}:
            raise FormalFeederError("scenario and physics kinematic entity sets disagree")
        kinematic_entities = tuple(parsed_entities)
    sensor_plan = _required_mapping(
        simulation.get("sensor_plan"),
        "launch.simulation.sensor_plan",
    )
    control_plan = _required_mapping(
        simulation.get("control_plan"),
        "launch.simulation.control_plan",
    )
    sensors_enabled = plan.has_process("lidar")
    camera_setting = plan.host_config.get("enable_camera", False)
    if not isinstance(camera_setting, bool):
        raise FormalFeederError("host_config enable_camera must be bool")
    camera_provider = plan.has_process("camera")
    if camera_setting and not camera_provider:
        raise FormalFeederError("host_config enable_camera requires a camera process provider")
    if not any(sensor_plan.get("streams", {}).get(kind) for kind in ("rgb", "depth")):
        camera_setting = False
    camera_stream_rates: dict[str, float] | None = None
    camera_source = "mujoco_camera"
    if camera_setting and any(
        any(key in stream for key in ("owner", "source", "transport"))
        for kind in ("rgb", "depth") for stream in sensor_plan.get("streams", {}).get(kind, [])
    ):
        camera_stream_rates = {}
        for kind in ("rgb", "depth"):
            if not sensor_plan.get("streams", {}).get(kind):
                continue
            stream, rate = _single_sensor_stream(sensor_plan, kind)
            route = (stream.get("owner"), stream.get("source"), stream.get("transport"))
            if route == ("visual", "unreal_camera", "camera_shm") and runtime_mode == "unreal":
                source = "unreal_camera"
            elif route == ("sensor_runtime", "mujoco_camera", "camera_shm"):
                source = "mujoco_camera"
            else:
                raise FormalFeederError(
                    f"unsupported formal camera route for {kind}: {'/'.join(map(str, route))}; "
                    "requires sensor_runtime/mujoco_camera/camera_shm or explicit Unreal presentation"
                )
            if camera_stream_rates and source != camera_source:
                raise FormalFeederError("Product RGB-D endpoint cannot mix camera source owners")
            camera_source = source
            camera_stream_rates[kind] = rate
        camera_hz = max(camera_stream_rates.values())
    elif camera_setting:
        _, rgb_hz = _single_sensor_stream(sensor_plan, "rgb")
        _, depth_hz = _single_sensor_stream(sensor_plan, "depth")
        if rgb_hz != depth_hz:
            raise FormalFeederError("sensor_plan RGB and depth rate_hz must match")
        camera_hz = rgb_hz
    else:
        camera_hz = None
    if plan.has_process("slam") and not sensors_enabled:
        raise FormalFeederError("simulation truth localization requires lidar")
    measurements_requested = any(
        sensor_plan.get("streams", {}).get(kind) for kind in ("thermal", "acoustic", "semantic")
    )
    required_roles = (
        *((LIDAR_ROLE, IMU_ROLE) if sensors_enabled else ()),
        *((CAMERA_ROLE,) if camera_setting or measurements_requested else ()),
    )
    process_names = {process.name for process in plan.processes}
    missing_roles = [role for role in required_roles if role not in process_names]
    if missing_roles:
        raise FormalFeederError("RunPlan is missing required sensor endpoint: " + ", ".join(missing_roles))
    truth_localization = bool(
        plan.has_process("slam")
        and "--navigation-fixture" in cast(Any, plan.process("slam").command).argv
    )
    publish_odom_prior = truth_localization
    robot = _single_robot_config(
        physics_plan=physics_plan,
        control_plan=control_plan,
        sensor_plan=sensor_plan,
        sensors_enabled=sensors_enabled,
    )
    if sensors_enabled:
        _, imu_hz = _single_sensor_stream(sensor_plan, "imu")
        _, lidar_hz = _single_sensor_stream(sensor_plan, "mid360")
        step_period_s = 1.0 / imu_hz
    else:
        imu_hz = None
        lidar_hz = None
        step_period_s = physics_timestep_s
    if camera_stream_rates is not None and any(rate > 1.0 / step_period_s for rate in camera_stream_rates.values()):
        raise FormalFeederError("selected camera rate exceeds physical sampling rate; no implicit downsampling")
    try:
        gnss = planned_gnss(
            sensor_plan, instance_id=robot.instance_id, max_hz=imu_hz,
            body_names={frame["name"] for frame in physics_plan["robots"][0]["frames"]
                        if frame.get("role") == "body"},
        )
    except ValueError as exc:
        raise FormalFeederError(f"invalid GNSS plan: {exc}") from exc
    measurements = None
    if measurements_requested:
        from sim.scripts.mujoco.formal_measurements import planned_measurements

        try:
            measurements = planned_measurements(sensor_plan, instance_id=robot.instance_id,
                body_names={frame["name"] for frame in physics_plan["robots"][0]["frames"]},
                max_hz=1.0 / step_period_s, camera_endpoint_available=CAMERA_ROLE in required_roles)
        except ValueError as exc:
            raise FormalFeederError(f"invalid measurement plan: {exc}") from exc
    return _RuntimeConfig(
        session_id=session_id,
        model_generation=model_generation,
        reset_generation=reset_generation,
        world=world,
        physics_timestep_s=physics_timestep_s,
        step_period_s=step_period_s,
        imu_hz=imu_hz,
        lidar_hz=lidar_hz,
        sensors_enabled=sensors_enabled,
        camera_enabled=camera_setting,
        camera_hz=camera_hz,
        sensor_roles=required_roles,
        publish_odom_prior=publish_odom_prior,
        publish_registered_cloud_fixture=truth_localization,
        viewer_enabled=runtime_mode == "preview",
        robot=robot,
        scenario_plan=(None if scenario_plan is None else scenario),
        kinematic_entities=kinematic_entities,
        gnss=gnss,
        measurements=measurements,
        camera_stream_rates=camera_stream_rates,
        visual_enabled=runtime_mode == "unreal",
        camera_source=camera_source,
    )


def _step(
    engine: Any,
    velocity: VelocityCommand,
    *,
    period_s: float,
    step_seq: int,
    scenario: _ScenarioFeed | None = None,
) -> tuple[Any, int]:
    if step_seq >= (1 << 64) - 1:
        raise FormalFeederError("physics step sequence exhausted")
    next_step = step_seq + 1
    if scenario is not None:
        scenario.before_step(period_s)
    state = engine.step_sensor_tick(velocity, period_s)
    return state, next_step


def _readiness_payload(
    *,
    product_session_id: str,
    product: str,
    config: _RuntimeConfig,
) -> dict[str, Any]:
    endpoints = [{"protocol": "driver-v2", "role": "driver_bridge"}]
    endpoints.extend({"protocol": "ltu1-v1", "role": role} for role in config.sensor_roles)
    return {
        "backend": "mujoco",
        "endpoints": endpoints,
        "env": "sim",
        "product_session_id": product_session_id,
        "first_physics_step_applied": True,
        "model_generation": config.model_generation,
        "process": _PROCESS_NAME,
        "product": product,
        "protocol": "mujoco-feeder-v1",
        "ready": True,
        "reset_generation": config.reset_generation,
        "role": _PROCESS_NAME,
        "schema": SIM_FEEDER_SCHEMA,
        "session_id": config.session_id,
    }


def _stop_payload(
    *,
    product_session_id: str,
    product: str,
    stopped: DriverBridgeStoppedEvidence,
) -> dict[str, Any]:
    return {
        "schema": MOTION_STOP_SCHEMA,
        "product_session_id": product_session_id,
        "product": product,
        "process": _PROCESS_NAME,
        "outcome": "zero_applied",
        "bridge_boot_id": stopped.bridge_boot_id,
        "controller_boot_id": stopped.controller_boot_id,
        "bridge_command_seq": stopped.bridge_command_seq,
        "applied_step_seq": stopped.applied_step_seq,
        "command_kind": stopped.kind,
        "walk_x": stopped.walk_x,
        "walk_y": stopped.walk_y,
        "walk_z": stopped.walk_z,
        "terminal_ack": stopped.terminal_ack,
    }


def _shutdown(
    *,
    session: DriverBridgeSession,
    engine: Any,
    current_velocity: VelocityCommand,
    current_command: DriverBridgeCommand,
    previous_state: Any,
    motion: _PhysicalMotionEvidence,
    pending_ready: bool,
    step_seq: int,
    period_s: float,
    max_linear_mps: float,
    max_angular_rps: float,
    scenario: _ScenarioFeed | None = None,
    emergency: bool = False,
) -> tuple[DriverBridgeStoppedEvidence, int]:
    if pending_ready:
        state, step_seq = _step(
            engine,
            VelocityCommand() if emergency else current_velocity,
            period_s=period_s,
            step_seq=step_seq,
            scenario=scenario,
        )
        session.heartbeat(step_seq=step_seq)
        session.confirm_ready()
        if not emergency:
            motion.observe(
                current_command,
                before=previous_state,
                after=state,
                step_seq=step_seq,
                clearance_m=engine.get_support_clearance(),
            )
        previous_state = state

    while True:
        command = session.begin_deactivate()
        current_command = command
        if command.kind not in {"deactivate_zero", "safety_zero"}:
            raise FormalFeederError("shutdown refuses to physically replay pending navigation")
        velocity = _velocity(
            command,
            max_linear_mps=max_linear_mps,
            max_angular_rps=max_angular_rps,
        )
        state, step_seq = _step(
            engine,
            velocity,
            period_s=period_s,
            step_seq=step_seq,
            scenario=scenario,
        )
        session.complete_step(command, step_seq=step_seq)
        if not emergency:
            motion.observe(
                current_command,
                before=previous_state,
                after=state,
                step_seq=step_seq,
                clearance_m=engine.get_support_clearance(),
            )
        previous_state = state
        if command.kind == "deactivate_zero":
            break
    return session.wait_stopped(), step_seq


def _execute(
    args: argparse.Namespace,
    plan: RunPlan,
    session_root: Path,
    product_session_id: str,
    stop_event: threading.Event,
    services: _Services,
) -> int:
    engine: Any | None = None
    viewer: Any | None = None
    viewer_input: ViewerInput | None = None
    visual: Any | None = None
    sensors: dict[str, SensorPublisherClient] = {}
    camera: Any | None = None
    ue_camera = False
    sensor_pipeline: _SensorPipeline | None = None
    measurements: FormalMeasurements | None = None
    measurement_publisher: _RecordPublisher | None = None
    measurement_control: Any | None = None
    measurement_archive: Any | None = None
    scenario: _ScenarioFeed | None = None
    status: _Status | None = None
    driver: DriverBridgeClient | None = None
    session: DriverBridgeSession | None = None
    profiles: _PolicyProfiles | None = None
    current_velocity: VelocityCommand | None = None
    current_command: DriverBridgeCommand | None = None
    previous_state: Any | None = None
    motion: _PhysicalMotionEvidence | None = None
    pending_ready = False
    step_seq = 0
    period_s: float | None = None
    max_linear_mps = float(args.max_linear_mps)
    max_angular_rps = float(args.max_angular_rps)
    protocol_active = False
    stop_completed = False
    failure_end_s: float | None = None
    result = 1
    try:
        config = _run_plan_runtime_config(args, plan)
        ue_camera = config.camera_enabled and config.camera_source == "unreal_camera"
        gnss = (FormalGnss(config.gnss, product_session_id, config.model_generation, config.reset_generation)
                if config.gnss is not None else None)
        period_s = config.step_period_s
        viewer_requested = args.viewer
        if viewer_requested is None:
            viewer_requested = config.viewer_enabled
        if config.visual_enabled and viewer_requested:
            raise FormalFeederError("Unreal presentation cannot also open a MuJoCo viewer")
        world_path, robot_path, policy_path = services.snapshot_artifacts(
            session_root,
            config,
            retain_world_visuals=(
                viewer_requested
                or config.camera_enabled
                or config.measurements is not None
                or args.lidar_backend != "mujoco_lidar"
                or args.mujoco_lidar_backend != "cpu"
            ),
        )
        engine = services.build_engine(
            world=world_path,
            drive_mode=str(args.drive_mode),
            start=list(config.robot.position_m),
            start_orientation_wxyz=list(config.robot.quaternion_wxyz),
            mujoco_memory=str(args.mujoco_memory),
            robot_xml=robot_path,
            base_body_name=config.robot.base_body,
            lidar_body_name=config.robot.lidar_body,
            lidar_site_name=config.robot.lidar_site,
            physics_timestep_s=config.physics_timestep_s,
            controller_actuator_names=list(config.robot.actuator_names),
            mid360_pattern=args.mid360_pattern,
            mid360_samples_per_frame=int(args.mid360_samples_per_frame),
            lidar_backend=str(args.lidar_backend),
            mujoco_lidar_backend=str(args.mujoco_lidar_backend),
            require_product_lidar_backend=True,
            policy_path=policy_path,
            policy_freq_hz=config.robot.policy_hz,
            max_linear_vel=float(args.max_linear_mps),
            max_angular_vel=float(args.max_angular_rps),
            initial_keyframe=config.robot.initial_keyframe,
            camera_configs=(
                [
                    CameraConfig(
                        name="front_camera",
                        width=640,
                        height=480,
                        fovy=60.0,
                        render_depth=(config.camera_stream_rates is None or "depth" in config.camera_stream_rates),
                        fps=float(cast(float, config.camera_hz)),
                    )
                ]
                if config.camera_enabled and not ue_camera
                else None
            ),
        )
        profiles = _PolicyProfiles(engine, policy_path, config.robot)
        if config.scenario_plan is not None:
            scenario = _ScenarioFeed(
                engine=engine,
                runtime=ScenarioRuntime.from_plan(config.scenario_plan),
                services=services,
                session_root=session_root,
                config=config,
            )
            scenario.start()
        if viewer_requested:
            viewer_input = viewer_input_from_run_plan(
                plan,
                client_type=cast(Any, NativeOperatorMotionClient),
            )
            viewer = LiveViewer(
                engine.model, engine.capture_state(), config.robot.position_m,
                lambda: _read_navigation_status(session_root / "nav.status.json", product_session_id),
                goal_input=ViewerGoal(plan, session_root, product_session_id),
                body_name=config.robot.base_body,
                read_keyboard_status=(
                    (lambda: viewer_input.status_message) if viewer_input is not None else None
                ),
            )
            if viewer_input is not None:
                viewer_input.start()
        endpoint_files = dict(_SENSOR_ENDPOINTS)
        for role in config.sensor_roles:
            sensors[role] = services.connect_sensor(
                session_root / endpoint_files[role],
                role=role,
                product_session_id=product_session_id,
                timeout_s=_ENDPOINT_TIMEOUT_S,
            )
        driver = services.connect_driver(
            session_root / "driver.ready.json",
            product_session_id=product_session_id,
            timeout_s=_ENDPOINT_TIMEOUT_S,
        )
        session = services.create_session(
            driver,
            expected_product_session_id=product_session_id,
        )

        started_s = services.monotonic()
        started_wall_s = services.wall_time()
        streams: dict[str, _StreamStats] = {}
        if config.sensors_enabled:
            if config.imu_hz is None or config.lidar_hz is None:
                raise FormalFeederError("enabled sensor pipeline has no RunPlan rates")
            streams["imu"] = _StreamStats(float(config.imu_hz))
            streams["lidar"] = _StreamStats(float(config.lidar_hz))
        if config.camera_enabled:
            if config.camera_hz is None:
                raise FormalFeederError("enabled camera pipeline has no RunPlan rate")
            if config.camera_stream_rates is None:
                streams["camera_rgbd"] = _StreamStats(float(config.camera_hz))
            else:
                streams.update({
                    f"camera_{kind}": _StreamStats(rate) for kind, rate in config.camera_stream_rates.items()
                })
        measurement_tx = None
        if config.measurements is not None:
            from sim.runtime.recording.measurement_archive import MeasurementArchive
            from sim.scripts.mujoco.formal_measurements import FormalMeasurements

            measurement_tx = _StreamStats(0)
            measurement_publisher = _RecordPublisher(name="measurements", client=sensors[CAMERA_ROLE],
                                                       stats=measurement_tx, latest_only=True)

            def enqueue_measurements(wire: bytes) -> None:
                assert measurement_tx is not None and measurement_publisher is not None
                measurement_tx.due(count=1, dropped=0, lateness_s=0)
                measurement_publisher.enqueue(wire)

            measurement_archive = MeasurementArchive(session_root / "measurements", product_session_id=product_session_id,
                session_id=config.measurements.sensor_plan["session_id"], sensor_ids=list(config.measurements.configurations))
            measurements = FormalMeasurements(config.measurements, product_session_id=product_session_id,
                read_state=engine.measurement_state, enqueue=enqueue_measurements,
                model_generation=config.model_generation, reset_generation=config.reset_generation,
                on_record=measurement_archive.append)
            measurement_control = services.connect_measurement_control(product_session_id=product_session_id,
                session_id=config.measurements.sensor_plan["session_id"])
        status = _Status(
            services=services,
            session_root=session_root,
            product_session_id=product_session_id,
            product=plan.product,
            started_s=started_s,
            streams=streams,
            gnss=gnss,
            measurements=measurements,
            measurement_tx=measurement_tx,
        )
        if config.camera_enabled and not ue_camera:
            camera = _CameraPipeline(
                services=services,
                client=sensors[CAMERA_ROLE],
                engine=engine,
                session_root=session_root,
                started_s=started_s,
                started_wall_s=started_wall_s,
                rate_hz=cast(float, config.camera_hz),
                stats=streams.get("camera_rgbd"),
                stream_rates=config.camera_stream_rates,
                stream_stats={kind: streams[f"camera_{kind}"] for kind in config.camera_stream_rates}
                if config.camera_stream_rates is not None else None,
            )
            camera.publish_initial()

        if viewer is not None:
            # MjrContext construction holds the GIL while uploading scene assets.
            # Finish it before starting the physical heartbeat/READY deadlines.
            # ProductControl owns the startup deadline and signals cancellation.
            viewer.wait_until_initialized(stop_event)

        if config.visual_enabled:
            visual = services.create_visual(plan=plan, session_root=session_root,
                product_session_id=product_session_id, engine=engine, config=config)
            visual.start()
            if ue_camera:
                camera = services.create_camera_relay(
                    sensor_plan=dict(plan.simulation["sensor_plan"]), allocation=visual.allocation,
                    product_session_id=product_session_id, model_generation=config.model_generation,
                    reset_generation=config.reset_generation, client=sensors[CAMERA_ROLE], services=services,
                    session_root=session_root,
                    stream_stats={kind: streams[f"camera_{kind}"] for kind in config.camera_stream_rates or {}},
                )
            visual_deadline_s = services.monotonic() + _VISUAL_STARTUP_TIMEOUT_S
            startup_snapshot = None
            startup_epoch_s = services.wall_time()
            while True:
                if stop_event.is_set():
                    raise FormalFeederError("Unreal presentation startup cancelled")
                snapshot = visual.republish() if ue_camera and startup_snapshot is not None else visual.publish()
                if ue_camera:
                    assert camera is not None
                    startup_snapshot = snapshot
                    camera.observe_truth(snapshot, epoch_s=startup_epoch_s)
                    camera.publish_due(monotonic_s=services.monotonic())
                if visual.ready() and (not ue_camera or (camera is not None and camera.ready())):
                    break
                if services.monotonic() >= visual_deadline_s:
                    raise FormalFeederError("Unreal presentation startup timed out before visual/camera ACTIVE")
                services.wait(stop_event, 0.05)

        activation = session.activate()
        current_velocity = _velocity(
            activation,
            max_linear_mps=max_linear_mps,
            max_angular_rps=max_angular_rps,
        )
        state, step_seq = _step(
            engine,
            current_velocity,
            period_s=config.step_period_s,
            step_seq=0,
            scenario=scenario,
        )
        _require_stable_pose(state, engine.get_support_clearance())
        session.complete_step(activation, step_seq=step_seq)
        state, step_seq = _step(
            engine,
            current_velocity,
            period_s=config.step_period_s,
            step_seq=step_seq,
            scenario=scenario,
        )
        _require_stable_pose(state, engine.get_support_clearance())
        session.heartbeat(step_seq=step_seq)
        session.confirm_ready()
        protocol_active = True
        current_command = activation
        previous_state = state
        motion = _PhysicalMotionEvidence()
        motion.observe_pose(state, engine.get_support_clearance())

        services.publish_readiness(
            session_root,
            _READINESS_NAME,
            _readiness_payload(
                product_session_id=product_session_id,
                product=plan.product,
                config=config,
            ),
        )
        started_s = services.monotonic()
        started_wall_s = services.wall_time()
        status.begin(started_s)
        if camera is not None:
            camera.begin(started_s=started_s, started_wall_s=started_wall_s)
        status.running(started_s, force=True)
        deadline = _AbsoluteDeadline.start(
            period_s=config.step_period_s,
            now_s=started_s,
        )
        viewer_period_s = 1.0 / float(args.viewer_hz)
        next_viewer_s = started_s
        next_motion_evidence_s = started_s
        motion_evidence_write_failures = 0
        next_heartbeat_s = started_s + _HEARTBEAT_PERIOD_S
        next_visual_s = started_s
        visual_period_s = 1.0 / max(30.0, *(config.camera_stream_rates or {"default": 30.0}).values())
        sensor_pipeline = (
            _SensorPipeline(
                services=services,
                lidar=sensors[LIDAR_ROLE],
                imu=sensors[IMU_ROLE],
                engine=engine,
                imu_hz=streams["imu"].expected_hz,
                lidar_hz=streams["lidar"].expected_hz,
                samples_per_frame=int(args.mid360_samples_per_frame),
                max_points=int(args.max_points),
                publish_odom_prior=config.publish_odom_prior,
                publish_registered_cloud_fixture=(
                    config.publish_registered_cloud_fixture
                ),
                started_s=started_s,
                started_wall_s=started_wall_s,
                imu_stats=streams["imu"],
                lidar_stats=streams["lidar"],
                gnss=gnss,
                max_frame_age_s=float(
                    dict(cast(Any, plan.process("nav").command).env).get("LINGTU_NAV_CLOUD_MAX_AGE_S", 0.6)
                ) if plan.has_process("nav") else 0.6,
            )
            if config.sensors_enabled
            else None
        )
        with services.wait_scope(stop_event) as wait:
            while not stop_event.is_set():
                if viewer is not None and not viewer.is_running():
                    stop_event.set()
                    break
                tick = deadline.wait_next(services, stop_event, wait=wait)
                if tick is None:
                    break
                command: DriverBridgeCommand | None = None
                if not pending_ready and services.command_available(session, driver):
                    command = session.receive_command()
                    current_command = command
                    current_velocity = _velocity(
                        command,
                        max_linear_mps=max_linear_mps,
                        max_angular_rps=max_angular_rps,
                    )
                step_started = time.perf_counter()
                state, step_seq = _step(
                    engine,
                    current_velocity,
                    period_s=config.step_period_s,
                    step_seq=step_seq,
                    scenario=scenario,
                )
                step_ms = (time.perf_counter() - step_started) * 1000.0
                if viewer is not None:
                    viewer.observe_pose(
                        started_wall_s + (tick.now_s - started_s), state.position, state.orientation,
                    )
                if visual is not None and tick.now_s + 1e-12 >= next_visual_s:
                    snapshot = visual.publish()
                    if ue_camera:
                        assert camera is not None
                        camera.observe_truth(snapshot, epoch_s=started_wall_s + tick.now_s - started_s)
                    # Keep the fractional remainder: now+period at 200 Hz
                    # quantizes a 30 Hz request down to 28.57 Hz.
                    next_visual_s += (math.floor((tick.now_s - next_visual_s) / visual_period_s + 1e-9) + 1) * visual_period_s
                if command is not None:
                    session.complete_step(command, step_seq=step_seq)
                    pending_ready = True
                elif pending_ready or tick.now_s + 1e-12 >= next_heartbeat_s:
                    session.heartbeat(step_seq=step_seq)
                    next_heartbeat_s = tick.now_s + _HEARTBEAT_PERIOD_S
                    if pending_ready:
                        pending_ready = not session.confirm_ready(
                            input_available=lambda: services.driver_input_available(driver),
                        )
                if profiles.step(session, current_velocity, state, tick.now_s):
                    _publish_session_bytes(
                        session_root, "mujoco_feeder.profiles.json",
                        json.dumps({
                            "product_session_id": product_session_id,
                            "events": profiles.events,
                        }, allow_nan=False).encode(),
                    )
                motion.observe(
                    current_command,
                    before=previous_state,
                    after=state,
                    step_seq=step_seq,
                    clearance_m=engine.get_support_clearance(),
                )
                previous_state = state
                if sensor_pipeline is not None:
                    sensor_pipeline.publish_step(state, tick=tick)
                motion.observe_contacts(engine.model, engine.data, config.robot.base_body)
                if tick.now_s >= next_motion_evidence_s:
                    try:
                        _publish_session_bytes(
                            session_root, "mujoco_feeder.live.json",
                            json.dumps({
                                "product_session_id": product_session_id,
                                "position_m": list(_position(state)),
                                "yaw_rad": _yaw(state),
                                "step_seq": step_seq,
                                "monotonic_s": tick.now_s,
                                "path_length_xy_m": motion.path_length_xy_m,
                                "entity_contact_steps": motion.entity_contact_steps,
                                "support_normal_disagreements": motion.support_normal_disagreements,
                                "first_contact_geom": motion.first_contact_geom,
                                "write_failures": motion_evidence_write_failures,
                                "scenario_write_failures": scenario.write_failures if scenario is not None else 0,
                                "physics_ms": step_ms,
                                "viewer_ms": viewer.frame_ms if viewer is not None else 0.0,
                            }, allow_nan=False).encode(),
                        )
                    except PermissionError:
                        # Windows readers may briefly deny replacement of this
                        # diagnostic snapshot. Retry next update, never stall physics.
                        motion_evidence_write_failures += 1
                    next_motion_evidence_s = tick.now_s + 0.5
                if viewer is not None and tick.now_s + 1e-12 >= next_viewer_s:
                    trace = motion.trajectory
                    stride = max(1, math.ceil(len(trace) / 300))
                    preview = trace[::stride]
                    if trace and preview[-1] is not trace[-1]:
                        preview.append(trace[-1])
                    viewer.submit(
                        engine.capture_state(), state.position,
                        [sample[1:4] for sample in preview],
                    )
                    next_viewer_s = tick.now_s + viewer_period_s
                if camera is not None:
                    camera.publish_due(
                        monotonic_s=tick.due_s,
                        observed_s=tick.now_s,
                    )
                if measurements is not None:
                    assert measurement_publisher is not None
                    measurement_publisher.raise_if_failed()
                    measurements.apply_commands(measurement_control, now_s=services.wall_time(),
                        sim_time_ns=round(float(engine.sim_time) * 1e9))
                    measurements.sample(sim_time_s=float(engine.sim_time),
                        mapped_epoch_s=started_wall_s + tick.now_s - started_s, physics_sequence=step_seq)
                status.running(tick.now_s)

        measurement_end_s = services.monotonic()
        stopped, step_seq = _shutdown(
            session=session,
            engine=engine,
            current_velocity=current_velocity,
            current_command=current_command,
            previous_state=previous_state,
            motion=motion,
            pending_ready=pending_ready,
            step_seq=step_seq,
            period_s=config.step_period_s,
            max_linear_mps=max_linear_mps,
            max_angular_rps=max_angular_rps,
            scenario=scenario,
        )
        stop_completed = True
        _publish_session_bytes(
            session_root, "mujoco_feeder.contacts.json",
            json.dumps({
                "product_session_id": product_session_id,
                "complete": True,
                "entity_contact_steps": motion.entity_contact_steps,
                "first_contact_geom": motion.first_contact_geom,
                "first_contact": motion.first_contact,
                "contacts_by_geom": dict(motion.contacts_by_geom),
                "support_normal_disagreements": motion.support_normal_disagreements,
                "first_support_normal_disagreement": motion.first_support_normal_disagreement,
                "step_seq": step_seq,
            }, allow_nan=False).encode(),
        )
        if sensor_pipeline is not None:
            sensor_pipeline.close()
        if camera is not None:
            camera.close()
            if ue_camera:
                relay_evidence = camera.evidence()
                camera = None
                _publish_session_bytes(session_root, "camera_relay.evidence.json",
                    json.dumps(relay_evidence, allow_nan=False).encode())
        if measurements is not None:
            measurements.close()
        if measurement_publisher is not None:
            measurement_publisher.close()
        status.finish("stopped", measurement_end_s)
        services.publish_evidence(
            session_root=session_root,
            target="mujoco_feeder.stop.json",
            payload=_stop_payload(
                product_session_id=product_session_id,
                product=plan.product,
                stopped=stopped,
            ),
        )
        services.publish_motion(
            session_root=session_root,
            payload=motion.payload(
                product_session_id=product_session_id,
                product=plan.product,
                stopped=stopped,
            ),
        )
        result = 0
    except Exception as exc:
        _report_failure(exc)
        failure_end_s = services.monotonic()
        if (
            protocol_active
            and not stop_completed
            and session is not None
            and engine is not None
            and current_velocity is not None
            and current_command is not None
            and previous_state is not None
            and motion is not None
            and period_s is not None
        ):
            try:
                stopped, step_seq = _shutdown(
                    session=session,
                    engine=engine,
                    current_velocity=current_velocity,
                    current_command=current_command,
                    previous_state=previous_state,
                    motion=motion,
                    pending_ready=pending_ready,
                    step_seq=step_seq,
                    period_s=period_s,
                    max_linear_mps=max_linear_mps,
                    max_angular_rps=max_angular_rps,
                    scenario=scenario,
                    emergency=True,
                )
                stop_completed = True
                services.publish_evidence(
                    session_root=session_root,
                    target="mujoco_feeder.stop.json",
                    payload=_stop_payload(
                        product_session_id=product_session_id,
                        product=plan.product,
                        stopped=stopped,
                    ),
                )
            except Exception as shutdown_exc:
                _report_failure(FormalFeederError(f"emergency shutdown failed: {shutdown_exc}"))
        result = 1
    finally:
        cleanup_failed = False
        if ue_camera and camera is not None:
            try:
                camera.close()
            except Exception as camera_exc:
                _report_failure(FormalFeederError(f"UE camera relay cleanup failed: {camera_exc}"))
                cleanup_failed = True
            # close settles queued samples before rethrowing a worker failure.
            # Save the settled evidence independently; do not lose the failure
            # counters simply because close reported the original error.
            try:
                _publish_session_bytes(session_root, "camera_relay.evidence.json",
                    json.dumps(camera.evidence(), allow_nan=False).encode())
            except Exception as camera_exc:
                _report_failure(FormalFeederError(f"UE camera relay evidence failed: {camera_exc}"))
                cleanup_failed = True
            finally:
                camera = None
        if visual is not None:
            try:
                visual.close()
            except Exception as visual_exc:
                _report_failure(FormalFeederError(f"Unreal presentation cleanup failed: {visual_exc}"))
                cleanup_failed = True
        if viewer_input is not None:
            try:
                viewer_input.close()
            except Exception:
                cleanup_failed = True
        if measurement_control is not None:
            try:
                measurement_control.close()
            except Exception:
                cleanup_failed = True
        if measurement_archive is not None:
            try:
                measurement_archive.close()
            except Exception:
                cleanup_failed = True
        if viewer is not None:
            try:
                viewer.close()
            except Exception:
                cleanup_failed = True
        if sensor_pipeline is not None:
            try:
                sensor_pipeline.close()
            except Exception:
                cleanup_failed = True
        if session is not None:
            try:
                session.close()
            except Exception:
                cleanup_failed = True
        elif driver is not None:
            try:
                driver.close()
            except Exception:
                cleanup_failed = True
        if camera is not None:
            try:
                camera.close()
            except Exception:
                cleanup_failed = True
        if measurements is not None:
            try:
                measurements.close()
            except Exception:
                cleanup_failed = True
        if measurement_publisher is not None:
            try:
                measurement_publisher.close()
            except Exception:
                cleanup_failed = True
        for sensor in sensors.values():
            try:
                sensor.close()
            except Exception:
                cleanup_failed = True
        if engine is not None:
            try:
                engine.close()
            except Exception:
                cleanup_failed = True
        if cleanup_failed:
            result = 1
        if result != 0 and status is not None:
            # Workers settle their outstanding stream slots during close. A
            # terminal status before that would claim incomplete accounting.
            try:
                status.finish("failed", failure_end_s if failure_end_s is not None else services.monotonic())
            except Exception as status_exc:
                _report_failure(FormalFeederError(f"failed feeder status could not be built: {status_exc}"))
    return result


def main(argv: Sequence[str] | None = None) -> int:
    """Run one formal, Supervisor-owned MuJoCo feeder process."""

    try:
        args = _parser().parse_args(argv)
    except SystemExit as exc:
        return int(cast(int, exc.code))
    stop_event = threading.Event()
    with _installed_stop_handlers(stop_event):
        try:
            plan, session_root, product_session_id = _load_run_plan(os.environ)
        except Exception:
            return 1
        return _execute(
            args,
            plan,
            session_root,
            product_session_id,
            stop_event,
            _SERVICES,
        )


def _reject_duplicate_json_pairs(
    pairs: list[tuple[str, Any]],
) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate RunPlan JSON key: {key}")
        result[key] = value
    return result


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"invalid RunPlan JSON constant: {value}")


if __name__ == "__main__":
    raise SystemExit(main())
