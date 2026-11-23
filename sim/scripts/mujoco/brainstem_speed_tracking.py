"""Measure Brainstem CTS v39 command execution in a loopback MuJoCo simulation."""

from __future__ import annotations

import argparse
import csv
import math
import threading
import time
from pathlib import Path

from sim.scripts.mujoco.brainstem_cts_v39 import open_brainstem

WALK_PERIOD_S = 0.1
DEFAULT_SEGMENTS = ((7.0, 0.0, 0.15, 0.0), (7.0, 0.0, -0.15, 0.0),
                    (4.0, 0.35, 0.0, 0.0), (4.0, 0.0, 0.0, 0.6))
CSV_FIELDS = (
    "sim_time_s", "segment", "walk_sequence", "gains", "mode", "profile",
    "desired_vx_mps", "desired_vy_mps", "desired_wz_radps",
    "sent_vx_mps", "sent_vy_mps", "sent_wz_radps",
    "policy_vx_mps", "policy_vy_mps", "policy_wz_radps",
    "measured_vx_mps", "measured_vy_mps", "measured_wz_radps",
    "odom_x_m", "odom_y_m", "odom_z_m", "odom_roll_rad", "odom_pitch_rad", "odom_yaw_rad",
    "non_support_contacts",
)


def _run_tracking(args: argparse.Namespace) -> Path:
    import grpc
    import numpy as np
    from brainstem_api import cms_pb2 as cms
    from brainstem_api import common_pb2 as common
    from google.protobuf.duration_pb2 import Duration
    from google.protobuf.empty_pb2 import Empty
    from sim.runtime.control.thunder.joints import DART_TO_MJ, MJ_TO_DART
    from sim.scripts.mujoco.brainstem_lateral_feedback import LateralVelocityFeedback
    from sim.scripts.mujoco.continuous_walk import _build_engine, _rpy_from_xyzw

    import mujoco

    empty = Empty()
    feedback = LateralVelocityFeedback(max_policy_vy=0.50) if args.mode == "feedback" else None
    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "tracking.csv"
    segments = ((1.0, 0.0, 0.0, 0.0), *(args.segment or DEFAULT_SEGMENTS), (2.0, 0.0, 0.0, 0.0))
    with csv_path.open("x", encoding="utf-8", newline="") as file, open_brainstem(
        args.brainstem_root, out_dir, dart=args.dart, onnxruntime_library=args.onnxruntime_library, gains=args.gains
    ) as session:
        writer = csv.writer(file)
        writer.writerow(CSV_FIELDS)
        engine = _build_engine()
        try:
            model, data = engine._model, engine._data
            actuators = np.asarray(engine._leg_actuator_ids)
            low, high = model.actuator_ctrlrange[actuators].T
            rpc = session.stub
            control_dt = engine.control_dt
            substeps = round(control_dt / engine.dt)
            steps_per_command = round(WALK_PERIOD_S / control_dt)

            def step():
                state = engine.get_robot_state()
                w, x, y, z = engine._sensor_data("lidar-orientation", "orientation")
                stamp = round(data.time * 1e9)
                rpc.Step(
                    common.SimState(
                        gyroscope=common.Vector3(
                            x=state.imu_gyro[0], y=state.imu_gyro[1], z=state.imu_gyro[2],
                        ),
                        quaternion=common.Quaternion(w=w, x=x, y=y, z=z),
                        joint_position=common.Matrix4(values=state.joint_positions[MJ_TO_DART]),
                        joint_velocity=common.Matrix4(values=state.joint_velocities[MJ_TO_DART]),
                        timestamp=Duration(seconds=stamp // 1_000_000_000, nanos=stamp % 1_000_000_000),
                    ),
                    timeout=2,
                )
                history = rpc.Tick(empty, timeout=2)
                actions = np.array([history.next_action.values, history.kp.values, history.kd.values])
                if actions.shape != (3, 16) or not np.isfinite(actions).all():
                    raise RuntimeError("Brainstem returned invalid simulation actions or gains")
                targets, kp, kd = actions[:, DART_TO_MJ]
                # Brainstem owns joint targets and gains. Apply the returned PD at every physics step.
                for _ in range(substeps):
                    q, dq = engine._get_joint_state()
                    torque = np.where(kp > 0, kp * (targets - q) - kd * dq, kd * (targets - dq))
                    data.ctrl[actuators] = np.clip(torque, low, high)
                    mujoco.mj_step(model, data)
                return history.command.walk

            rpc.StandUp(empty, timeout=2)
            for _ in range(round(5.0 / control_dt)):
                step()
                if rpc.GetCmsState(empty, timeout=2).kind == cms.CMS_STATE_KIND_STANDING:
                    break
            else:
                raise RuntimeError("Brainstem simulation did not reach Standing")

            lease = rpc.AcquireControl(cms.AcquireControlRequest(client_id="lingtu-mujoco-tracking"), timeout=2)
            if not lease.accepted:
                raise RuntimeError(f"Brainstem control lease rejected: {cms.CommandRejectReason.Name(lease.reason)}")
            lease_request = cms.ControlLeaseRequest(token=lease.token)
            stop_renewal = threading.Event()
            renewal_error = None

            def renew():
                nonlocal renewal_error
                # The sim RPC or host scheduler can delay the next 10 Hz WalkChecked.
                while not stop_renewal.wait(0.055):
                    try:
                        renewed = rpc.RenewControlLease(lease_request, timeout=0.2)
                        if not renewed.accepted:
                            raise RuntimeError(cms.CommandRejectReason.Name(renewed.reason))
                    except (grpc.RpcError, RuntimeError) as exc:
                        renewal_error = exc
                        return

            renewal = threading.Thread(target=renew, name="brainstem-lease", daemon=True)
            renewal.start()
            try:
                seq = 0
                measured_vy = 0.0
                previous_yaw = _rpy_from_xyzw(engine.get_robot_state().orientation)[2]
                started_at = data.time
                for index, (seconds, vx, vy, wz) in enumerate(segments):
                    for tick in range(round(seconds / control_dt)):
                        deadline = time.monotonic() + control_dt
                        if renewal_error is not None:
                            raise RuntimeError("Brainstem simulation lease renewal failed") from renewal_error
                        if tick % steps_per_command == 0:
                            sent_vy = vy if feedback is None else feedback.update(vy, measured_vy, WALK_PERIOD_S)
                            seq += 1
                            ack = rpc.WalkChecked(
                                cms.WalkRequest(
                                    token=lease.token, sequence=seq, direction=common.Vector3(x=vx, y=sent_vy, z=wz)
                                ),
                                timeout=2,
                            )
                            if not ack.accepted or ack.sequence != seq:
                                raise RuntimeError(
                                    f"Brainstem rejected WalkChecked {seq}: {cms.CommandRejectReason.Name(ack.reason)}"
                                )
                        policy = step()
                        state = engine.get_robot_state()
                        rotation = engine._quat_wxyz_to_mat(np.roll(state.orientation, 1))
                        measured_vx, measured_vy, _ = rotation.T @ state.linear_velocity
                        roll, pitch, yaw = _rpy_from_xyzw(state.orientation)
                        measured_wz = math.remainder(yaw - previous_yaw, math.tau) / control_dt
                        previous_yaw = yaw
                        non_support_count = 0
                        for contact in data.contact[:data.ncon]:
                            a, b = (model.geom(int(geom)).name for geom in contact.geom)
                            if not ((a == "floor" and b.endswith(("_wheel", "_foot"))) or
                                    (b == "floor" and a.endswith(("_wheel", "_foot")))):
                                non_support_count += 1
                        writer.writerow((
                            data.time - started_at, index, seq, args.gains, args.mode, session.profile,
                            vx, vy, wz, vx, sent_vy, wz,
                            policy.x, policy.y, policy.z, measured_vx, measured_vy, measured_wz,
                            *state.position, roll, pitch, yaw, non_support_count,
                        ))
                        time.sleep(max(0.0, deadline - time.monotonic()))
            finally:
                stop_renewal.set()
                renewal.join()
                released = rpc.ReleaseControl(lease_request, timeout=2)
            if renewal_error is not None:
                raise RuntimeError("Brainstem simulation lease renewal failed") from renewal_error
            if released.grpc_lease_active:
                raise RuntimeError("Brainstem simulation did not release the control lease")
        finally:
            engine.close()
    return csv_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--brainstem-root", required=True, type=Path, help="Brainstem checkout prepared by dart pub get")
    parser.add_argument("--dart", default="dart", help="Dart executable")
    parser.add_argument("--onnxruntime-library", type=Path, help="ONNX Runtime shared library for Brainstem")
    parser.add_argument("--out-dir", required=True, type=Path, help="Output directory for tracking.csv and Brainstem log")
    parser.add_argument("--gains", choices=("deployed", "reference"), default="deployed")
    parser.add_argument("--mode", choices=("feedback", "direct"), default="feedback")
    parser.add_argument(
        "--segment", type=float, nargs=4, action="append", metavar=("SECONDS", "VX", "VY", "WZ"),
        help="Repeat to replace the default sequence. Use 0.1 s increments, m/s and rad/s. Zero warmup/release added.",
    )
    args = parser.parse_args(argv)
    for seconds, *target in args.segment or DEFAULT_SEGMENTS:
        ticks = seconds / WALK_PERIOD_S
        if (not all(map(math.isfinite, (ticks, *target))) or ticks < 1.0 or
                not math.isclose(ticks, round(ticks), rel_tol=0.0, abs_tol=1e-8)):
            parser.error("Each segment requires finite velocity components and a positive 0.1 s multiple.")
    print(_run_tracking(args))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
