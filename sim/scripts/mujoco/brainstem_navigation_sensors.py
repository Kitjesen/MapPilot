"""Run native DDS navigation sensors with the selected Thunder Brainstem simulation profile."""

from __future__ import annotations

import json
import os
import sys
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]


def main(argv: list[str] | None = None) -> int:
    brainstem_root = Path(os.environ["LINGTU_MUJOCO_BRAINSTEM_ROOT"]).resolve()
    sys.path[:0] = [str(REPO_ROOT), str(REPO_ROOT / "src"), str(brainstem_root / "brainstem_api/python")]

    import grpc
    import numpy as np
    from brainstem_api import cms_pb2 as cms
    from brainstem_api import common_pb2 as common
    from google.protobuf.duration_pb2 import Duration
    from google.protobuf.empty_pb2 import Empty
    from sim.runtime.control.thunder.joints import DART_TO_MJ, MJ_TO_DART
    from sim.scripts.mujoco import native_dds_sensors
    from sim.scripts.mujoco.brainstem_cts_v39 import open_brainstem

    import mujoco

    parser = native_dds_sensors._build_parser()
    args = parser.parse_args(argv)
    if args.drive_mode != "policy" or args.command_source != "dds" or not args.json_out:
        parser.error("Brainstem navigation requires --drive-mode policy --command-source dds --json-out")
    profile_file = Path(os.environ["LINGTU_MUJOCO_BRAINSTEM_PROFILE"]).resolve(strict=True)
    profile = json.loads(profile_file.read_text(encoding="utf-8"))
    runtime = os.environ.get("LINGTU_MUJOCO_BRAINSTEM_ONNXRUNTIME")
    output = Path(args.json_out).resolve().parent
    output.mkdir(parents=True, exist_ok=True)
    empty = Empty()
    original_build = native_dds_sensors.build_engine

    with open_brainstem(
        brainstem_root,
        output / "brainstem-local",
        dart=os.environ.get("LINGTU_MUJOCO_BRAINSTEM_DART", "dart"),
        onnxruntime_library=Path(runtime) if runtime else None,
        profile_file=profile_file,
    ) as session, (output / "brainstem-commands.jsonl").open("w", encoding="utf-8", buffering=1) as trace:
        rpc = session.stub
        rpc_stance = np.array(rpc.GetParams(empty, timeout=2).robot.initial_joint_position.values)
        if not np.allclose(rpc_stance, profile["standingPose"], atol=1e-6, rtol=0):
            raise RuntimeError("Brainstem runtime stance differs from the selected profile")

        lease_request = None
        stop_renewal = threading.Event()
        renewal = None
        renewal_error = None
        sequence = 0
        last_walk_s = float("-inf")

        def renew():
            nonlocal renewal_error
            while not stop_renewal.wait(0.055):
                try:
                    ack = rpc.RenewControlLease(lease_request, timeout=0.5)
                    if not ack.accepted:
                        raise RuntimeError(cms.CommandRejectReason.Name(ack.reason))
                except (grpc.RpcError, RuntimeError) as exc:
                    renewal_error = exc
                    return

        def dispatch(direction):
            nonlocal lease_request, renewal, sequence, last_walk_s
            if renewal_error is not None:
                raise RuntimeError("Brainstem simulation lease renewal failed") from renewal_error
            if lease_request is None:
                if not direction.any():
                    return None
                lease = rpc.AcquireControl(cms.AcquireControlRequest(client_id="lingtu-mujoco-nav"), timeout=2)
                if not lease.accepted:
                    raise RuntimeError(f"Brainstem lease rejected: {cms.CommandRejectReason.Name(lease.reason)}")
                lease_request = cms.ControlLeaseRequest(token=lease.token)
                renewal = threading.Thread(target=renew, name="brainstem-lease", daemon=True)
                renewal.start()
            if time.monotonic() - last_walk_s < 0.040:
                return None
            sequence += 1
            # A new Brainstem lease requires an initial zero acknowledgement.
            sent = direction if sequence > 1 else np.zeros(3)
            ack = rpc.WalkChecked(
                cms.WalkRequest(
                    token=lease_request.token, sequence=sequence,
                    direction=common.Vector3(x=sent[0], y=sent[1], z=sent[2]),
                ),
                timeout=2,
            )
            if not ack.accepted or ack.sequence != sequence:
                raise RuntimeError(f"Brainstem WalkChecked {sequence} rejected: {cms.CommandRejectReason.Name(ack.reason)}")
            last_walk_s = time.monotonic()
            return sent.tolist()

        def build(**kwargs):
            engine = original_build(**kwargs)
            try:
                attach_and_stand(engine, kwargs["policy_path"])
            except Exception:
                engine.close()
                raise
            return engine

        def attach_and_stand(engine, scaffold_policy):
            if engine._leg_control_mode != "torque" or any(joint < 0 for joint in engine._leg_joint_ids):
                raise RuntimeError("Brainstem navigation needs a torque-controlled Thunder model")
            root_qpos = engine._root_qposadr
            kp = kd = None
            wheel = np.arange(3, 16, 4)
            low, high = engine.model.actuator_ctrlrange[engine._leg_actuator_ids, :].T

            def compute_torques(target):
                q, dq = engine._get_joint_state()
                torque = kp * (target - q) - kd * dq
                # Brainstem's hardware adapter commands wheel velocity even during StandUp.
                torque[wheel] = kd[wheel] * (target[wheel] - dq[wheel])
                return np.clip(torque, low, high)

            def step_policy():
                nonlocal kp, kd
                wall_time_s = time.time()
                now = float(engine.data.time)
                base_qpos = engine.data.qpos[root_qpos : root_qpos + 7].tolist()
                with engine._lock:
                    direction = engine._cmd_vel.copy()
                sent = dispatch(direction)
                gyro, gravity = engine._get_imu()
                q, dq = engine._get_joint_state()
                quaternion = engine._sensor_data("lidar-orientation", "orientation")
                w, x, y, z = quaternion / np.linalg.norm(quaternion)
                ns = round(now * 1_000_000_000)
                rpc.Step(
                    common.SimState(
                        gyroscope=common.Vector3(x=gyro[0], y=gyro[1], z=gyro[2]),
                        quaternion=common.Quaternion(w=w, x=x, y=y, z=z),
                        joint_position=common.Matrix4(values=q[MJ_TO_DART]),
                        joint_velocity=common.Matrix4(values=dq[MJ_TO_DART]),
                        timestamp=Duration(seconds=ns // 1_000_000_000, nanos=ns % 1_000_000_000),
                    ),
                    timeout=2,
                )
                sample = rpc.Tick(empty, timeout=2)
                observed = sample.projected_gravity
                gravity_error = float(np.linalg.norm(gravity - [observed.x, observed.y, observed.z]))
                if gravity_error > 0.02:
                    raise RuntimeError(f"Brainstem gravity frame mismatch: {gravity_error:.5f}")
                actions = np.array([sample.next_action.values, sample.kp.values, sample.kd.values])
                if actions.shape != (3, 16) or not np.isfinite(actions).all():
                    raise RuntimeError("Brainstem returned invalid simulation actions or gains")
                targets, kp, kd = actions[:, DART_TO_MJ]
                engine._write_leg_ctrl(targets)
                walk = sample.command.walk
                trace.write(json.dumps({
                    "sim_time_s": now, "wall_time_s": wall_time_s,
                    "sequence": sequence, "native_command": direction.tolist(),
                    "walk_checked": sent, "brainstem_command": [walk.x, walk.y, walk.z],
                    "command_mode": sample.command.WhichOneof("data"),
                    "target_dart": actions[0].tolist(), "kp_dart": actions[1].tolist(), "kd_dart": actions[2].tolist(),
                    "base_qpos_wxyz": base_qpos,
                    "gravity_frame_error": gravity_error,
                }) + "\n")

            scaffold_q, _ = engine._get_joint_state()
            joint_qpos = engine.model.jnt_qposadr[np.asarray(engine._leg_joint_ids)]
            # The stock reset integrates a short settle before this backend is attached.
            engine.data.qpos[root_qpos : root_qpos + 3] = engine._robot_cfg.init_position
            engine.data.qpos[root_qpos + 3 : root_qpos + 7] = engine._robot_cfg.init_orientation_wxyz
            engine.data.qpos[joint_qpos] = rpc_stance[DART_TO_MJ]
            engine.data.qvel[:] = 0.0
            mujoco.mj_forward(engine.model, engine.data)
            initial_base = engine.data.qpos[root_qpos : root_qpos + 7].tolist()
            initial_q, _ = engine._get_joint_state()
            initial_q_dart = initial_q[MJ_TO_DART]
            if not np.allclose(initial_q_dart, rpc_stance, atol=1e-6, rtol=0):
                raise RuntimeError("MuJoCo initial joints differ from the selected Brainstem stance")
            engine._compute_leg_torques = compute_torques
            engine._step_policy = step_policy
            rpc.StandUp(empty, timeout=2)
            for _ in range(round(5.0 / engine.control_dt)):
                engine.step()
                if rpc.GetCmsState(empty, timeout=2).kind == cms.CMS_STATE_KIND_STANDING:
                    break
            else:
                raise RuntimeError("Brainstem simulation did not reach Standing")
            stance_q, _ = engine._get_joint_state()
            evidence = {
                "backend": "brainstem_simulation",
                "profile": session.profile,
                "source_profile": str(profile_file),
                "onnx_model": str((profile_file.parent / profile["modelPath"]).resolve(strict=True)),
                "observation_layout": profile["observationLayout"],
                "brainstem_nominal_stance_dart": rpc_stance.tolist(),
                "scaffold_initial_joints_dart": scaffold_q[MJ_TO_DART].tolist(),
                "initial_joints_dart": initial_q_dart.tolist(),
                "initial_base_qpos_wxyz": initial_base,
                "after_standup_joints_dart": stance_q[MJ_TO_DART].tolist(),
                "after_standup_base_qpos_wxyz": engine.data.qpos[root_qpos : root_qpos + 7].tolist(),
                "standup_sim_time_s": float(engine.sim_time),
                "scaffold_policy": str(scaffold_policy),
            }
            (output / "brainstem-run.json").write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")

        native_dds_sensors.build_engine = build
        try:
            return native_dds_sensors.main(argv)
        finally:
            native_dds_sensors.build_engine = original_build
            stop_renewal.set()
            if renewal is not None:
                renewal.join()
                rpc.ReleaseControl(lease_request, timeout=2)


if __name__ == "__main__":
    raise SystemExit(main())
