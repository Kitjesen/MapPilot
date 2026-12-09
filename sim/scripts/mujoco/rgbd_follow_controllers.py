"""Legacy Python and Rust TriLock follow controllers for MuJoCo RGB-D workers."""

from __future__ import annotations

import json
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np

from decision.modules.visual_servo import VisualServoModule
from kernels.perception.vision_core.loader import load_vision_core
from message.generated.enums import NavigationGoalState
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalStatus
from runtime.msgs.semantic import Detection3D, SemanticObservation
from runtime.msgs.sensor import Image


def run_nav_command(binary, domain_id, arguments, log=None):
    started = time.monotonic()
    proc = subprocess.run(
        [binary, *arguments, "--domain-id", str(domain_id), "--timeout-ms", "2000"],
        capture_output=True,
        text=True,
        timeout=7,
    )
    result = {
        "command": arguments,
        "ok": proc.returncode == 0,
        "stdout": proc.stdout,
        "stderr": proc.stderr,
        "latency_s": time.monotonic() - started,
    }
    if log is not None:
        log.write(json.dumps({"event": "command", **result}) + "\n")
        log.flush()
    return result


def _resolve_runtime_identity(mapless: bool) -> tuple[str, str, int, str]:
    product_session_id = (
        os.environ.get("LINGTU_PRODUCT_SESSION_ID", "").strip()
        or ("mujoco-follow-session" if mapless else "")
    )
    if mapless:
        return product_session_id, "", 0, "map"
    map_id = os.environ.get("LINGTU_MAP_ID", "").strip()
    content_epoch = int(os.environ.get("LINGTU_MAP_CONTENT_EPOCH", "0") or 0)
    if not product_session_id or not map_id or content_epoch <= 0:
        raise RuntimeError("rgbd_follow_requires_product_map_identity")
    return product_session_id, map_id, content_epoch, "map"


def _select_confirm_target(selection: dict) -> tuple[str, int] | None:
    candidates = selection.get("candidates") or []
    review_state = selection.get("review_state")
    if review_state == "ready":
        selectable = [c for c in candidates if c.get("kind") == "person"]
    elif review_state == "unavailable":
        selectable = [c for c in candidates if c.get("kind") != "non_person"]
    else:
        return None
    if not selectable:
        return None
    return str(selectable[0]["target_id"]), int(selection["observation_sequence"])


class FollowController:
    def __init__(
        self,
        binary,
        domain_id,
        log,
        follow_distance=1.8,
        goal_deadband_m=0.25,
        *,
        mapless=False,
        auto_switch_mode=False,
        continue_motion=True,
        lost_search_enabled=True,
    ):
        self.binary, self.domain_id, self.log = binary, domain_id, log
        self.mapless = bool(mapless)
        self.auto_switch_mode = bool(auto_switch_mode)
        self.continue_motion = bool(continue_motion)
        self.lost_search_enabled = bool(lost_search_enabled)
        self.product_session_id, self.map_id, self.content_epoch, self.frame_id = (
            _resolve_runtime_identity(self.mapless)
        )
        self.observation_sequence = 0
        self.goals = 0
        self.accepted = 0
        self.cancels = 0
        self.continue_motion_goals = 0
        self.lost_search_goals = 0
        self.task = None
        self.task_request_id = None
        self.goal_status_seq = 0
        self._last_source_ts = 0.0
        self.pending = None
        self.cancel_reason = None
        self.cancel_task_ids = ()
        self.follow_task_id = ""
        self.awaiting_confirm = False
        self.auto_switched = False
        self.standby_restored = False
        self.mode_switch_latency_s = None

        self.servo = VisualServoModule(
            follow_distance=follow_distance,
            goal_deadband_m=goal_deadband_m,
            product_session_id=self.product_session_id,
            lost_search_enabled=self.lost_search_enabled,
        )
        self.servo.setup()
        self.servo.goal_pose._add_callback(self.queue_goal)
        self.servo.goal_cancel._add_callback(self.queue_cancel)
        if self.auto_switch_mode:
            receipt = self.servo.start_follow(description="person", require_confirmation=True)
            self.follow_task_id = str(receipt.get("follow_task_id") or "")
            self.awaiting_confirm = bool(receipt.get("confirmation_required"))
        else:
            self.servo.servo_target._deliver("follow:person")

    def queue_goal(self, goal):
        self.pending = goal

    def queue_cancel(self, reason):
        self.pending = None
        self.cancel_reason = getattr(reason, "reason", str(reason))
        self.cancel_task_ids = tuple(getattr(reason, "task_ids", ()) or ())

    def command(self, arguments):
        return run_nav_command(self.binary, self.domain_id, arguments, self.log)

    def _maybe_confirm_and_switch(self):
        if not self.awaiting_confirm or not self.follow_task_id:
            return
        sel = self.servo.get_follow_selection(self.follow_task_id, self.product_session_id)
        if sel.get("review_state") == "reviewing":
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and sel.get("review_state") == "reviewing":
                time.sleep(0.02)
                sel = self.servo.get_follow_selection(self.follow_task_id, self.product_session_id)
        picked = _select_confirm_target(sel)
        if picked is None:
            return
        target_id, obs_seq = picked
        if not self.auto_switched:
            t0 = time.monotonic()
            mode_res = self.command(["mode", "autonomy"])
            if mode_res["ok"]:
                self.auto_switched = True
            resume_res = self.command(["resume", "follow_auto_switch"]) if mode_res["ok"] else {"ok": False}
            if not (mode_res["ok"] and resume_res["ok"]):
                return
            self.mode_switch_latency_s = time.monotonic() - t0
        confirm = self.servo.confirm_follow_target(
            self.follow_task_id,
            self.product_session_id,
            target_id,
            obs_seq,
        )
        self.log.write(json.dumps({"event": "follow_confirm", **confirm}) + "\n")
        self.log.flush()
        if confirm.get("accepted"):
            self.awaiting_confirm = False

    def _deliver_terminal_cancel(self, task_id, request_id, reason):
        self.goal_status_seq += 1
        self.servo.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="mujoco_follow",
                sequence=self.goal_status_seq,
                task_id=task_id,
                request_id=request_id or f"req-{task_id}",
                state=int(NavigationGoalState.CANCELLED),
                goal_epoch=1,
                reason=reason,
            )
        )

    def dispatch(self):
        if self.cancel_reason is not None:
            cancelled_task = self.task
            cancelled_req = self.task_request_id or (f"req-{cancelled_task}" if cancelled_task else "")
            cancelled_ids = list(self.cancel_task_ids)
            if cancelled_task and cancelled_task not in cancelled_ids:
                cancelled_ids.append(cancelled_task)
            reason = self.cancel_reason
            self.cancel_reason = None
            self.cancel_task_ids = ()
            if cancelled_task:
                res = self.command(["cancel", cancelled_task, reason])
                self.cancels += 1
                self.servo.goal_status._deliver(
                    {
                        "action": "visual_servo_stop",
                        "task_id": cancelled_task,
                        "accepted": res["ok"],
                        "reason": reason,
                    }
                )
                if res["ok"]:
                    if self.task == cancelled_task:
                        self.task = None
                        self.task_request_id = None
                    for tid in cancelled_ids:
                        req_id = cancelled_req if tid == cancelled_task else f"req-{tid}"
                        self._deliver_terminal_cancel(tid, req_id, reason)
            elif cancelled_ids:
                for tid in cancelled_ids:
                    self._deliver_terminal_cancel(tid, f"req-{tid}", reason)
        if self.pending is None:
            return
        goal, self.pending = self.pending, None
        self.goals += 1
        pose = goal.goal.pose
        task = goal.task_id
        prev_task = self.task
        prev_req = self.task_request_id
        is_search = bool(self.servo.get_servo_status().get("search_active", False))
        use_continue = self.continue_motion and (self.task is not None) and (not is_search)
        cmd = [
            "goal",
            str(pose.position.x),
            str(pose.position.y),
            str(pose.position.z),
            str(pose.yaw),
            "--task-id",
            task,
        ]
        if use_continue:
            cmd.append("--continue-motion")
        result = self.command(cmd)
        if result["ok"]:
            if prev_task and prev_task != task:
                self._deliver_terminal_cancel(prev_task, prev_req, "superseded_by_new_goal")
            self.task = task
            self.task_request_id = goal.request_id
            self.accepted += 1
            if use_continue:
                self.continue_motion_goals += 1
            if is_search:
                self.lost_search_goals += 1
        self.servo.goal_status._deliver(
            {
                "action": "visual_servo",
                "task_id": task,
                "request_id": goal.request_id,
                "accepted": result["ok"],
                "state": "accepted" if result["ok"] else "rejected",
                "reason": result["stderr"],
            }
        )

    def update(self, row, color, detections, map_from_camera, bgr=None):
        del bgr
        self.observation_sequence += 1
        # MuJoCo steps slower than 1.0x wall time on CPU; stamp live rendered snapshots on the
        # host wall clock so VisualServo's staleness gate tracks actual perception freshness.
        now_ts = time.time()
        source_ts = max(now_ts, self._last_source_ts + 1e-4)
        self._last_source_ts = source_ts
        image = Image(
            data=color.data,
            format=color.format,
            frame_id=color.frame_id,
            ts=source_ts,
            source_generation=1,
            source_sequence=self.observation_sequence,
        )
        runtime_detections = tuple(
            Detection3D(
                id=str(getattr(item, "track_id", None) or f"person_{index}"),
                label="person",
                confidence=item.score,
                position=Vector3(*map(float, item.position)),
                bbox_2d=item.bbox_2d.tolist(),
                ts=source_ts,
            )
            for index, item in enumerate(detections)
        )
        self.servo.observation._deliver(
            SemanticObservation(
                product_session_id=self.product_session_id,
                sequence=self.observation_sequence,
                source_ts=source_ts,
                completed_ts=time.time(),
                source_generation=1,
                map_id=self.map_id,
                content_epoch=self.content_epoch,
                status="positive" if runtime_detections else "negative",
                image=image,
                robot_pose=PoseStamped(
                    pose=Pose(
                        position=Vector3(row["x"], row["y"], row["z"]),
                        orientation=Quaternion.from_yaw(row["yaw"]),
                    ),
                    frame_id=self.frame_id,
                    ts=source_ts,
                ),
                map_from_camera=np.asarray(map_from_camera, dtype=np.float64).copy(),
                detections=runtime_detections,
            )
        )
        self._maybe_confirm_and_switch()
        self.dispatch()

    def close(self):
        self.servo.stop()
        self.dispatch()
        if self.auto_switched:
            res = self.command(["mode", "teleop_avoid"])
            self.standby_restored = bool(res["ok"])

    def extra_report_fields(self):
        return {"engine": "legacy"}


class TrilockFollowController:
    """Rust TriLock (`OcSortByteTracker` + `TriLockFollowEngine`) driving MuJoCo nav commands."""

    def __init__(
        self,
        binary,
        domain_id,
        log,
        follow_distance=1.8,
        goal_deadband_m=0.25,
        *,
        mapless=False,
        auto_switch_mode=False,
        continue_motion=True,
        lost_search_enabled=True,
        dino_encoder=None,
        dino_refresh_interval_s=0.5,
    ):
        vc = load_vision_core()
        if vc is None:
            raise RuntimeError("trilock engine requires built lingtu_vision_core extension")
        self.binary, self.domain_id, self.log = binary, domain_id, log
        self.mapless = bool(mapless)
        self.auto_switch_mode = bool(auto_switch_mode)
        self.continue_motion = bool(continue_motion)
        self.lost_search_enabled = bool(lost_search_enabled)
        self.product_session_id, self.map_id, self.content_epoch, self.frame_id = (
            _resolve_runtime_identity(self.mapless)
        )
        self.observation_sequence = 0
        self.goals = 0
        self.accepted = 0
        self.cancels = 0
        self.continue_motion_goals = 0
        self.lost_search_goals = 0
        self.task = None
        self.task_request_id = None
        self._last_source_ts = 0.0
        self._prev_yaw = None
        self.pending_goal = None
        self.cancel_reason = None
        self.cancel_task_ids = ()
        self.follow_task_id = ""
        self.awaiting_confirm = False
        self.auto_switched = False
        self.standby_restored = False
        self.mode_switch_latency_s = None
        self._cmd_thread = None
        self._cmd_done = None
        self._dino_thread = None
        self._dino_done = None
        self._sim_clock = None
        self.dino_encoder = dino_encoder
        self.dino_refresh_interval_s = max(0.0, float(dino_refresh_interval_s))
        self.dino_features_extracted = 0
        self._dino_track_cache = {}
        self._last_standoff_state = None
        self._max_breadcrumb_len = 0
        self._last_identity_zone = None
        self._standoff_states_seen = []
        self._identity_zones_seen = []

        self.tracker = vc.OcSortByteTracker(10, 0.45, 0.10, 0.50, 300, 0.80, 0.50)
        self.engine = vc.TriLockFollowEngine(
            self.product_session_id,
            follow_distance=follow_distance,
            goal_deadband_m=goal_deadband_m,
            lost_timeout_s=5.0,
            lost_search_enabled=self.lost_search_enabled,
        )
        self.engine.set_capabilities(True, False, self.dino_encoder is not None, False)
        rcpt_s, acts_s = self.engine.start_follow(
            "person",
            "",
            "",
            "mujoco_rgbd",
            self.auto_switch_mode,
            0.0,
            0.0,
        )
        receipt = json.loads(rcpt_s)
        self.follow_task_id = str(receipt.get("follow_task_id") or "")
        self.awaiting_confirm = bool(receipt.get("confirmation_required"))
        self._handle_actions(json.loads(acts_s))

    def command(self, arguments):
        return run_nav_command(self.binary, self.domain_id, arguments, self.log)

    def _advance_clock(self, row):
        raw_sim = row.get("sim_time_s")
        raw_t = row.get("t")
        if raw_sim is not None and raw_t is not None:
            sim_mono = float(raw_sim)
            sim_wall = float(raw_t)
            if math.isfinite(sim_mono) and math.isfinite(sim_wall):
                if self._sim_clock is not None:
                    prev_wall, prev_mono = self._sim_clock
                    sim_wall = max(sim_wall, prev_wall + 1e-4)
                    sim_mono = max(sim_mono, prev_mono + 1e-4)
                else:
                    sim_wall = max(sim_wall, self._last_source_ts + 1e-4)
                    sim_mono = max(sim_mono, 1e-4)
                self._sim_clock = (sim_wall, sim_mono)
                return sim_wall, sim_mono
        return max(time.time(), self._last_source_ts + 1e-4), time.monotonic()

    def _current_clock(self):
        if self._sim_clock is not None:
            return self._sim_clock
        return time.time(), time.monotonic()

    def _reject_undispatched_goal(self, goal, reason):
        now_wall, now_mono = self._current_clock()
        self.engine.on_goal_admission(
            "visual_servo",
            str(goal["task_id"]),
            str(goal.get("request_id") or ""),
            False,
            "rejected",
            reason,
            now_wall,
            now_mono,
        )

    def _handle_actions(self, actions):
        for act in actions:
            kind = act.get("type")
            if kind == "cancel_goals":
                if self.pending_goal is not None:
                    old = self.pending_goal
                    self.pending_goal = None
                    self._reject_undispatched_goal(old, "superseded_before_dispatch")
                self.cancel_reason = str(act.get("reason") or "")
                self.cancel_task_ids = tuple(act.get("task_ids") or ())
            elif kind == "publish_goal":
                if self.pending_goal is not None:
                    old = self.pending_goal
                    self._reject_undispatched_goal(old, "superseded_before_dispatch")
                self.pending_goal = act

    def queue_cancel(self, reason):
        if self.pending_goal is not None:
            old = self.pending_goal
            self.pending_goal = None
            self._reject_undispatched_goal(old, "superseded_before_dispatch")
        self.cancel_reason = str(reason)
        if self.task:
            self.cancel_task_ids = (self.task,)

    def _apply_command_result(self, payload):
        kind = payload["kind"]
        now_wall, now_mono = self._current_clock()
        if kind == "autonomy_switch":
            mode_res = payload["mode_res"]
            resume_res = payload["resume_res"]
            for res in (mode_res, resume_res):
                if res is not None:
                    self.log.write(json.dumps({"event": "command", **res}) + "\n")
            self.log.flush()
            if mode_res["ok"]:
                self.auto_switched = True
            if not (mode_res["ok"] and resume_res is not None and resume_res["ok"]):
                return
            self.mode_switch_latency_s = payload["elapsed_s"]
            if (
                payload.get("confirm_inline", False)
                and self.mode_switch_latency_s < 1.0
                and self.awaiting_confirm
                and self.follow_task_id
            ):
                self._finish_confirm_target(payload["target_id"], payload["obs_seq"])
            return

        result = payload["result"]
        self.log.write(json.dumps({"event": "command", **result}) + "\n")
        self.log.flush()
        if kind == "cancel":
            cancelled_task = payload["cancelled_task"]
            cancelled_req = payload["cancelled_req"]
            cancelled_ids = payload["cancelled_ids"]
            reason = payload["reason"]
            self.cancels += 1
            self.engine.on_goal_admission(
                "visual_servo_stop",
                cancelled_task,
                cancelled_req,
                bool(result["ok"]),
                "cancel_requested" if result["ok"] else "unknown",
                reason,
                now_wall,
                now_mono,
            )
            if result["ok"]:
                if self.task == cancelled_task:
                    self.task = None
                    self.task_request_id = None
                for tid in cancelled_ids:
                    req_id = cancelled_req if tid == cancelled_task else f"req-{tid}"
                    self.engine.on_navigation_goal_status(
                        tid, req_id, "CANCELLED", reason, True, now_wall, now_wall, now_mono
                    )
        elif kind == "goal":
            task = payload["task"]
            req_id = payload["req_id"]
            prev_task = payload["prev_task"]
            prev_req = payload["prev_req"]
            use_continue = payload["use_continue"]
            is_search = payload["is_search"]
            if result["ok"]:
                if prev_task and prev_task != task:
                    self.engine.on_navigation_goal_status(
                        prev_task,
                        prev_req or f"req-{prev_task}",
                        "CANCELLED",
                        "superseded_by_new_goal",
                        True,
                        now_wall,
                        now_wall,
                        now_mono,
                    )
                self.task = task
                self.task_request_id = req_id
                self.accepted += 1
                if use_continue:
                    self.continue_motion_goals += 1
                if is_search:
                    self.lost_search_goals += 1
            self.engine.on_goal_admission(
                "visual_servo",
                task,
                req_id,
                bool(result["ok"]),
                "accepted" if result["ok"] else "rejected",
                result["stderr"],
                now_wall,
                now_mono,
            )

    def _drain_completed_command(self):
        if self._cmd_thread is None or self._cmd_thread.is_alive():
            return
        self._cmd_thread.join(timeout=0.1)
        self._cmd_thread = None
        done, self._cmd_done = self._cmd_done, None
        if done is not None:
            self._apply_command_result(done)

    def _launch_command(self, cmd, payload, sync):
        if sync:
            payload["result"] = self.command(cmd)
            self._apply_command_result(payload)
            return
        self._cmd_done = None

        def _worker():
            try:
                res = run_nav_command(self.binary, self.domain_id, cmd, None)
            except Exception as exc:  # pragma: no cover - defensive subprocess guard
                res = {
                    "command": cmd,
                    "ok": False,
                    "stdout": "",
                    "stderr": str(exc),
                    "latency_s": 0.0,
                }
            payload["result"] = res
            self._cmd_done = payload

        self._cmd_thread = threading.Thread(target=_worker, daemon=True)
        self._cmd_thread.start()

    def _finish_confirm_target(self, target_id, obs_seq):
        now_wall, now_mono = self._current_clock()
        conf_s, acts_s = self.engine.confirm_follow_target(
            self.follow_task_id,
            self.product_session_id,
            target_id,
            obs_seq,
            "",
            now_wall,
            now_mono,
        )
        confirm = json.loads(conf_s)
        self.log.write(json.dumps({"event": "follow_confirm", **confirm}) + "\n")
        self.log.flush()
        self._handle_actions(json.loads(acts_s))
        if confirm.get("accepted"):
            self.awaiting_confirm = False

    def _run_autonomy_switch_cmds(self, sync):
        t0 = time.monotonic()
        runner = (
            self.command
            if sync or "command" in self.__dict__
            else (lambda args: run_nav_command(self.binary, self.domain_id, args, None))
        )
        try:
            mode_res = runner(["mode", "autonomy"])
        except Exception as exc:  # pragma: no cover - defensive subprocess guard
            mode_res = {
                "command": ["mode", "autonomy"],
                "ok": False,
                "stdout": "",
                "stderr": str(exc),
                "latency_s": 0.0,
            }
        resume_res = None
        if mode_res["ok"]:
            try:
                resume_res = runner(["resume", "follow_auto_switch"])
            except Exception as exc:  # pragma: no cover - defensive subprocess guard
                resume_res = {
                    "command": ["resume", "follow_auto_switch"],
                    "ok": False,
                    "stdout": "",
                    "stderr": str(exc),
                    "latency_s": 0.0,
                }
        return {
            "kind": "autonomy_switch",
            "mode_res": mode_res,
            "resume_res": resume_res,
            "elapsed_s": time.monotonic() - t0,
        }

    def _launch_autonomy_switch(self, target_id, obs_seq, sync):
        if sync:
            payload = self._run_autonomy_switch_cmds(sync=True)
            payload["target_id"] = target_id
            payload["obs_seq"] = obs_seq
            payload["confirm_inline"] = True
            self._apply_command_result(payload)
            return
        self._cmd_done = None

        def _worker():
            payload = self._run_autonomy_switch_cmds(sync=False)
            payload["target_id"] = target_id
            payload["obs_seq"] = obs_seq
            payload["confirm_inline"] = False
            self._cmd_done = payload

        self._cmd_thread = threading.Thread(target=_worker, daemon=True)
        self._cmd_thread.start()

    def _maybe_confirm_and_switch(self, now_wall, now_mono, sync=True):
        self._drain_completed_command()
        if not self.awaiting_confirm or not self.follow_task_id:
            return
        if self._cmd_thread is not None and self._cmd_thread.is_alive():
            if not sync:
                return
            self._cmd_thread.join(timeout=8.0)
            self._drain_completed_command()
            if not self.awaiting_confirm or not self.follow_task_id:
                return
        sel_s, _ = self.engine.get_follow_selection(
            self.follow_task_id, self.product_session_id, self.auto_switched, now_wall, now_mono
        )
        picked = _select_confirm_target(json.loads(sel_s))
        if picked is None:
            return
        target_id, obs_seq = picked
        if not self.auto_switched:
            self._launch_autonomy_switch(target_id, obs_seq, sync)
            return
        self._finish_confirm_target(target_id, obs_seq)

    def dispatch(self, sync=False):
        self._drain_completed_command()
        if self._cmd_thread is not None and self._cmd_thread.is_alive():
            if not sync:
                return
            self._cmd_thread.join(timeout=8.0)
            self._drain_completed_command()

        now_wall, now_mono = self._current_clock()
        if self.cancel_reason is not None:
            cancelled_task = self.task
            cancelled_req = self.task_request_id or (f"req-{cancelled_task}" if cancelled_task else "")
            cancelled_ids = list(self.cancel_task_ids)
            if cancelled_task and cancelled_task not in cancelled_ids:
                cancelled_ids.append(cancelled_task)
            reason = self.cancel_reason
            self.cancel_reason = None
            self.cancel_task_ids = ()
            if cancelled_task:
                self._launch_command(
                    ["cancel", cancelled_task, reason],
                    {
                        "kind": "cancel",
                        "cancelled_task": cancelled_task,
                        "cancelled_req": cancelled_req,
                        "cancelled_ids": cancelled_ids,
                        "reason": reason,
                    },
                    sync,
                )
                return
            if cancelled_ids:
                for tid in cancelled_ids:
                    self.engine.on_navigation_goal_status(
                        tid, f"req-{tid}", "CANCELLED", reason, True, now_wall, now_wall, now_mono
                    )
        if self.pending_goal is None:
            return
        goal, self.pending_goal = self.pending_goal, None
        self.goals += 1
        task = str(goal["task_id"])
        req_id = str(goal.get("request_id") or "")
        prev_task = self.task
        prev_req = self.task_request_id
        status = json.loads(self.engine.get_servo_status(now_wall, now_mono))
        is_search = bool(status.get("search_active", False))
        use_continue = self.continue_motion and (self.task is not None) and (not is_search)
        cmd = [
            "goal",
            str(goal["x"]),
            str(goal["y"]),
            str(goal["z"]),
            str(goal["yaw"]),
            "--task-id",
            task,
        ]
        if use_continue:
            cmd.append("--continue-motion")
        self._launch_command(
            cmd,
            {
                "kind": "goal",
                "task": task,
                "req_id": req_id,
                "prev_task": prev_task,
                "prev_req": prev_req,
                "use_continue": use_continue,
                "is_search": is_search,
            },
            sync,
        )

    def _drain_dino_result(self):
        done = self._dino_done
        if done is None:
            return
        self._dino_done = None
        track_str, stamp, feat = done
        if feat is not None:
            self.dino_features_extracted += 1
            self._dino_track_cache[track_str] = (stamp, feat)

    def _submit_async_dino(self, track_str, bgr, bbox_xyxy, stamp):
        if self._dino_thread is not None and self._dino_thread.is_alive():
            return
        h, w = bgr.shape[:2]
        x1 = max(0, min(w - 1, int(round(float(bbox_xyxy[0])))))
        y1 = max(0, min(h - 1, int(round(float(bbox_xyxy[1])))))
        x2 = max(x1 + 1, min(w, int(round(float(bbox_xyxy[2])))))
        y2 = max(y1 + 1, min(h, int(round(float(bbox_xyxy[3])))))
        if x2 - x1 < 4 or y2 - y1 < 4:
            return
        # Copy only the tight bbox slice so background DINO never shares mutable frame memory.
        crop_copy = np.ascontiguousarray(bgr[y1:y2, x1:x2].copy(), dtype=np.uint8)
        rel_box = np.asarray([0.0, 0.0, float(x2 - x1), float(y2 - y1)], dtype=np.float32)

        def _worker():
            try:
                feat = self.dino_encoder.extract(crop_copy, rel_box)
            except Exception:
                feat = None
            self._dino_done = (track_str, stamp, feat)

        self._dino_done = None
        self._dino_thread = threading.Thread(target=_worker, daemon=True)
        self._dino_thread.start()

    def update(self, row, color, detections, map_from_camera, bgr=None, fx=None):
        del map_from_camera
        self._drain_completed_command()
        self._drain_dino_result()
        self.observation_sequence += 1
        source_ts, now_mono = self._advance_clock(row)
        self._last_source_ts = source_ts
        raw_bgr = bgr if bgr is not None else cv2.cvtColor(color.data, cv2.COLOR_RGB2BGR)
        yaw = float(row["yaw"])
        yaw_delta = None
        if self._prev_yaw is not None:
            dyaw = yaw - self._prev_yaw
            yaw_delta = math.atan2(math.sin(dyaw), math.cos(dyaw))
        self._prev_yaw = yaw

        pre_feats = None
        if len(detections) > 1 and self.dino_encoder is not None:
            pre_feats = [self.dino_encoder.extract(raw_bgr, item.bbox_2d) for item in detections]

        dets_2d = []
        for idx, item in enumerate(detections):
            d2 = {
                "bbox": [float(v) for v in item.bbox_2d.tolist()],
                "score": float(item.score),
                "label": "person",
            }
            if pre_feats is not None and pre_feats[idx] is not None:
                d2["dino_feature"] = pre_feats[idx]
            dets_2d.append(d2)
        focal_px = float(fx) if fx is not None and fx > 0.0 else float(max(250.0, raw_bgr.shape[1]))
        tracked = json.loads(
            self.tracker.update(json.dumps(dets_2d), raw_bgr, source_ts, yaw_delta, focal_px)
        )
        by_det_idx = {}
        fallback_by_pos = {}
        for pos, entry in enumerate(tracked):
            det_idx = entry.get("det_idx")
            if isinstance(det_idx, int) and 0 <= det_idx < len(detections):
                by_det_idx[det_idx] = entry
            else:
                fallback_by_pos[pos] = entry

        if len(self._dino_track_cache) > 16:
            self._dino_track_cache = {
                k: v for k, v in self._dino_track_cache.items() if (now_mono - v[0]) <= 10.0
            }

        dets_3d = []
        for idx, item in enumerate(detections):
            entry = by_det_idx.get(idx)
            if entry is None and not by_det_idx:
                entry = fallback_by_pos.get(idx)
            tid = entry.get("track_id") if entry is not None else None
            track_str = f"track_{tid}" if tid is not None else f"det_{idx}"
            feat = None
            if pre_feats is not None:
                feat = pre_feats[idx]
                if feat is not None:
                    self.dino_features_extracted += 1
                    if track_str.startswith("track_"):
                        self._dino_track_cache[track_str] = (now_mono, feat)
            elif self.dino_encoder is not None:
                stable_track = track_str.startswith("track_")
                cached = self._dino_track_cache.get(track_str)
                if not stable_track or cached is None or self.awaiting_confirm:
                    feat = self.dino_encoder.extract(raw_bgr, item.bbox_2d)
                    if feat is not None:
                        self.dino_features_extracted += 1
                        if stable_track:
                            self._dino_track_cache[track_str] = (now_mono, feat)
                else:
                    feat = cached[1]
                    if (
                        self.dino_refresh_interval_s > 0.0
                        and (now_mono - cached[0]) >= self.dino_refresh_interval_s
                    ):
                        self._submit_async_dino(track_str, raw_bgr, item.bbox_2d, now_mono)
            d3 = {
                "id": track_str,
                "label": "person",
                "confidence": float(item.score),
                "bbox_2d": [float(v) for v in item.bbox_2d.tolist()],
                "position": [float(v) for v in item.position],
                "ts": source_ts,
            }
            if feat is not None:
                d3["dino_feature"] = feat
            dets_3d.append(d3)
        acts_s = self.engine.on_observation(
            self.observation_sequence,
            source_ts,
            "positive" if dets_3d else "negative",
            self.map_id,
            self.content_epoch,
            (float(row["x"]), float(row["y"]), float(row["z"]), yaw),
            json.dumps(dets_3d),
            raw_bgr,
            source_ts,
            now_mono,
        )
        self._handle_actions(json.loads(acts_s))
        self._maybe_confirm_and_switch(source_ts, now_mono, sync=False)
        self.dispatch(sync=False)
        self._record_telemetry()

    def _record_telemetry(self):
        now_wall, now_mono = self._current_clock()
        st = json.loads(self.engine.get_servo_status(now_wall, now_mono))
        standoff = st.get("standoff_state")
        if standoff is not None:
            self._last_standoff_state = standoff
            if standoff not in self._standoff_states_seen:
                self._standoff_states_seen.append(standoff)
        crumb_len = int(st.get("breadcrumb_len") or 0)
        if crumb_len > self._max_breadcrumb_len:
            self._max_breadcrumb_len = crumb_len
        person = st.get("person") or {}
        zone = person.get("identity_zone")
        if zone is not None:
            self._last_identity_zone = zone
            if zone not in self._identity_zones_seen:
                self._identity_zones_seen.append(zone)

    def close(self):
        self.dispatch(sync=True)
        if self.follow_task_id:
            now_wall, now_mono = self._current_clock()
            _, acts_s = self.engine.stop_servo(
                self.follow_task_id, self.product_session_id, now_wall, now_mono
            )
            self._handle_actions(json.loads(acts_s))
        self.dispatch(sync=True)
        if self.auto_switched:
            res = self.command(["mode", "teleop_avoid"])
            self.standby_restored = bool(res["ok"])
        if self._dino_thread is not None and self._dino_thread.is_alive():
            self._dino_thread.join(timeout=3.0)
        self._drain_dino_result()
        if self.dino_encoder is not None and hasattr(self.dino_encoder, "close"):
            self.dino_encoder.close()

    def extra_report_fields(self):
        return {
            "engine": "trilock",
            "standoff_state": self._last_standoff_state,
            "standoff_states_seen": list(self._standoff_states_seen),
            "breadcrumb_len": self._max_breadcrumb_len,
            "identity_zone": self._last_identity_zone,
            "identity_zones_seen": list(self._identity_zones_seen),
            "dino_encoder": getattr(self.dino_encoder, "name", None),
            "dino_features_extracted": self.dino_features_extracted,
        }
