"""Two-timescale asynchronous LingTu NavPilot runtime loop."""

from __future__ import annotations

import asyncio
import inspect
import json
import logging
import time
import uuid
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, field
from typing import Any

from decision.pilot.context_manager import AsyncContextManager, HistoryStep
from decision.pilot.observation import ObservationTicket
from decision.pilot.raycaster import LidarPixelRaycaster
from decision.pilot.tools import PILOT_TOOLS, PilotActionPorts, PilotToolExecutor, ToolExecOutcome

logger = logging.getLogger(__name__)

CaptureTicketFn = Callable[[], ObservationTicket | None | Awaitable[ObservationTicket | None]]
VlmTurnFn = Callable[[list[dict[str, Any]], list[dict[str, Any]]], Awaitable[dict[str, Any]]]
StepEventFn = Callable[["PilotStepEvent"], None]


def make_llm_client_vlm_fn(
    client: Any,
    *,
    thinking_mode: str = "disabled",
    reasoning_effort: str = "",
    step_timeout_s: float = 20.0,
) -> VlmTurnFn:
    """Adapt ``LLMModule`` or any ``LLMClientBase`` into a ``VlmTurnFn`` with timeout & 1 retry."""

    async def _invoke(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        fn = client.chat_with_tools
        sig = inspect.signature(fn)
        kw: dict[str, Any] = {}
        if "thinking_mode" in sig.parameters:
            kw["thinking_mode"] = thinking_mode
        if "reasoning_effort" in sig.parameters and reasoning_effort:
            kw["reasoning_effort"] = reasoning_effort
        if "timeout_sec" in sig.parameters:
            kw["timeout_sec"] = step_timeout_s
        return await asyncio.wait_for(fn(messages, tools, **kw), timeout=step_timeout_s + 1.0)

    async def _call(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        try:
            return await _invoke(messages, tools)
        except asyncio.CancelledError:
            raise
        except Exception as first_exc:
            logger.warning("NavPilot VLM turn failed (%s); retrying once with front-view fallback", first_exc)
            # On retry, trim current user turn to at most 1 image to survive weak-network timeouts.
            slim = list(messages)
            if slim and slim[-1].get("role") == "user" and isinstance(slim[-1].get("content"), list):
                kept: list[dict[str, Any]] = []
                img_seen = 0
                for part in slim[-1]["content"]:
                    if part.get("type") == "image_url":
                        if img_seen >= 1:
                            continue
                        img_seen += 1
                    kept.append(part)
                slim[-1] = {"role": "user", "content": kept}
            return await _invoke(slim, tools)

    return _call


@dataclass(frozen=True)
class PilotStepEvent:
    """Telemetry snapshot emitted after each NavPilot reasoning/action cycle."""

    run_id: str
    step_idx: int
    obs_id: str
    tool_name: str
    ok: bool
    reasoning_latency_s: float
    pixel_goal: dict[str, Any] | None = None
    goal_xyz: tuple[float, float, float] | None = None
    route_image_data_url: str | None = None
    compaction_count: int = 0
    compaction_in_flight: bool = False
    posture: str = ""
    motion_phase: str = ""
    brake_locked: bool = False
    summary: str = ""
    ts: float = field(default_factory=time.time)

    def as_dict(self) -> dict[str, Any]:
        return {
            "run_id": self.run_id,
            "step_idx": self.step_idx,
            "obs_id": self.obs_id,
            "tool_name": self.tool_name,
            "ok": self.ok,
            "reasoning_latency_s": round(self.reasoning_latency_s, 3),
            "pixel_goal": self.pixel_goal,
            "goal_xyz": list(self.goal_xyz) if self.goal_xyz is not None else None,
            "has_route_image": self.route_image_data_url is not None,
            "compaction_count": self.compaction_count,
            "compaction_in_flight": self.compaction_in_flight,
            "posture": self.posture or None,
            "motion_phase": self.motion_phase or None,
            "brake_locked": self.brake_locked,
            "summary": self.summary,
            "ts": self.ts,
        }


OpenXNavStepEvent = PilotStepEvent


@dataclass
class PilotResult:
    """Final outcome of one NavPilot navigation run."""

    run_id: str
    success: bool
    summary: str
    steps_executed: int
    total_duration_s: float
    total_wait_s: float
    compaction_count: int
    cancelled: bool = False
    events: list[PilotStepEvent] = field(default_factory=list)


OpenXNavResult = PilotResult


class NavPilot:
    """Asynchronous slow-system visual navigation coordinator over LingTu's native fast loop."""

    def __init__(
        self,
        *,
        capture_ticket: CaptureTicketFn,
        vlm_turn: VlmTurnFn,
        raycaster: LidarPixelRaycaster,
        ports: PilotActionPorts,
        on_step: StepEventFn | None = None,
        max_steps: int = 120,
        min_cycle_interval_s: float = 0.2,
        trigger_compaction_steps: int = 14,
        keep_recent_steps: int = 6,
        max_consecutive_failures: int = 5,
        sensor_hold_delay_s: float = 1.0,
        sensor_unavailable_timeout_s: float = 5.0,
    ) -> None:
        self.capture_ticket = capture_ticket
        self.vlm_turn = vlm_turn
        self.raycaster = raycaster
        self.ports = ports
        self.on_step = on_step
        self.max_steps = max(1, int(max_steps))
        self.min_cycle_interval_s = max(0.0, float(min_cycle_interval_s))
        self.trigger_compaction_steps = trigger_compaction_steps
        self.keep_recent_steps = keep_recent_steps
        self.max_consecutive_failures = max(1, int(max_consecutive_failures))
        self.sensor_hold_delay_s = max(0.0, float(sensor_hold_delay_s))
        self.sensor_unavailable_timeout_s = max(0.1, float(sensor_unavailable_timeout_s))

        self._cancel_event = asyncio.Event()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._inflight_vlm_task: asyncio.Task[dict[str, Any]] | None = None
        self._running = False
        self._run_id = ""
        self._last_event: PilotStepEvent | None = None

    @property
    def running(self) -> bool:
        return self._running

    def status_snapshot(self) -> dict[str, Any]:
        return {
            "running": self._running,
            "run_id": self._run_id or None,
            "last_event": self._last_event.as_dict() if self._last_event is not None else None,
        }

    def request_cancel(self) -> None:
        """Thread-safe cancellation that also aborts any in-flight VLM HTTP call immediately."""
        loop = self._loop
        if loop is not None and loop.is_running():
            def _cancel_on_loop() -> None:
                self._cancel_event.set()
                if self._inflight_vlm_task is not None and not self._inflight_vlm_task.done():
                    self._inflight_vlm_task.cancel()

            loop.call_soon_threadsafe(_cancel_on_loop)
        else:
            self._cancel_event.set()

    async def run(
        self,
        instruction: str,
        *,
        reference_image_urls: tuple[str, ...] = (),
        summarizer: Callable[[str], Awaitable[str]] | None = None,
        run_id: str | None = None,
    ) -> PilotResult:
        if self._running:
            raise RuntimeError("NavPilot is already running")
        self._running = True
        self._loop = asyncio.get_running_loop()
        self._cancel_event.clear()
        self._run_id = run_id or f"pilot-{uuid.uuid4().hex[:10]}"
        session_task_id = f"pilot-{self._run_id}"
        started = time.monotonic()
        total_wait_s = 0.0
        consecutive_failures = 0
        events: list[PilotStepEvent] = []
        halted_cleanly = False

        ctx = AsyncContextManager(
            instruction=instruction,
            reference_image_urls=reference_image_urls,
            summarizer=summarizer,
            trigger_steps=self.trigger_compaction_steps,
            keep_recent_steps=self.keep_recent_steps,
        )
        executor = PilotToolExecutor(
            session_task_id=session_task_id,
            raycaster=self.raycaster,
            ports=self.ports,
        )

        try:
            step_idx = 0
            no_ticket_since: float | None = None
            stale_held = False
            while step_idx < self.max_steps:
                if self._cancel_event.is_set():
                    await self._halt("pilot_cancelled")
                    halted_cleanly = True
                    return PilotResult(
                        run_id=self._run_id,
                        success=False,
                        summary="cancelled",
                        steps_executed=step_idx,
                        total_duration_s=time.monotonic() - started,
                        total_wait_s=total_wait_s,
                        compaction_count=ctx.metrics.compaction_count,
                        cancelled=True,
                        events=events,
                    )

                raw_ticket = self.capture_ticket()
                ticket = await raw_ticket if inspect.isawaitable(raw_ticket) else raw_ticket
                if ticket is None:
                    now = time.monotonic()
                    if no_ticket_since is None:
                        no_ticket_since = now
                    elapsed_none = now - no_ticket_since
                    if not stale_held and elapsed_none >= self.sensor_hold_delay_s:
                        stale_held = True
                        if self.ports.hold_motion is not None:
                            hold_res = self.ports.hold_motion("camera_stale_hold", True)
                            if inspect.isawaitable(hold_res):
                                await hold_res
                        else:
                            await self._halt("camera_stale_hold")
                    if elapsed_none >= self.sensor_unavailable_timeout_s:
                        await self._halt("pilot_camera_unavailable")
                        halted_cleanly = True
                        return PilotResult(
                            run_id=self._run_id,
                            success=False,
                            summary="camera_unavailable",
                            steps_executed=step_idx,
                            total_duration_s=time.monotonic() - started,
                            total_wait_s=total_wait_s,
                            compaction_count=ctx.metrics.compaction_count,
                            cancelled=False,
                            events=events,
                        )
                    await asyncio.sleep(0.05)
                    continue
                if stale_held and self.ports.hold_motion is not None:
                    rel_res = self.ports.hold_motion("camera_recovered", False)
                    if inspect.isawaitable(rel_res):
                        await rel_res
                no_ticket_since = None
                stale_held = False

                executor.register_ticket(ticket)
                view_urls = await asyncio.to_thread(ctx.encode_ticket_views, ticket)
                messages = ctx.build_messages(ticket, current_view_urls=view_urls)

                t0 = time.monotonic()
                vlm_task = asyncio.create_task(self.vlm_turn(messages, PILOT_TOOLS))
                self._inflight_vlm_task = vlm_task
                try:
                    assistant_msg = await vlm_task
                except asyncio.CancelledError:
                    if self._cancel_event.is_set():
                        await self._halt("pilot_cancelled")
                        halted_cleanly = True
                        return PilotResult(
                            run_id=self._run_id,
                            success=False,
                            summary="cancelled",
                            steps_executed=step_idx,
                            total_duration_s=time.monotonic() - started,
                            total_wait_s=total_wait_s,
                            compaction_count=ctx.metrics.compaction_count,
                            cancelled=True,
                            events=events,
                        )
                    raise
                finally:
                    self._inflight_vlm_task = None
                latency_s = time.monotonic() - t0

                if self._cancel_event.is_set():
                    await self._halt("pilot_cancelled")
                    halted_cleanly = True
                    return PilotResult(
                        run_id=self._run_id,
                        success=False,
                        summary="cancelled",
                        steps_executed=step_idx,
                        total_duration_s=time.monotonic() - started,
                        total_wait_s=total_wait_s,
                        compaction_count=ctx.metrics.compaction_count,
                        cancelled=True,
                        events=events,
                    )

                assistant_text = str(assistant_msg.get("content") or "")
                reasoning_text = str(assistant_msg.get("reasoning_content") or "")
                tool_calls = assistant_msg.get("tool_calls") or []
                tool_call_id = ""
                if not tool_calls:
                    outcome = ToolExecOutcome(
                        tool_name="noop",
                        ok=False,
                        payload={"ok": False, "error": "expected_one_tool_call"},
                    )
                    tool_name = "noop"
                    raw_args_json = "{}"
                else:
                    call = tool_calls[0]
                    tool_call_id = str(call.get("id") or "")
                    fn = call.get("function") or {}
                    tool_name = str(fn.get("name") or "")
                    raw_args = fn.get("arguments")
                    if isinstance(raw_args, dict):
                        parsed_args = raw_args
                        raw_args_json = json.dumps(raw_args, ensure_ascii=False)
                    else:
                        raw_args_json = str(raw_args or "{}")
                        try:
                            parsed_args = json.loads(raw_args_json)
                            if not isinstance(parsed_args, dict):
                                parsed_args = {}
                        except ValueError:
                            parsed_args = {}
                    if tool_name == "move_pixel":
                        raw_obs = str(parsed_args.get("obs_id") or "").strip()
                        if not raw_obs or (not raw_obs.startswith("obs_") and raw_obs != ticket.obs_id):
                            parsed_args["obs_id"] = ticket.obs_id
                            raw_args_json = json.dumps(parsed_args, ensure_ascii=False)
                    outcome = await executor.execute(tool_name, parsed_args)

                ctx.append_step(
                    HistoryStep(
                        step_idx=step_idx,
                        obs_id=ticket.obs_id,
                        pose_text=ticket.pose_summary_text(),
                        view_image_urls=view_urls,
                        assistant_text=assistant_text,
                        tool_name=tool_name,
                        tool_args_json=raw_args_json,
                        tool_result_json=outcome.payload_json(),
                        tool_image_urls=outcome.image_data_urls,
                        tool_call_id=tool_call_id,
                        reasoning_content=reasoning_text,
                    )
                )

                ev = PilotStepEvent(
                    run_id=self._run_id,
                    step_idx=step_idx,
                    obs_id=ticket.obs_id,
                    tool_name=tool_name,
                    ok=outcome.ok,
                    reasoning_latency_s=latency_s,
                    pixel_goal=(
                        {
                            "view_idx": outcome.raycast_goal.view_idx,
                            "u": outcome.raycast_goal.u,
                            "v": outcome.raycast_goal.v,
                        }
                        if outcome.raycast_goal is not None and outcome.raycast_goal.ok
                        else None
                    ),
                    goal_xyz=(
                        outcome.raycast_goal.goal_xyz
                        if outcome.raycast_goal is not None and outcome.raycast_goal.ok
                        else None
                    ),
                    route_image_data_url=outcome.image_data_urls[0] if outcome.image_data_urls else None,
                    compaction_count=ctx.metrics.compaction_count,
                    compaction_in_flight=ctx.metrics.in_flight,
                    posture=executor.motion_state.posture.value,
                    motion_phase=executor.motion_state.motion_phase.value,
                    brake_locked=executor.motion_state.brake_locked,
                    summary=outcome.terminal_summary or assistant_text[:120],
                )
                self._last_event = ev
                events.append(ev)
                if self.on_step is not None:
                    self.on_step(ev)

                if outcome.terminal:
                    halted_cleanly = True
                    return PilotResult(
                        run_id=self._run_id,
                        success=outcome.terminal_success,
                        summary=outcome.terminal_summary,
                        steps_executed=step_idx + 1,
                        total_duration_s=time.monotonic() - started,
                        total_wait_s=total_wait_s,
                        compaction_count=ctx.metrics.compaction_count,
                        events=events,
                    )

                # D-03c: halt safely after N consecutive failed steps instead of spinning to max_steps.
                if outcome.ok:
                    consecutive_failures = 0
                else:
                    consecutive_failures += 1
                    if consecutive_failures >= self.max_consecutive_failures:
                        err_tag = str(outcome.payload.get("error") or tool_name)
                        await self._halt("pilot_consecutive_failures")
                        halted_cleanly = True
                        return PilotResult(
                            run_id=self._run_id,
                            success=False,
                            summary=f"consecutive_failures:{tool_name}:{err_tag}",
                            steps_executed=step_idx + 1,
                            total_duration_s=time.monotonic() - started,
                            total_wait_s=total_wait_s,
                            compaction_count=ctx.metrics.compaction_count,
                            events=events,
                        )

                if outcome.wait_seconds > 0.0:
                    w0 = time.monotonic()
                    try:
                        await asyncio.wait_for(self._cancel_event.wait(), timeout=outcome.wait_seconds)
                    except asyncio.TimeoutError:
                        pass
                    total_wait_s += time.monotonic() - w0
                elif self.min_cycle_interval_s > 0.0 and tool_name == "move_pixel":
                    await asyncio.sleep(self.min_cycle_interval_s)
                step_idx += 1

            await self._halt("pilot_max_steps")
            halted_cleanly = True
            return PilotResult(
                run_id=self._run_id,
                success=False,
                summary="max_steps_reached",
                steps_executed=self.max_steps,
                total_duration_s=time.monotonic() - started,
                total_wait_s=total_wait_s,
                compaction_count=ctx.metrics.compaction_count,
                events=events,
            )
        finally:
            if not halted_cleanly:
                try:
                    await self._halt("pilot_aborted")
                except Exception:
                    logger.exception("NavPilot failed to halt motion on abnormal exit")
            await ctx.cancel_background()
            self._inflight_vlm_task = None
            self._loop = None
            self._running = False

    async def _halt(self, reason: str) -> None:
        raw = self.ports.stop_motion(reason)
        if inspect.isawaitable(raw):
            await raw


OpenXNavAgent = NavPilot
