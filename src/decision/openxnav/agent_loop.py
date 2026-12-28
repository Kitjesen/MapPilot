"""Two-timescale asynchronous OpenXNav runtime loop."""

from __future__ import annotations

import asyncio
import inspect
import json
import time
import uuid
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, field
from typing import Any

from decision.openxnav.context_manager import AsyncContextManager, HistoryStep
from decision.openxnav.observation import ObservationTicket
from decision.openxnav.raycaster import LidarPixelRaycaster
from decision.openxnav.tools import OPENXNAV_TOOLS, OpenXNavActionPorts, OpenXNavToolExecutor, ToolExecOutcome

CaptureTicketFn = Callable[[], ObservationTicket | None | Awaitable[ObservationTicket | None]]
VlmTurnFn = Callable[[list[dict[str, Any]], list[dict[str, Any]]], Awaitable[dict[str, Any]]]
StepEventFn = Callable[["OpenXNavStepEvent"], None]


def make_llm_client_vlm_fn(client: Any, *, reasoning_effort: str = "low") -> VlmTurnFn:
    """Adapt LingTu's ``OpenAIClient`` (or compatible LLM client) into a ``VlmTurnFn``."""

    async def _call(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        if hasattr(client, "_chat_completion"):
            return await client._chat_completion(
                messages,
                tools=tools,
                reasoning_effort=reasoning_effort,
            )
        return await client.chat_with_tools(messages, tools)

    return _call


@dataclass(frozen=True)
class OpenXNavStepEvent:
    """Telemetry snapshot emitted after each OpenXNav reasoning/action cycle."""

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
            "summary": self.summary,
            "ts": self.ts,
        }


@dataclass
class OpenXNavResult:
    """Final outcome of one OpenXNav navigation run."""

    run_id: str
    success: bool
    summary: str
    steps_executed: int
    total_duration_s: float
    total_wait_s: float
    compaction_count: int
    cancelled: bool = False
    events: list[OpenXNavStepEvent] = field(default_factory=list)


class OpenXNavAgent:
    """Asynchronous OpenXNav slow-system coordinator over LingTu's native fast loop.

    While the foundation model reasons on ``O_t`` (typically 2-5 s), the native
    ``navd`` fast loop continues executing ``g_{t-1}``. When ``move_pixel`` arrives,
    ``g_t`` is grounded using capture-time pose ``t`` and hot-swapped onto ``navd``
    with ``continue_motion=True`` under the same ``session_task_id``.
    """

    def __init__(
        self,
        *,
        capture_ticket: CaptureTicketFn,
        vlm_turn: VlmTurnFn,
        raycaster: LidarPixelRaycaster,
        ports: OpenXNavActionPorts,
        on_step: StepEventFn | None = None,
        max_steps: int = 120,
        min_cycle_interval_s: float = 0.2,
        trigger_compaction_steps: int = 14,
        keep_recent_steps: int = 6,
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

        self._cancel_event = asyncio.Event()
        self._running = False
        self._run_id = ""
        self._last_event: OpenXNavStepEvent | None = None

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
        self._cancel_event.set()

    async def run(
        self,
        instruction: str,
        *,
        reference_image_urls: tuple[str, ...] = (),
        summarizer: Callable[[str], Awaitable[str]] | None = None,
        run_id: str | None = None,
    ) -> OpenXNavResult:
        if self._running:
            raise RuntimeError("OpenXNavAgent is already running")
        self._running = True
        self._cancel_event.clear()
        self._run_id = run_id or f"oxn-{uuid.uuid4().hex[:10]}"
        session_task_id = f"openxnav-{self._run_id}"
        started = time.monotonic()
        total_wait_s = 0.0
        events: list[OpenXNavStepEvent] = []

        ctx = AsyncContextManager(
            instruction=instruction,
            reference_image_urls=reference_image_urls,
            summarizer=summarizer,
            trigger_steps=self.trigger_compaction_steps,
            keep_recent_steps=self.keep_recent_steps,
        )
        executor = OpenXNavToolExecutor(
            session_task_id=session_task_id,
            raycaster=self.raycaster,
            ports=self.ports,
        )

        try:
            for step_idx in range(self.max_steps):
                if self._cancel_event.is_set():
                    await self._halt("openxnav_cancelled")
                    return OpenXNavResult(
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
                    await asyncio.sleep(0.1)
                    continue

                executor.register_ticket(ticket)
                view_urls = ctx.encode_ticket_views(ticket)
                messages = ctx.build_messages(ticket, current_view_urls=view_urls)

                t0 = time.monotonic()
                assistant_msg = await self.vlm_turn(messages, OPENXNAV_TOOLS)
                latency_s = time.monotonic() - t0

                if self._cancel_event.is_set():
                    await self._halt("openxnav_cancelled")
                    return OpenXNavResult(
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
                tool_calls = assistant_msg.get("tool_calls") or []
                if not tool_calls:
                    # Text-only reply without stop(): treat as soft wait and re-prompt next cycle.
                    outcome = ToolExecOutcome(
                        tool_name="noop",
                        ok=False,
                        payload={"ok": False, "error": "expected_one_tool_call"},
                    )
                    tool_name = "noop"
                    raw_args_json = "{}"
                else:
                    call = tool_calls[0]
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
                    )
                )

                ev = OpenXNavStepEvent(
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
                    summary=outcome.terminal_summary or assistant_text[:120],
                )
                self._last_event = ev
                events.append(ev)
                if self.on_step is not None:
                    self.on_step(ev)

                if outcome.terminal:
                    return OpenXNavResult(
                        run_id=self._run_id,
                        success=outcome.terminal_success,
                        summary=outcome.terminal_summary,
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
                    # Brief yield so fast loop receives the new goal; zero blocking wait for arrival!
                    await asyncio.sleep(self.min_cycle_interval_s)

            await self._halt("openxnav_max_steps")
            return OpenXNavResult(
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
            await ctx.cancel_background()
            self._running = False

    async def _halt(self, reason: str) -> None:
        raw = self.ports.stop_motion(reason)
        if inspect.isawaitable(raw):
            await raw
