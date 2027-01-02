"""Chronological multimodal context with proactive background async compression."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Any

from decision.pilot.observation import ObservationTicket

PILOT_SYSTEM_PROMPT = """You are LingTu NavPilot, a generalist physical navigation agent on a quadruped robot.
You receive chronological panoramic observations (0=front, 1=right, 2=back, 3=left, 90 deg HFOV each) paired with the robot's local pose (x, y, z, yaw), motion/posture state, and optional outdoor GPS.
Rules:
1. Move by calling move_pixel(obs_id, view_idx, u, v) on visible traversable ground in the CURRENT observation only. u, v are normalized in [0, 1] from top-left.
2. You do not need to estimate metric distances; the local 3D LiDAR planner projects your pixel into 3D and avoids obstacles continuously while you think.
3. Outdoors, call poi_search and map_route_image when you need directions, then compare the top-down map against your panoramic views (follow crosswalks, sidewalks, traffic lights).
4. Indoors or across floors, use visual memory of earlier views/poses, signs, directories, stairs, and elevators.
5. Call wait(seconds, reason) for temporary stationary holds with active brake lock (traffic lights, elevator/escalator rides, closed doors, pedestrians) while keeping the task active. Call stop(success, summary) only when the user's request is truly complete or impossible.
6. Respect reported robot state (state/posture/brake/estop) in each observation: do not issue move_pixel while posture=damping or estop=ACTIVE; the low-level driver manages stand/brake transitions automatically.
7. Call at most one tool per turn.
"""

OPENXNAV_SYSTEM_PROMPT = PILOT_SYSTEM_PROMPT

COMPACT_SYSTEM_PROMPT = (
    "Compress earlier robot navigation history into a concise chronological factual memory "
    "(under 1200 characters). Retain: visited rooms/streets/crosswalks/elevators/landmarks with "
    "approximate (x, y, z) coordinates, useful signs/directories read, detours/blockages, and "
    "progress toward the user's goal. Do not invent unseen facts."
)

SummarizerFn = Callable[[str], Awaitable[str]]


@dataclass(frozen=True)
class HistoryStep:
    """One completed observation + model decision + tool feedback entry."""

    step_idx: int
    obs_id: str
    pose_text: str
    view_image_urls: tuple[str, ...]
    assistant_text: str
    tool_name: str
    tool_args_json: str
    tool_result_json: str
    tool_image_urls: tuple[str, ...] = ()
    tool_call_id: str = ""
    reasoning_content: str = ""


@dataclass
class CompactionMetrics:
    compaction_count: int = 0
    compaction_failures: int = 0
    last_compacted_through_step: int = -1
    in_flight: bool = False


class AsyncContextManager:
    """Manages NavPilot multimodal context and non-blocking background compression."""

    def __init__(
        self,
        *,
        instruction: str,
        reference_image_urls: tuple[str, ...] = (),
        summarizer: SummarizerFn | None = None,
        trigger_steps: int = 14,
        keep_recent_steps: int = 6,
        max_image_width: int = 512,
        jpeg_quality: int = 75,
        max_history_images: int = 24,
        system_prompt: str = PILOT_SYSTEM_PROMPT,
    ) -> None:
        self.instruction = instruction.strip()
        self.reference_image_urls = tuple(reference_image_urls)
        self.summarizer = summarizer
        self.trigger_steps = max(4, int(trigger_steps))
        self.keep_recent_steps = max(2, min(int(keep_recent_steps), self.trigger_steps - 1))
        self.max_image_width = int(max_image_width)
        self.jpeg_quality = int(jpeg_quality)
        self.max_history_images = max(4, int(max_history_images))
        self.system_prompt = system_prompt

        self._summary_text: str = ""
        self._steps: list[HistoryStep] = []
        self._pending_task: asyncio.Task[tuple[int, str]] | None = None
        self.metrics = CompactionMetrics()

    @property
    def active_step_count(self) -> int:
        return len(self._steps)

    @property
    def summary_text(self) -> str:
        return self._summary_text

    def encode_ticket_views(self, ticket: ObservationTicket, *, front_only: bool = False) -> tuple[str, ...]:
        views = ticket.views[:1] if front_only else ticket.views
        return tuple(
            view.encode_jpeg_data_url(max_width=self.max_image_width, quality=self.jpeg_quality)
            for view in views
        )

    def append_step(self, step: HistoryStep) -> None:
        self._steps.append(step)
        self.maybe_apply_compaction()
        self.maybe_start_compaction()

    def maybe_apply_compaction(self) -> bool:
        """Atomically splice S(H_{<=k}) || H_{(k,j]} if background compaction finished."""
        task = self._pending_task
        if task is None or not task.done():
            return False
        self._pending_task = None
        self.metrics.in_flight = False
        try:
            through_step, summary = task.result()
        except Exception:
            self.metrics.compaction_failures += 1
            return False
        if not summary.strip():
            return False
        self._summary_text = summary.strip()
        self._steps = [s for s in self._steps if s.step_idx > through_step]
        self.metrics.compaction_count += 1
        self.metrics.last_compacted_through_step = through_step
        return True

    def maybe_start_compaction(self) -> bool:
        """Launch non-blocking background compaction when step history crosses threshold."""
        if self._pending_task is not None:
            return False
        if len(self._steps) < self.trigger_steps:
            return False
        cut = len(self._steps) - self.keep_recent_steps
        if cut <= 0:
            return False
        prefix = list(self._steps[:cut])
        through_step = prefix[-1].step_idx
        prev_summary = self._summary_text
        self.metrics.in_flight = True
        self._pending_task = asyncio.create_task(
            self._run_compaction(prev_summary, prefix, through_step)
        )
        return True

    async def _run_compaction(
        self,
        prev_summary: str,
        prefix: list[HistoryStep],
        through_step: int,
    ) -> tuple[int, str]:
        lines: list[str] = []
        if prev_summary:
            lines.append(f"Previous memory:\n{prev_summary}")
        for s in prefix:
            lines.append(
                f"Step {s.step_idx} [{s.pose_text}] -> {s.tool_name}({s.tool_args_json}) => {s.tool_result_json}"
            )
        digest_input = "\n".join(lines)
        if self.summarizer is not None:
            summary = await self.summarizer(digest_input)
            return through_step, summary.strip()
        compact_lines = [
            f"S{s.step_idx} {s.pose_text.split('|')[2].strip() if '|' in s.pose_text else s.pose_text}: {s.tool_name}"
            for s in prefix
        ]
        merged = (prev_summary + " ; " if prev_summary else "") + " ; ".join(compact_lines)
        return through_step, merged[-1600:]

    async def cancel_background(self) -> None:
        if self._pending_task is not None and not self._pending_task.done():
            self._pending_task.cancel()
            try:
                await self._pending_task
            except (asyncio.CancelledError, Exception):
                pass
        self._pending_task = None
        self.metrics.in_flight = False

    def build_messages(
        self,
        current_ticket: ObservationTicket,
        *,
        current_view_urls: tuple[str, ...] | None = None,
        front_only: bool = False,
    ) -> list[dict[str, Any]]:
        """Assemble C_k = [System, Request+References, S(H<=k), H_recent_with_images, O_k]."""
        self.maybe_apply_compaction()

        messages: list[dict[str, Any]] = [{"role": "system", "content": self.system_prompt}]
        pending_user_parts: list[dict[str, Any]] = [
            {"type": "text", "text": f"Navigation Request: {self.instruction}"}
        ]
        for idx, url in enumerate(self.reference_image_urls):
            pending_user_parts.append({"type": "text", "text": f"User Reference Image #{idx + 1}:"})
            pending_user_parts.append({"type": "image_url", "image_url": {"url": url, "detail": "auto"}})

        def _flush_user(extra: list[dict[str, Any]] | None = None) -> None:
            if extra:
                pending_user_parts.extend(extra)
            if not pending_user_parts:
                return
            merged: list[dict[str, Any]] = []
            for part in pending_user_parts:
                if (
                    part.get("type") == "text"
                    and merged
                    and merged[-1].get("type") == "text"
                ):
                    merged[-1] = {
                        "type": "text",
                        "text": f"{merged[-1]['text']}\n{part['text']}",
                    }
                else:
                    merged.append(part)
            messages.append({"role": "user", "content": merged})
            pending_user_parts.clear()

        if self._summary_text:
            _flush_user()
            messages.append(
                {
                    "role": "assistant",
                    "content": f"[Compacted Earlier Journey Memory through step {self.metrics.last_compacted_through_step}]\n{self._summary_text}",
                }
            )

        # Bound historical images so long runs never exceed provider image caps.
        views_per_step = max(1, len(current_ticket.views))
        max_img_steps = max(1, self.max_history_images // views_per_step)
        img_cutoff = max(0, len(self._steps) - max_img_steps)

        for idx, step in enumerate(self._steps):
            obs_parts: list[dict[str, Any]] = [
                {"type": "text", "text": f"Past Observation (step {step.step_idx}): {step.pose_text}"}
            ]
            if idx >= img_cutoff:
                for url in step.view_image_urls:
                    obs_parts.append({"type": "image_url", "image_url": {"url": url, "detail": "low"}})
            _flush_user(obs_parts)

            if step.tool_name == "noop":
                # Text-only reply without a declared tool call: keep valid assistant text turn.
                assistant_msg: dict[str, Any] = {"role": "assistant", "content": step.assistant_text or "(no tool call)"}
                if step.reasoning_content:
                    assistant_msg["reasoning_content"] = step.reasoning_content
                messages.append(assistant_msg)
                pending_user_parts.append({"type": "text", "text": "Reminder: call one navigation tool per turn."})
                continue

            call_id = step.tool_call_id or f"pilot_{step.step_idx}"
            assistant_msg = {
                "role": "assistant",
                "content": step.assistant_text or None,
                "tool_calls": [
                    {
                        "id": call_id,
                        "type": "function",
                        "function": {"name": step.tool_name, "arguments": step.tool_args_json},
                    }
                ],
            }
            if step.reasoning_content:
                assistant_msg["reasoning_content"] = step.reasoning_content
            messages.append(assistant_msg)
            messages.append({"role": "tool", "tool_call_id": call_id, "content": step.tool_result_json})
            if step.tool_image_urls:
                pending_user_parts.append(
                    {"type": "text", "text": f"Map/Tool visual output from {step.tool_name} (step {step.step_idx}):"}
                )
                for url in step.tool_image_urls:
                    pending_user_parts.append({"type": "image_url", "image_url": {"url": url, "detail": "auto"}})

        view_urls = (
            current_view_urls
            if current_view_urls is not None
            else self.encode_ticket_views(current_ticket, front_only=front_only)
        )
        views = current_ticket.views[: len(view_urls)]
        cur_parts: list[dict[str, Any]] = [
            {
                "type": "text",
                "text": (
                    f"CURRENT Observation ({current_ticket.pose_summary_text()}). "
                    "Select your next single tool call (only use this obs_id for move_pixel)."
                ),
            }
        ]
        for view, url in zip(views, view_urls):
            cur_parts.append({"type": "text", "text": f"View {view.view_idx} ({view.name}):"})
            cur_parts.append({"type": "image_url", "image_url": {"url": url, "detail": "high"}})
        _flush_user(cur_parts)
        return messages
