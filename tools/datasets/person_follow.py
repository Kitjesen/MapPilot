"""Replay a real RGB video for language-selected person tracking evidence.

This experiment proves only the RGB perception path: an LLM parses one follow
or stop instruction, a VLM proposes and verifies a visible target, and
NativeByteTracker supplies 2-D identities.  When an identity disappears, a
sampled VLM comparison can verify a new track against the original target.  It
does not infer metric depth, move a robot, or authorize native navigation.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Awaitable, Callable, Sequence

import numpy as np

from decision.tasks.decomposition import SubGoalAction, TaskDecomposer, TaskPlan
from decision.vision.person import PersonTracker
from decision.vision.vlm_scene import encode_image_b64
from perception.backends import DetectorSpec
from perception.detection.detector_base import Detection2D
from perception.tracking.native_byte_tracker import NativeByteTracker
from runtime.registry import get

Chat = Callable[[list[dict[str, Any]]], Awaitable[str]]


class UnsupportedInstruction(ValueError):
    """The model response did not describe one supported experiment action."""


@dataclass(frozen=True)
class PlanEvidence:
    """Exact LLM exchange plus the validated symbolic plan."""

    messages: list[dict[str, Any]]
    raw_response: str
    plan: TaskPlan

    def to_dict(self) -> dict[str, Any]:
        return {
            "messages": self.messages,
            "raw_response": self.raw_response,
            "plan": self.plan.to_dict(),
        }


class TrackerInput:
    """Minimal detector result surface consumed by NativeByteTracker."""

    def __init__(self, detections: Sequence[Detection2D]) -> None:
        if detections:
            self.xyxy = np.asarray([detection.bbox for detection in detections], dtype=np.float32)
            self.conf = np.asarray([detection.score for detection in detections], dtype=np.float32)
        else:
            self.xyxy = np.empty((0, 4), dtype=np.float32)
            self.conf = np.empty((0,), dtype=np.float32)
        # This experiment has one detector prompt, so all rows share one class.
        self.cls = np.zeros(len(detections), dtype=np.int32)
        self._orig_indices = np.arange(len(detections), dtype=np.int32)


def validate_plan(plan: TaskPlan) -> tuple[SubGoalAction, str]:
    """Require exactly one follow or stop action from the model response."""
    errors = plan.validate()
    if errors:
        raise UnsupportedInstruction(f"invalid_task_plan:{','.join(errors)}")
    if len(plan.subgoals) != 1:
        raise UnsupportedInstruction("expected_exactly_one_follow_or_stop_action")
    goal = plan.subgoals[0]
    if goal.action not in (SubGoalAction.FOLLOW, SubGoalAction.STOP):
        raise UnsupportedInstruction(f"unsupported_action:{goal.action.value}")
    if goal.action is SubGoalAction.FOLLOW and not goal.target.strip():
        raise UnsupportedInstruction("follow_target_is_empty")
    return goal.action, goal.target.strip()


async def parse_instruction(instruction: str, chat: Chat) -> PlanEvidence:
    """Actually ask the language model to produce and validate the task plan."""
    decomposer = TaskDecomposer()
    messages = decomposer.build_decomposition_prompt(instruction)
    raw_response = str(await chat(messages))
    plan = decomposer.parse_decomposition_response(instruction, raw_response)
    validate_plan(plan)
    return PlanEvidence(messages=messages, raw_response=raw_response, plan=plan)


def tracker_input(detections: Sequence[Detection2D]) -> TrackerInput:
    """Convert actual detector rows to the exact NativeByteTracker input."""
    return TrackerInput(detections)


def selected_track(tracks: np.ndarray, selected_id: int | None) -> np.ndarray | None:
    """Find only the locked target; never substitute another visible track."""
    if selected_id is None:
        return None
    for row in np.asarray(tracks):
        if int(row[4]) == selected_id:
            return row
    return None


def reacquisition_due(
    frame_index: int,
    fps: float,
    missing_since: int | None,
    last_attempt: int | None,
    interval_s: float = 0.5,
) -> bool:
    """Sample VLM reacquisition no more often than the configured interval."""
    if missing_since is None:
        return False
    interval_frames = max(1, int(round(fps * interval_s)))
    if frame_index - missing_since < interval_frames:
        return False
    return last_attempt is None or frame_index - last_attempt >= interval_frames


def crop_tracks(frame_bgr: np.ndarray, tracks: np.ndarray) -> list[np.ndarray]:
    """Crop active track boxes in row order for numbered VLM selection."""
    height, width = frame_bgr.shape[:2]
    crops: list[np.ndarray] = []
    for row in tracks:
        x1, y1, x2, y2 = np.rint(row[:4]).astype(int)
        x1, x2 = np.clip([x1, x2], 0, width)
        y1, y2 = np.clip([y1, y2], 0, height)
        crops.append(frame_bgr[y1:y2, x1:x2].copy())
    return crops


async def select_person(
    description: str,
    crops_bgr: list[np.ndarray],
    chat: Chat,
    *,
    reference_crop_bgr: np.ndarray | None = None,
) -> int:
    """Use the repository VLM selector without attaching its CLIP fallback."""
    selector = PersonTracker()

    async def chat_with_reference(messages: list[dict[str, Any]]) -> str:
        if reference_crop_bgr is None:
            return await chat(messages)
        return await chat(_prepend_reference(messages, reference_crop_bgr))

    return await selector.choose_target_with_vlm(description, crops_bgr, chat_with_reference)


async def select_track_id(
    description: str,
    frame_bgr: np.ndarray,
    tracks: np.ndarray,
    chat: Chat,
    *,
    reference_crop_bgr: np.ndarray | None = None,
) -> tuple[int | None, int]:
    """Return only a VLM-selected active track ID and its crop index."""
    selected_index = await select_person(
        description,
        crop_tracks(frame_bgr, tracks),
        chat,
        reference_crop_bgr=reference_crop_bgr,
    )
    if selected_index < 0:
        return None, -1
    return int(tracks[selected_index, 4]), selected_index


def _prepend_reference(
    messages: list[dict[str, Any]],
    reference_crop_bgr: np.ndarray,
) -> list[dict[str, Any]]:
    """Put the original target image before, but outside, numbered candidates."""
    reference_b64 = encode_image_b64(reference_crop_bgr)
    if not reference_b64:
        raise RuntimeError("cannot_encode_target_reference")
    if not messages or not isinstance(messages[0].get("content"), list):
        raise RuntimeError("unexpected_person_selection_message_format")
    reference = [
        {
            "type": "text",
            "text": (
                "Reference image of the originally selected target. It is not a numbered "
                "candidate. Match stable clothing and carried items; ignore pose and image position. "
                "If the target is absent or the evidence is ambiguous, reply 0. Do not choose the "
                "closest-looking person."
            ),
        },
        {
            "type": "image_url",
            "image_url": {
                "url": f"data:image/jpeg;base64,{reference_b64}",
                "detail": "low",
            },
        },
        {"type": "text", "text": "Numbered current candidates follow:"},
    ]
    output = [dict(message) for message in messages]
    output[0]["content"] = reference + list(messages[0]["content"])
    return output


def identity_verdict(response: str) -> str:
    """Accept only one exact identity word; ambiguous model prose is UNKNOWN."""
    verdict = str(response).strip()
    return verdict if verdict in {"MATCH", "OTHER", "UNKNOWN"} else "UNKNOWN"


async def verify_candidate(
    description: str,
    candidate_crop_bgr: np.ndarray,
    candidate_track_id: int,
    chat: Chat,
    *,
    reference_crop_bgr: np.ndarray | None = None,
) -> tuple[str, int | None]:
    """Bind a candidate only after strict description and optional identity proof."""
    candidate_b64 = encode_image_b64(candidate_crop_bgr)
    if not candidate_b64:
        raise RuntimeError("cannot_encode_identity_candidate")
    content: list[dict[str, Any]] = [
        {
            "type": "text",
            "text": (
                f"Target description: {description}\n"
                "Judge whether the current candidate visibly satisfies the target description. "
                "Reply with exactly MATCH only when there is enough visible clothing or carried-item "
                "evidence. Reply exactly OTHER when visible evidence conflicts with the description. "
                "Reply exactly UNKNOWN when occlusion, blur, crop quality, or missing evidence prevents "
                "confirmation."
            ),
        },
    ]
    if reference_crop_bgr is not None:
        reference_b64 = encode_image_b64(reference_crop_bgr)
        if not reference_b64:
            raise RuntimeError("cannot_encode_identity_reference")
        content[0]["text"] += (
            " Also require the candidate to be the same person as the original target crop."
        )
        content.extend(
            [
                {"type": "text", "text": "Original target crop:"},
                {
                    "type": "image_url",
                    "image_url": {
                        "url": f"data:image/jpeg;base64,{reference_b64}",
                        "detail": "low",
                    },
                },
            ]
        )
    content.extend(
        [
            {"type": "text", "text": "Current selected candidate crop:"},
            {
                "type": "image_url",
                "image_url": {
                    "url": f"data:image/jpeg;base64,{candidate_b64}",
                    "detail": "low",
                },
            },
        ]
    )
    messages = [
        {
            "role": "user",
            "content": content,
        }
    ]
    verdict = identity_verdict(await chat(messages))
    return verdict, candidate_track_id if verdict == "MATCH" else None


def _track_dict(row: np.ndarray) -> dict[str, Any]:
    return {
        "track_id": int(row[4]),
        "bbox_xyxy": [round(float(value), 3) for value in row[:4]],
        "score": round(float(row[5]), 6),
        "class_id": int(row[6]),
        "detection_index": int(row[7]),
    }


def _draw_tracks(
    frame_bgr: np.ndarray,
    tracks: np.ndarray,
    selected_id: int | None,
    status: str,
) -> np.ndarray:
    import cv2

    output = frame_bgr.copy()
    for row in tracks:
        track_id = int(row[4])
        x1, y1, x2, y2 = np.rint(row[:4]).astype(int)
        color = (0, 215, 255) if track_id == selected_id else (70, 200, 70)
        cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
        cv2.putText(
            output,
            f"ID {track_id} {float(row[5]):.2f}",
            (x1, max(20, y1 - 7)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )
    cv2.putText(
        output,
        status,
        (16, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return output


def _numbered_source(frame_bgr: np.ndarray, tracks: np.ndarray) -> np.ndarray:
    import cv2

    output = frame_bgr.copy()
    for number, row in enumerate(tracks, start=1):
        x1, y1, x2, y2 = np.rint(row[:4]).astype(int)
        cv2.rectangle(output, (x1, y1), (x2, y2), (255, 180, 30), 3)
        cv2.putText(
            output,
            str(number),
            (x1 + 5, max(28, y1 + 26)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (255, 180, 30),
            3,
            cv2.LINE_AA,
        )
    return output


def _contact_sheet(crops: list[np.ndarray]) -> np.ndarray | None:
    import cv2

    if not crops:
        return None
    tile_width, tile_height = 220, 300
    tiles: list[np.ndarray] = []
    for number, crop in enumerate(crops, start=1):
        if crop.size == 0:
            tile = np.zeros((tile_height, tile_width, 3), dtype=np.uint8)
        else:
            height, width = crop.shape[:2]
            scale = min(tile_width / width, (tile_height - 34) / height)
            resized = cv2.resize(crop, (max(1, int(width * scale)), max(1, int(height * scale))))
            tile = np.zeros((tile_height, tile_width, 3), dtype=np.uint8)
            y = 34 + (tile_height - 34 - resized.shape[0]) // 2
            x = (tile_width - resized.shape[1]) // 2
            tile[y : y + resized.shape[0], x : x + resized.shape[1]] = resized
        cv2.putText(tile, f"Person {number}", (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        tiles.append(tile)
    return np.hstack(tiles)


def _write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")


def _save_selection_artifacts(
    output_dir: Path,
    frame_index: int,
    stage: str,
    frame_bgr: np.ndarray,
    tracks: np.ndarray,
) -> dict[str, str | None]:
    import cv2

    selection_dir = output_dir / "selection"
    selection_dir.mkdir(exist_ok=True)
    stem = f"{frame_index:06d}-{stage}"
    source_path = selection_dir / f"{stem}-source.jpg"
    crops_path = selection_dir / f"{stem}-crops.jpg"
    cv2.imwrite(str(source_path), _numbered_source(frame_bgr, tracks))
    sheet = _contact_sheet(crop_tracks(frame_bgr, tracks))
    if sheet is not None:
        cv2.imwrite(str(crops_path), sheet)
    return {
        "source": str(source_path),
        "crops": str(crops_path) if sheet is not None else None,
    }


def _create_chat(model_path: Path, device: str):
    from tools.datasets.qwen_chat import QwenChat

    return QwenChat(model_path, device=device)


async def run(args: argparse.Namespace) -> dict[str, Any]:
    """Run the bounded language-to-person-track replay experiment."""
    import cv2

    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    llm_calls: list[dict[str, Any]] = []
    model = _create_chat(Path(args.model_path), args.device)

    async def recorded_chat(stage: str, messages: list[dict[str, Any]]) -> str:
        started = time.perf_counter()
        response = str(await model.chat(messages))
        llm_calls.append(
            {
                "stage": stage,
                "messages": messages,
                "raw_response": response,
                "elapsed_s": time.perf_counter() - started,
            }
        )
        _write_json(output_dir / "llm-calls.json", llm_calls)
        return response

    decomposer = TaskDecomposer()
    plan_messages = decomposer.build_decomposition_prompt(args.instruction)
    plan_response = await recorded_chat("instruction_decomposition", plan_messages)
    plan = decomposer.parse_decomposition_response(args.instruction, plan_response)
    plan_evidence = PlanEvidence(plan_messages, plan_response, plan)
    _write_json(output_dir / "plan.json", plan_evidence.to_dict())
    action, description = validate_plan(plan)

    base_summary = {
        "instruction": args.instruction,
        "action": action.value,
        "target_description": description,
        "source_video": str(Path(args.video)),
        "source_url": args.source_url,
        "real_video_replay": action is SubGoalAction.FOLLOW,
        "llm_instruction_parse": True,
        "vlm_target_selection_requested": action is SubGoalAction.FOLLOW,
        "metric_depth_available": False,
        "robot_motion": False,
        "rgbd": False,
        "native_planner": False,
        "ground_truth_accuracy_claim": False,
    }
    if action is SubGoalAction.STOP:
        summary = {**base_summary, "status": "stopped_by_instruction", "processed_frames": 0}
        _write_json(output_dir / "summary.json", summary)
        return summary

    detector = get("detector", "yolo_world").create(
        DetectorSpec(
            name="yolo_world",
            model_path=str(Path(args.yolo_weights)),
            confidence=0.1,
            device=args.device,
        )
    )
    detector.load_model()
    capture = cv2.VideoCapture(str(Path(args.video)))
    if not capture.isOpened():
        detector.shutdown()
        raise RuntimeError(f"cannot_open_video:{args.video}")

    fps = float(capture.get(cv2.CAP_PROP_FPS)) or 30.0
    tracker = NativeByteTracker(
        frame_rate=max(1, int(round(fps))),
        track_high_thresh=0.25,
        track_low_thresh=0.1,
        new_track_thresh=0.25,
        track_buffer=30,
    )
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    video_path = output_dir / "follow.mp4"
    writer = cv2.VideoWriter(
        str(video_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        capture.release()
        detector.shutdown()
        raise RuntimeError("cannot_open_output_video")

    selected_id: int | None = None
    initial_selected_id: int | None = None
    original_target_crop: np.ndarray | None = None
    selection_result = "not_reached"
    selection_events: list[dict[str, Any]] = []
    missing_since: int | None = None
    last_reacquisition_attempt: int | None = None
    frame_records: list[dict[str, Any]] = []
    target_visible_frames = 0
    target_missing_frames = 0

    async def attempt_selection(
        stage: str,
        frame_index: int,
        frame_bgr: np.ndarray,
        tracks: np.ndarray,
        old_track_id: int | None,
        reference_crop_bgr: np.ndarray | None,
    ) -> tuple[int | None, int]:
        artifacts = _save_selection_artifacts(
            output_dir,
            frame_index,
            stage,
            frame_bgr,
            tracks,
        )
        call_count_before = len(llm_calls)

        async def selection_chat(messages: list[dict[str, Any]]) -> str:
            return await recorded_chat(f"person_selection_{stage}", messages)

        selection_candidate_id, selected_index = await select_track_id(
            description,
            frame_bgr,
            tracks,
            selection_chat,
            reference_crop_bgr=reference_crop_bgr,
        )
        identity_result: str | None = None
        new_track_id: int | None = None
        if selection_candidate_id is not None:
            candidate_crop = crop_tracks(frame_bgr, tracks)[selected_index]

            async def verification_chat(messages: list[dict[str, Any]]) -> str:
                return await recorded_chat(f"person_identity_verification_{stage}", messages)

            identity_result, new_track_id = await verify_candidate(
                description,
                candidate_crop,
                selection_candidate_id,
                verification_chat,
                reference_crop_bgr=reference_crop_bgr,
            )
        event = {
            "frame": frame_index,
            "time_s": round(frame_index / fps, 6),
            "stage": stage,
            "old_track_id": old_track_id,
            "selection_candidate_id": selection_candidate_id,
            "identity_verdict": identity_result,
            "new_track_id": new_track_id,
            "result": "selected" if new_track_id is not None else "no_match",
            "candidate_track_ids": [int(row[4]) for row in tracks],
            "reference_used": reference_crop_bgr is not None,
            "vlm_called": len(llm_calls) > call_count_before,
            "artifacts": artifacts,
        }
        selection_events.append(event)
        _write_json(output_dir / "selection-events.json", selection_events)
        return new_track_id, selected_index

    try:
        frame_index = 0
        while frame_index < args.max_frames:
            ok, frame = capture.read()
            if not ok:
                break
            detections = detector.detect(frame, "person")
            tracks = tracker.update(tracker_input(detections), frame)

            if frame_index == args.selection_frame:
                crops = crop_tracks(frame, tracks)
                selected_id, selected_index = await attempt_selection(
                    "initial",
                    frame_index,
                    frame,
                    tracks,
                    None,
                    None,
                )
                initial_selected_id = selected_id
                cv2.imwrite(str(output_dir / "selection-source.jpg"), _numbered_source(frame, tracks))
                sheet = _contact_sheet(crops)
                if sheet is not None:
                    cv2.imwrite(str(output_dir / "selection-crops.jpg"), sheet)
                if selected_id is not None:
                    selection_result = "selected"
                    original_target_crop = crops[selected_index].copy()
                    cv2.imwrite(
                        str(output_dir / "selection" / "reference-target.jpg"),
                        original_target_crop,
                    )
                else:
                    selection_result = "no_match"

            target = selected_track(tracks, selected_id)
            if selected_id is not None and target is None:
                if missing_since is None:
                    missing_since = frame_index
                if original_target_crop is not None and reacquisition_due(
                    frame_index,
                    fps,
                    missing_since,
                    last_reacquisition_attempt,
                    args.reacquire_interval_s,
                ):
                    old_track_id = selected_id
                    last_reacquisition_attempt = frame_index
                    new_track_id, _ = await attempt_selection(
                        "reacquire",
                        frame_index,
                        frame,
                        tracks,
                        old_track_id,
                        original_target_crop,
                    )
                    if new_track_id is not None:
                        selected_id = new_track_id
                        target = selected_track(tracks, selected_id)
                        missing_since = None
            elif target is not None:
                missing_since = None
                last_reacquisition_attempt = None

            if selected_id is None:
                status = "NO TARGET SELECTED"
            elif target is None:
                status = f"WAITING FOR ID {selected_id}"
                target_missing_frames += 1
            else:
                status = f"FOLLOWING ID {selected_id}"
                target_visible_frames += 1

            writer.write(_draw_tracks(frame, tracks, selected_id, status))
            frame_records.append(
                {
                    "frame": frame_index,
                    "time_s": round(frame_index / fps, 6),
                    "tracks": [_track_dict(row) for row in tracks],
                    "selected_track_id": selected_id,
                    "target": _track_dict(target) if target is not None else None,
                    "status": status.lower().replace(" ", "_"),
                }
            )
            frame_index += 1
    finally:
        writer.release()
        capture.release()
        detector.shutdown()

    _write_json(output_dir / "tracks.json", frame_records)
    summary = {
        **base_summary,
        "status": "completed",
        "processed_frames": len(frame_records),
        "selection_frame": args.selection_frame,
        "selection_result": selection_result,
        "vlm_target_selection_call": any(
            call["stage"].startswith("person_selection_") for call in llm_calls
        ),
        "reacquisition_interval_s": args.reacquire_interval_s,
        "selection_events": len(selection_events),
        "reacquisition_attempts": sum(
            event["stage"] == "reacquire" for event in selection_events
        ),
        "successful_reacquisitions": sum(
            event["stage"] == "reacquire" and event["new_track_id"] is not None
            for event in selection_events
        ),
        "initial_selected_track_id": initial_selected_id,
        "selected_track_id": selected_id,
        "target_visible_frames": target_visible_frames,
        "target_missing_frames": target_missing_frames,
        "annotated_video": str(video_path),
        "track_space": "source_video_pixels_xyxy",
        "tracker": "NativeByteTracker",
        "detector": "YOLO-World",
    }
    _write_json(output_dir / "summary.json", summary)
    return summary


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, type=Path)
    parser.add_argument("--yolo-weights", required=True, type=Path)
    parser.add_argument("--model-path", required=True, type=Path)
    parser.add_argument("--instruction", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-frames", type=int, default=150)
    parser.add_argument("--selection-frame", type=int, default=0)
    parser.add_argument("--reacquire-interval-s", type=float, default=0.5)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--source-url", default="")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.max_frames <= 0:
        raise SystemExit("--max-frames must be positive")
    if args.selection_frame < 0 or args.selection_frame >= args.max_frames:
        raise SystemExit("--selection-frame must be within processed frames")
    if args.reacquire_interval_s <= 0:
        raise SystemExit("--reacquire-interval-s must be positive")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
