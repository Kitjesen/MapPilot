"""Dual-mode tour narration router and per-trip ledger (NarraGuide pattern)."""

from __future__ import annotations

import math
import uuid
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from decision.semantic_navigation.execution_critic import CriticAlert

_ROOM_LABELS_ZH: dict[str, str] = {
    "kitchen": "茶水间",
    "office": "办公区",
    "living_room": "休息室",
    "bedroom": "卧室",
    "bathroom": "洗手间",
    "dining": "餐厅",
    "corridor": "走廊",
    "qc_lab": "实验室",
    "electrical_room": "配电室",
    "loading_dock": "装卸区",
    "charging_bay": "充电区",
    "assembly_area": "装配区",
    "warehouse_racks": "货架区",
    "machining_bay": "加工区",
    "workbench_area": "工作台区",
    "exterior_yard": "室外广场",
    "reception": "前台大堂",
    "meeting_room": "会议室",
    "showroom": "机器人展厅",
    "design_studio": "硬件设计坊",
    "server_room": "机房",
    "noc": "运维指挥室",
    "mailroom": "文印收发室",
    "library": "阅览室",
}

_TIMELINE_TERMS = (
    "还在吗",
    "变化",
    "什么时候",
    "刚才",
    "昨天",
    "以前",
    "上次",
    "搬走",
    "empty",
    "changed",
    "still there",
    "before",
    "yesterday",
    "when",
)

_ANOMALY_TERMS = (
    "变化",
    "异常",
    "异动",
    "发生",
    "刚才",
    "惊奇",
    "change",
    "anomaly",
    "event",
    "surprise",
    "happened",
)

_OBJ_LABELS_ZH: dict[str, str] = {
    "cup": "杯子",
    "mug": "杯子",
    "chair": "椅子",
    "desk": "桌子",
    "table": "桌子",
    "sofa": "沙发",
    "monitor": "显示器",
    "bottle": "瓶子",
    "box": "箱子",
    "bench": "长椅",
    "workbench": "工作台",
    "shelf": "货架",
    "storage rack": "货架",
    "refrigerator": "冰箱",
    "fridge": "冰箱",
    "cabinet": "储物柜",
    "drawer": "抽屉",
    "door": "门",
    "microwave": "微波炉",
    "sink": "水槽",
    "doorway": "门口",
    "person": "人",
}


def room_name_zh(room: str) -> str:
    """Return a concise user-facing Chinese label for a canonical room name."""
    key = str(room or "").strip().lower()
    if not key or key == "unknown":
        return ""
    return _ROOM_LABELS_ZH.get(key, key)


def _object_name_zh(label: str) -> str:
    key = str(label or "").strip().lower()
    return _OBJ_LABELS_ZH.get(key, key or "物品")


@dataclass(frozen=True, slots=True)
class NarrationCue:
    """One grounded narration or escort pacing cue produced for the operator."""

    cue_id: str
    kind: str
    text: str
    entity_id: str
    position_xy: tuple[float, float]
    ts: float
    epistemic: str
    snapshot_id: str = ""
    priority: int = 1

    def to_dict(self) -> dict[str, Any]:
        return {
            "cue_id": self.cue_id,
            "kind": self.kind,
            "text": self.text,
            "entity_id": self.entity_id,
            "position_xy": [round(float(self.position_xy[0]), 3), round(float(self.position_xy[1]), 3)],
            "ts": float(self.ts),
            "epistemic": self.epistemic,
            "snapshot_id": self.snapshot_id,
            "priority": int(self.priority),
        }


@dataclass
class TourLedger:
    """Per-trip narration dedup, time/distance throttling, and QA suspension state."""

    trip_id: str = ""
    destination: str = ""
    started_ts: float = 0.0
    min_interval_s: float = 6.0
    min_move_m: float = 1.2
    last_emit_ts: float | None = None
    last_emit_xy: tuple[float, float] | None = None
    narrated_keys: set[tuple[str, str]] = field(default_factory=set)
    last_pacing_kind: str = ""
    last_room: str = ""
    qa_suspended: bool = False
    history: list[NarrationCue] = field(default_factory=list)

    def reset(self, trip_id: str, destination: str, started_ts: float) -> None:
        self.trip_id = str(trip_id)
        self.destination = str(destination)
        self.started_ts = float(started_ts)
        self.last_emit_ts = None
        self.last_emit_xy = None
        self.narrated_keys.clear()
        self.last_pacing_kind = ""
        self.last_room = ""
        self.qa_suspended = False
        self.history.clear()

    def can_emit(
        self,
        kind: str,
        entity_id: str,
        xy: tuple[float, float],
        ts: float,
        *,
        priority: int = 1,
    ) -> bool:
        """Apply QA suspension, trip dedup, and time+distance gates."""
        if self.qa_suspended and priority < 4:
            return False
        if kind in {"escort_wait", "escort_resume"}:
            return self.last_pacing_kind != kind
        if (kind, entity_id) in self.narrated_keys:
            return False
        if priority < 3 and self.last_emit_ts is not None:
            dt = float(ts) - self.last_emit_ts
            if dt < self.min_interval_s:
                return False
            if self.last_emit_xy is not None:
                moved = math.hypot(float(xy[0]) - self.last_emit_xy[0], float(xy[1]) - self.last_emit_xy[1])
                if moved < self.min_move_m:
                    return False
        return True

    def record(self, cue: NarrationCue) -> None:
        """Commit an emitted cue to the trip ledger."""
        self.history.append(cue)
        if cue.kind in {"escort_wait", "escort_resume"}:
            self.last_pacing_kind = cue.kind
        else:
            self.narrated_keys.add((cue.kind, cue.entity_id))
        self.last_emit_ts = float(cue.ts)
        self.last_emit_xy = (float(cue.position_xy[0]), float(cue.position_xy[1]))

    def suspend_for_qa(self) -> None:
        self.qa_suspended = True

    def resume_after_qa(self) -> None:
        self.qa_suspended = False


class NarrationRouter:
    """Routes proactive tour events and reactive mid-tour QA through one ledger."""

    def __init__(
        self,
        emit_fn: Callable[[NarrationCue], None] | None = None,
        *,
        min_interval_s: float = 6.0,
        min_move_m: float = 1.2,
    ) -> None:
        self._emit_fn = emit_fn
        self.ledger = TourLedger(min_interval_s=float(min_interval_s), min_move_m=float(min_move_m))

    def start_trip(self, trip_id: str, destination: str, ts: float) -> None:
        self.ledger.reset(trip_id, destination, ts)

    def _emit(
        self,
        kind: str,
        text: str,
        entity_id: str,
        xy: tuple[float, float],
        ts: float,
        *,
        epistemic: str,
        snapshot_id: str = "",
        priority: int = 1,
    ) -> NarrationCue | None:
        clean_text = str(text or "").strip()
        if not clean_text:
            return None
        if not self.ledger.can_emit(kind, entity_id, xy, ts, priority=priority):
            return None
        cue = NarrationCue(
            cue_id=f"cue-{uuid.uuid4().hex[:10]}",
            kind=kind,
            text=clean_text,
            entity_id=str(entity_id),
            position_xy=(float(xy[0]), float(xy[1])),
            ts=float(ts),
            epistemic=epistemic,
            snapshot_id=str(snapshot_id or ""),
            priority=int(priority),
        )
        self.ledger.record(cue)
        if self._emit_fn is not None:
            self._emit_fn(cue)
        return cue

    def on_step(
        self,
        robot_xy: tuple[float, float],
        ts: float,
        *,
        memory: Any | None = None,
        current_room: str = "",
        recent_reviews: Sequence[dict[str, Any]] = (),
        destination_id: str = "",
    ) -> list[NarrationCue]:
        """Evaluate room transitions, nearby memory changes, and landmark proximity."""
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        emitted: list[NarrationCue] = []

        # 1. Room or named-place transition.
        room_key = str(current_room or "").strip().lower()
        place_id = ""
        place_name = ""
        if memory is not None and callable(getattr(memory, "place_at", None)):
            place = memory.place_at(rx, ry)
            if isinstance(place, dict):
                place_id = str(place.get("place_id") or "")
                place_name = str(place.get("name") or "")
                if not room_key or room_key == "unknown":
                    room_key = str(place.get("room_label") or "").strip().lower()
        display_room = room_name_zh(room_key) or (place_name if place_name and place_name != "unknown" else "")
        room_entity = display_room or place_id or room_key
        if display_room and room_entity and room_entity != self.ledger.last_room:
            cue = self._emit(
                "room_enter",
                f"已进入{display_room}。",
                room_entity,
                (rx, ry),
                ts,
                epistemic="observed",
                priority=2,
            )
            if cue is not None:
                self.ledger.last_room = room_entity
                emitted.append(cue)

        # 2. Memory-change events from recent reviews (strict epistemic wording).
        for rev in recent_reviews:
            state = str(rev.get("state") or "")
            site = str(rev.get("site") or "")
            if not site or state not in {"clear", "appearance_changed", "blocked"}:
                continue
            label_zh = _object_name_zh(str(rev.get("label") or ""))
            if state == "clear":
                msg = f"之前这里的{label_zh}已不在原位。"
                epistemic = "observed"
            elif state == "appearance_changed":
                msg = f"这里{label_zh}外观有变化，需靠近确认。"
                epistemic = "uncertain"
            else:
                msg = "前方旧位置被遮挡，暂无法确认。"
                epistemic = "uncertain"
            cue = self._emit(
                "memory_change",
                msg,
                f"{site}:{state}",
                (rx, ry),
                ts,
                epistemic=epistemic,
                snapshot_id=str(rev.get("snapshot_id") or ""),
                priority=2,
            )
            if cue is not None:
                emitted.append(cue)

        # 3. Nearby historical or changed sites within 2.8 m.
        if memory is not None and not emitted and callable(getattr(memory, "_site_events", None)):
            try:
                grouped = memory._site_events()
            except Exception:
                grouped = {}
            for site, events in grouped.items():
                if not events or site == destination_id:
                    continue
                latest = events[-1]
                pos = latest.position
                if math.hypot(float(pos[0]) - rx, float(pos[1]) - ry) > 2.8:
                    continue
                label_zh = _object_name_zh(latest.label)
                if latest.state == "clear":
                    msg = f"这里之前记录的{label_zh}已不在原位。"
                    epistemic = "observed"
                    kind = "memory_change"
                elif latest.state == "appearance_changed":
                    msg = f"这里的{label_zh}外观有变化，需靠近确认。"
                    epistemic = "uncertain"
                    kind = "memory_change"
                elif latest.state == "blocked":
                    msg = "前方旧位置被遮挡，暂无法确认。"
                    epistemic = "uncertain"
                    kind = "memory_change"
                else:
                    msg = f"之前这里看到过{label_zh}，靠近再确认。"
                    epistemic = "historical"
                    kind = "landmark_near"
                cue = self._emit(
                    kind,
                    msg,
                    site,
                    (rx, ry),
                    ts,
                    epistemic=epistemic,
                    snapshot_id=str(latest.snapshot_id or ""),
                    priority=1,
                )
                if cue is not None:
                    emitted.append(cue)
                    break

        # 4. Nearby confirmed landmarks within 2.2 m (excluding destination).
        if memory is not None and not emitted:
            for node in getattr(memory, "nodes", ()):
                if not getattr(node, "confirmed", False):
                    continue
                lbl = str(getattr(node, "label", "") or "")
                if not lbl or lbl == "doorway":
                    continue
                node_id = str(getattr(node, "site", "") or f"{lbl}:{node.x:.1f}:{node.y:.1f}")
                if node_id == destination_id or lbl == destination_id:
                    continue
                if math.hypot(float(node.x) - rx, float(node.y) - ry) > 2.2:
                    continue
                cue = self._emit(
                    "landmark_near",
                    f"旁边是{_object_name_zh(lbl)}。",
                    node_id,
                    (rx, ry),
                    ts,
                    epistemic="observed",
                    priority=1,
                )
                if cue is not None:
                    emitted.append(cue)
                    break

        return emitted

    def emit_pacing(
        self,
        kind: str,
        text: str,
        *,
        robot_xy: tuple[float, float],
        ts: float,
    ) -> NarrationCue | None:
        """Emit escort wait/resume cues (priority 3)."""
        default_text = "我在这里等你。" if kind == "escort_wait" else "继续前进。"
        return self._emit(
            kind,
            text or default_text,
            kind,
            robot_xy,
            ts,
            epistemic="observed",
            priority=3,
        )

    def emit_arrival(
        self,
        destination: str,
        *,
        confirmed: bool,
        robot_xy: tuple[float, float],
        ts: float,
        snapshot_id: str = "",
    ) -> NarrationCue | None:
        """Emit arrival announcement (priority 4, bypasses QA pause)."""
        dest = room_name_zh(destination) or str(destination or "目的地")
        text = f"已到达{dest}。" if confirmed else f"已到达{dest}附近，请确认。"
        return self._emit(
            "arrival",
            text,
            dest,
            robot_xy,
            ts,
            epistemic="observed" if confirmed else "uncertain",
            snapshot_id=snapshot_id,
            priority=4,
        )

    def emit_critic(
        self,
        alert: CriticAlert,
        *,
        robot_xy: tuple[float, float],
        ts: float,
    ) -> NarrationCue | None:
        """Emit a brief advisory cue for a geometric execution anomaly."""
        hints = {
            "target_passed": "目标可能已到身后，准备重新核对。",
            "target_receding": "距离目标变远，正在调整路线。",
            "entrance_passed": "可能错过门口，正在重新核对。",
            "loop_suspected": "附近似曾经过，检查是否绕路。",
            "climb_stalled": "高度未明显变化，请留意台阶。",
            "climb_contradicted": "高度变化与预期相反，需重新确认。",
        }
        msg = hints.get(alert.kind, "路线出现偏差，正在核对。")
        entity = f"{alert.kind}:{alert.entity_id or 'route'}"
        return self._emit(
            "critic_hint",
            msg,
            entity,
            robot_xy,
            ts,
            epistemic="uncertain",
            priority=2,
        )

    def answer_reactive_qa(
        self,
        question: str,
        *,
        memory: Any | None,
        visible_labels: Sequence[str] = (),
    ) -> dict[str, Any]:
        """Suspend proactive narration briefly, answer read-only, then resume."""
        self.ledger.suspend_for_qa()
        try:
            q = str(question or "").strip()
            q_low = q.lower()
            is_timeline = any(term in q_low for term in _TIMELINE_TERMS)
            is_anomaly = any(term in q_low for term in _ANOMALY_TERMS)
            recall: dict[str, Any] = {"views": [], "evidence": []}
            places: list[dict[str, Any]] = []
            relations: list[dict[str, Any]] = []
            events: list[dict[str, Any]] = []
            if memory is not None:
                if callable(getattr(memory, "recall", None)):
                    try:
                        recall = memory.recall(q, timeline=is_timeline, relations=True)
                    except Exception:
                        recall = {"views": [], "evidence": []}
                if callable(getattr(memory, "query_places", None)):
                    try:
                        places = list(memory.query_places(q, limit=4))
                    except Exception:
                        places = []
                if callable(getattr(memory, "query_relations", None)):
                    try:
                        relations = list(recall.get("relations") or memory.query_relations(label=""))
                    except Exception:
                        relations = []
                if callable(getattr(memory, "query_events", None)):
                    try:
                        events = list(memory.query_events(min_surprise=0.0, limit=3))
                    except Exception:
                        events = []

            evidence = list(recall.get("evidence") or ())
            if is_anomaly and events:
                top_ev = events[0]
                loc = room_name_zh(str(top_ev.get("room_label") or "")) or str(top_ev.get("place_id") or "当前区域")
                added = [str(x) for x in (top_ev.get("labels_added") or ())]
                removed = [str(x) for x in (top_ev.get("labels_removed") or ())]
                bits: list[str] = []
                if added:
                    bits.append("新增 " + "、".join(_object_name_zh(x) for x in added[:3]))
                if removed:
                    bits.append("消失 " + "、".join(_object_name_zh(x) for x in removed[:3]))
                detail = "；".join(bits) if bits else str(top_ev.get("summary") or "画面分布发生明显变化")
                answer = f"刚才在{loc}记录到一次场景变化（{detail}）。"
            elif evidence:
                row = evidence[0]
                state = str(row.get("state") or "unknown")
                lbl_zh = _object_name_zh(str(row.get("label") or ""))
                if state == "clear":
                    answer = f"记录显示原位置的{lbl_zh}已空出，当前不能确定去向。"
                elif state == "blocked":
                    answer = f"最近一次查看{lbl_zh}时被遮挡，证据不足。"
                elif state == "appearance_changed":
                    answer = f"原位置的{lbl_zh}外观有变化，需要靠近再确认。"
                else:
                    answer = f"此前记录过{lbl_zh}，当前是否仍在需要现场确认。"
            elif places:
                top = places[0]
                p_name = str(top.get("name") or "") or room_name_zh(str(top.get("room_label") or "")) or "该区域"
                pz = float(top.get("z", 0.0) or 0.0)
                elev = f"（高程 {pz:+.2f} m）" if abs(pz) >= 0.05 else ""
                if str(top.get("source") or "") == "map_poi":
                    answer = f"地图标注中有{p_name}{elev}的位置，当前现场情况需到场确认。"
                else:
                    answer = f"记忆中有{p_name}{elev}的位置记录，历史记录不代表当前实况。"
            elif visible_labels:
                names = "、".join(_object_name_zh(lbl) for lbl in list(visible_labels)[:4])
                answer = f"当前视野看到：{names}。"
            else:
                answer = "暂时没有相关记忆记录。"

            return {
                "answer": answer,
                "evidence": evidence,
                "events": events,
                "views": list(recall.get("views") or ()),
                "places": places,
                "relations": relations,
                "active_task_preserved": True,
            }
        finally:
            self.ledger.resume_after_qa()

    def on_trajectory_cue(
        self,
        action_or_marker: Mapping[str, Any],
        robot_xy: tuple[float, float],
        ts: float,
    ) -> NarrationCue | None:
        """Emit concise grounded cues for interactive actions, aborts, and S-curve bypasses."""
        kind = str(action_or_marker.get("kind") or "")
        mode = str(action_or_marker.get("mode") or "")
        state = str(action_or_marker.get("state") or "")
        reason = str(action_or_marker.get("reason") or "")
        shape = str(action_or_marker.get("shape") or "")
        label = str(action_or_marker.get("label") or "").strip().lower()
        node_id = str(action_or_marker.get("node_id") or action_or_marker.get("marker") or "")

        text = ""
        cue_kind = "trajectory_cue"
        epistemic = "observed"
        priority = 2
        if kind == "UNLOCK_ROUTE" or (mode == "interact" and label == "door"):
            text = "前方门体半掩，尝试轻推通过。"
            cue_kind = "interact_door"
        elif kind == "PUSH_CLUTTER" or mode == "interact":
            text = "前方有可移杂物，轻推让出通道。"
            cue_kind = "interact_clutter"
        elif kind == "REVEAL_CONTAINER":
            text = f"目标可能在{_object_name_zh(label)}内，请协助打开。"
            cue_kind = "reveal_container"
            epistemic = "uncertain"
        elif state == "immovable" or reason == "immovable_abort":
            text = "前方障碍无法推动，改为绕行。"
            cue_kind = "immovable_abort"
        elif shape == "s_curve":
            text = "前方绕过障碍后继续前进。"
            cue_kind = "scurve_bypass"
            priority = 1
        else:
            return None

        entity_id = f"{cue_kind}:{node_id}" if node_id else cue_kind
        return self._emit(
            cue_kind,
            text,
            entity_id,
            robot_xy,
            ts,
            epistemic=epistemic,
            priority=priority,
        )
