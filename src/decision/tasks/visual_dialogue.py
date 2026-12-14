"""Resolve short replies against one photographed scene in the current conversation."""

from __future__ import annotations

import json
import re
import unicodedata
from dataclasses import dataclass
from datetime import datetime, timedelta
from itertools import pairwise
from typing import Any

from decision.semantic_navigation.scene_memory import (
    _TARGET_SYNONYMS,
    FrameObject,
    OnlineSceneMemory,
    ViewSnapshot,
    _label_matches_query,
    _query_colour,
)
from decision.tasks.sdk_agent import TurnResult

_NAMES_ZH = {
    alias: next((word for word in aliases if not word.isascii()), key)
    for aliases, key in _TARGET_SYNONYMS
    for alias in aliases
}
_TABLES = ("table", "desk", "side table", "workbench", "dining table")
_COLOURS = {"red": "红色", "blue": "蓝色", "green": "绿色"}
_VISIT = re.compile(
    r"(?:请|麻烦你)?(?:再?帮我)?(?:再?(?:过去|去|到现场)再?(?:看看|看一下|看一看|确认一下|核对一下)|"
    r"再?(?:去)?(?:找找|找一下|找一找|找))(?:它|那只|那个)?(?:吧)?$"
)
_SELECTION = re.compile(
    r"(?:对(?:的)?|没错|嗯)?(?:我说的是|就是|是|选|要)?(?:刚才|刚刚|照片里)?(?:的)?"
    r"那?(?P<which>最?左边|最?右边|左侧|右侧|中间|另外?一|[红蓝绿]色?)?"
    r"(?:的)?(?:那|这)?(?:个|只|件|台|把|瓶|张|本|款|辆|它|的)?"
)


@dataclass
class VisualTurn:
    focus: dict[str, Any] | None
    text: str = ""
    choices: list[str] | None = None
    visit: bool = False

    @property
    def kind(self) -> str:
        return "reply" if self.focus and self.focus["site"] else "clarification"


def photo_focus(
    memory: OnlineSceneMemory, view: ViewSnapshot, target: str, site: str = "",
) -> dict[str, Any]:
    _, map_id, epoch = memory.map_context or ("", "", 0)
    return {
        "map_id": map_id, "map_content_epoch": epoch, "session_id": view.session_id,
        "ts": view.ts, "sequence": view.sequence, "snapshot_id": view.snapshot_id, "target": target, "site": site,
    }


def quoted_focus(memory: OnlineSceneMemory, quoted: str) -> dict | None:
    """Read a single Web selection, not a pair comparison or an instruction from the quote."""
    match = re.search(r"\nsnapshot_id=(snap_\d+)，site=([^，\n]+)，ts=(\d+(?:\.\d+)?)$", quoted)
    if not match:
        return None
    sid, site, ts = match.groups()
    view = memory.get_snapshot(sid)
    if view and view.ts == float(ts):
        obj = next((o for o in view.regions if o.site == site and o.box), None)
        if obj:
            return photo_focus(memory, view, obj.target.label, site)
    return {}


def recalled_focus(memory: OnlineSceneMemory, page: dict) -> dict | None:
    """A single displayed photo supplies the scene for a reply. A ranked list does not."""
    views = page.get("views", [])
    if len(views) != 1 or page.get("candidates"):
        return None
    detail = page.get("detail", {})
    target = page.get("query") or detail.get("label")
    if not target or not (detail or views[0].get("subjects")):
        return None
    view = memory.get_snapshot(views[0]["snapshot_id"])
    return photo_focus(memory, view, target, detail.get("site", "")) if view else None


def _choose_region(
    subjects: list[FrameObject], which: str, previous: str,
) -> tuple[FrameObject | None, list[str]]:
    # Sides belong to this photograph, never to the robot or map frame.
    subjects.sort(key=lambda obj: obj.box or ())
    boxes = [obj.box for obj in subjects if obj.box]
    separated = len(boxes) > 1 and all(a[2] <= b[0] for a, b in pairwise(boxes))
    options = []
    if separated and len(subjects) in {2, 3}:
        options = ["左边那只", "右边那只"]
        if len(subjects) == 3:
            options.insert(1, "中间那只")
    elif 2 <= len(subjects) <= 4:
        colours = [_COLOURS.get(o.colour, "") for o in subjects]
        if all(colours) and len(set(colours)) == len(subjects):
            options = [c + "那只" for c in colours]
    if which.startswith("另"):
        matches = [o for o in subjects if previous and o.site != previous]
    elif which and which[0] in "红蓝绿":
        matches = [o for o in subjects if _COLOURS.get(o.colour, "").startswith(which)]
    elif which:
        if separated and (len(subjects) == 2 or which.startswith("最") or len(subjects) == 3):
            if "左" in which:
                return subjects[0], options
            if "右" in which:
                return subjects[-1], options
            if len(subjects) == 3 and which == "中间":
                return subjects[1], options
        return None, options
    else:
        matches = [o for o in subjects if not previous or o.site == previous]
    return (matches[0] if len(matches) == 1 else None), options


def resolve_turn(
    memory: OnlineSceneMemory, text: str, previous: dict | None,
) -> VisualTurn | None:
    """Handle a short pointing exchange. Leave open-ended requests to the conversation model."""
    phrase = re.sub(r"[\s，。！？,.!?、]+", "", unicodedata.normalize("NFKC", text))
    reject_match = re.match(r"^不是(?:那个|这个|那只|这只|它)", phrase)
    rejected = bool(reject_match)
    if reject_match:
        phrase = phrase[reject_match.end():]
    if not phrase and not (rejected and previous):
        return None
    visit = _VISIT.search(phrase)
    subject = phrase[:visit.start()] if visit else phrase
    asking_now = re.search(r"(?:现在)?还在(?:那[里儿]|原[地位])?吗$", subject)
    if asking_now:
        subject = subject[:asking_now.start()]
    subject = subject.removesuffix("呢")
    if previous:
        subject = re.sub(r"^(刚才|刚刚|上次)(?:桌子?上|架子?上)的?(?=(?:这|那)[只个件]$)", "", subject)
    reply = _SELECTION.fullmatch(subject)
    cue = (reply["which"] or "") if reply else ""
    # A plain yes to an unrelated question must stay in the ordinary dialogue.
    if previous == {}:
        return VisualTurn(None, "这张照片已经无法核对了，能重新指一下是哪一件吗？")
    if reply and not previous and not cue:
        return None
    selected = ""
    supports: tuple[str, ...] = ()
    on_surface: set[str] = set()
    when = ""
    if reply and previous:
        view = memory.get_snapshot(previous["snapshot_id"])
        target = previous["target"]
        previous = previous.copy()
        excluded = previous.pop("excluded_site", "")
        if view is None or photo_focus(memory, view, target, previous["site"]) != previous:
            return VisualTurn(None, "这张照片在当前地图里已经无法核对了。能重新指一下是哪一件吗？")
        if rejected or cue.startswith(("另", "红", "蓝", "绿")):
            # Corrections may refer to a different colour in the same original photo.
            stripped = re.sub(r"\b(?:red|green|blue)\b|[红绿蓝](?:色的?)?", "", target, flags=re.I).strip()
            target = stripped if stripped in _NAMES_ZH else _NAMES_ZH.get(target, stripped or target)
        selected = previous["site"] or excluded
        if not cue and (rejected or excluded):
            pending = photo_focus(memory, view, target)
            pending["excluded_site"] = selected
            return VisualTurn(pending, "我先不按刚才那一件找。你说的是哪一件？")
    elif reply:
        return VisualTurn(None, "你指的是哪件物品？可以说说它的样子，或者在照片里点一下。")
    else:
        mention = re.fullmatch(
            r"我?(刚才|刚刚|昨天|上次)(?:看到|见到|拍到)?的?(桌子?上|架子?上)?的?"
            r"(左边|右边|中间)?的?(?:那|这)(?:个|只|件|台|把|瓶|张|本|款|辆)([\u4e00-\u9fffA-Za-z]{0,16})",
            subject,
        )
        if not mention:
            return None
        when, surface, direction, target = mention.groups()
        cue = direction or ""
        if not target:
            return VisualTurn(None, "你说的是哪件东西？可以说一下名字，或者在照片上点一下。")
        if surface:
            supports = _TABLES if surface.startswith("桌") else ("shelf", "storage rack")
        since = as_of = None
        if when == "昨天":
            today = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0)
            since = (today - timedelta(days=1)).timestamp()
            as_of = (today - timedelta(microseconds=1)).timestamp()
        view, on_surface = memory.latest_sighting(target, since=since, as_of=as_of, supports=supports)
        if view is None:
            return VisualTurn(None, f"我没找到{when}能认出{target}的照片。还记得它的颜色或附近有什么吗？")

    colour = _query_colour(target)
    subjects = [
        obj for obj in view.regions
        if obj.box and obj.site and _label_matches_query(obj.target.label, target)
        and (not colour or obj.colour == colour) and (not on_surface or obj.site in on_surface)
    ]
    obj, options = _choose_region(subjects, cue, selected)
    focus = photo_focus(memory, view, target, obj.site if obj else "")
    if not obj:
        if options:
            question = f"你指的是照片里{'、'.join(options[:-1])}，还是{options[-1]}？"
            return VisualTurn(focus, question, options)
        return VisualTurn(focus, "我还分不清你指的是哪一件。可以在照片上点一下，或告诉我它的颜色吗？")

    name = _NAMES_ZH.get(target.lower(), target) if target.isascii() else target
    if not colour:
        name = _COLOURS.get(obj.colour, "") + name
    if asking_now:
        latest = next((p for p in memory.location_history(target) if p["site"] == obj.site), None)
        state = latest["state"] if latest else ""
        status = {
            "clear": "后来再看时，原位置已经空了。",
            "appearance_changed": "原位置后来出现了外观变化。",
            "blocked": "后来视线被挡住了。",
            "partial": "后来只看清了原位置的一部分。",
        }.get(state, "")
        prefix = f"{when}的" if when else "这张"
        return VisualTurn(focus, f"{prefix}照片里能看到{name}。{status}它现在是否还在那里，需要再看一次才能确定。")
    if supports and not on_surface:
        return VisualTurn(focus, f"照片里有{name}，但我还不能从记录确认它放在哪儿。")
    if visit and "?" not in text and "？" not in text:
        noun = re.sub(r"^[红绿蓝](?:色的?)?", "", target)
        if reply or noun.lower() in _NAMES_ZH or target.lower() in _NAMES_ZH:
            return VisualTurn(focus, visit=True)
    side = ""
    if options and options[0].startswith("左"):
        side = options[subjects.index(obj)][:2] + "的"
    return VisualTurn(focus, f"明白了，你指的是照片里{side}{name}。")


async def respond(turn: VisualTurn, invoke_tool: Any) -> TurnResult:
    focus = turn.focus
    if not focus:
        return TurnResult("clarification", turn.text, [])
    target, sid, site = focus["target"], focus["snapshot_id"], focus["site"]
    if not turn.visit:
        photo: dict[str, Any] = {"text": target, "snapshot_id": sid}
        if site:
            photo.update(site=site, detail=True)
        await invoke_tool("query_memory", photo, "point")
        return TurnResult(turn.kind, turn.text, [], choices=turn.choices)
    reference = {"snapshot_id": sid, "site": site}
    plan = await invoke_tool("plan_search", {"target": target, **reference}, "check")
    if "error" in plan:
        return TurnResult("clarification", "原来的照片已经无法核对了，能重新指一下吗？", [])
    step = plan["decision"]
    if step["tool"] == "ask_user":
        return TurnResult("clarification", step["arguments"]["question"], [], choices=step["arguments"].get("options"))
    args = step["arguments"] if step["tool"] == "find_object" else {"target": target, "reference": reference}
    result = await invoke_tool("find_object", args, "visit")
    if isinstance(result, str) and result.startswith("{"):
        result = json.loads(result)
    if not isinstance(result, dict):
        return TurnResult("failed", "现在无法启动现场复核。", [], "navigation_unavailable")
    if result.get("success") and result.get("confirmed_target"):
        live = result.get("last_observation")
        if isinstance(live, dict) and live.get("snapshot_id"):
            photo = {"text": target, "snapshot_id": live["snapshot_id"]}
            if live.get("site"):
                photo.update(site=live["site"], detail=True)
            await invoke_tool("query_memory", photo, "confirmed")
        name = _NAMES_ZH.get(target.lower(), target) if target.isascii() else target
        return TurnResult("task_complete", f"我到现场看过了。两次观察都和你选的{name}相符。", [])
    reason = result.get("state") or result.get("reason") or "target_unconfirmed"
    explanation = {
        "REFERENCE_VISION_UNAVAILABLE": "当前视觉模型还不能比对两张照片，我没有出发。",
        "MEMORY_REFERENCE_UNAVAILABLE": "原照片里的目标已无法读取，我没有出发。",
        "TARGET_MISMATCH": "现场看到的物品和你选的那件不符。",
        "TARGET_UNCONFIRMED": "现场看到了相似的物品，但还分不清是不是你选的那件。",
    }.get(reason, "这次还没能在现场确认你选的物品。")
    return TurnResult("failed", explanation, [], reason)
