"""Retrospective open-vocabulary prevalence field from censored observations (ECROM)."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

_SYNONYM_GROUPS: tuple[tuple[str, ...], ...] = (
    ("cup", "mug", "teacup", "tumbler", "杯子", "杯", "马克杯", "水杯"),
    ("bottle", "flask", "thermos", "vacuum_flask", "瓶", "瓶子", "水瓶", "保温杯"),
    ("laptop", "notebook", "computer", "pc", "macbook", "笔记本", "笔记本电脑", "电脑"),
    ("monitor", "screen", "display", "显示器", "屏幕"),
    ("chair", "armchair", "stool", "seat", "椅子", "座椅"),
    ("desk", "table", "workbench", "counter", "桌子", "桌", "工位", "工作台", "吧台"),
    ("sofa", "couch", "沙发"),
    ("box", "crate", "carton", "package", "parcel_box", "plastic_crate", "箱子", "纸箱", "快递纸箱", "周转箱"),
    ("bag", "backpack", "tote", "包", "背包", "双肩包"),
    ("keycard", "badge", "card", "keys", "key", "工牌", "门禁卡", "钥匙"),
    ("coffee", "coffee_cart", "espresso", "kettle", "electric_kettle", "咖啡", "咖啡餐车", "咖啡机", "水壶", "电热水壶", "热水壶"),
    ("book", "book_set", "books", "binder", "folder", "clipboard", "书", "书籍", "文件夹", "活页本"),
    ("tea_set", "tea set", "茶具"),
    ("first_aid_kit", "first aid kit", "medical_kit", "急救箱"),
    ("fire_extinguisher", "fire extinguisher", "灭火器"),
    ("fire_alarm", "fire alarm", "火灾报警器"),
    ("tool_chest", "toolbox", "tool_cart", "工具柜", "手提工具箱", "移动工具车"),
    ("screwdrivers", "screwdriver", "螺丝刀"),
    ("multimeter", "万用表"),
    ("microscope", "显微镜"),
    ("cable_reel", "cable reel", "绕线盘"),
    ("power_box", "power box", "配电箱"),
    ("hand_truck", "storage_cart", "手推车", "物料推车"),
    ("traffic_cone", "cone", "安全锥桶", "锥桶"),
    ("wet_floor_sign", "wet floor sign", "小心地滑牌"),
    ("hard_hat", "helmet", "安全帽"),
    ("desk_lamp", "lamp", "台灯"),
    ("wall_clock", "clock", "挂钟"),
    ("waste_bin", "trash_can", "bin", "垃圾桶"),
    ("vase", "花瓶"),
    ("chalkboard", "blackboard", "黑板立牌", "黑板"),
    ("security_camera", "cctv", "安防摄像头", "摄像头"),
    ("stapler", "stationery", "订书机", "文具"),
)

_TOKEN_SYNONYMS: dict[str, str] = {}
for _group in _SYNONYM_GROUPS:
    _canon = _group[0]
    for _tok in _group:
        _TOKEN_SYNONYMS[_tok] = _canon


def _norm_concept(raw: str) -> str:
    text = str(raw or "").strip().lower()
    if not text:
        return ""
    if text in _TOKEN_SYNONYMS:
        return _TOKEN_SYNONYMS[text]
    for tok in re.findall(r"[a-z0-9_]+|[\u4e00-\u9fff]+", text):
        if tok in _TOKEN_SYNONYMS:
            return _TOKEN_SYNONYMS[tok]
    return text


def _concept_tokens(raw: str) -> set[str]:
    text = str(raw or "").strip().lower()
    tokens: set[str] = set()
    for tok in re.findall(r"[a-z0-9_]+|[\u4e00-\u9fff]{1,}", text):
        tokens.add(_TOKEN_SYNONYMS.get(tok, tok))
    canon = _norm_concept(text)
    if canon:
        tokens.add(canon)
    return tokens


@dataclass(slots=True)
class ZoneConceptStats:
    """Observation-opportunity-aware Beta counts for one `(zone_id, concept)` pair."""

    zone_id: str
    concept: str
    room_label: str = "unknown"
    obs_weight: float = 0.0
    pos_weight: float = 0.0
    clear_weight: float = 0.0
    last_obs_ts: float = 0.0
    last_pos_ts: float = 0.0

    def to_row(self) -> dict[str, Any]:
        return {
            "zone_id": self.zone_id,
            "concept": self.concept,
            "room_label": self.room_label,
            "obs_weight": float(self.obs_weight),
            "pos_weight": float(self.pos_weight),
            "clear_weight": float(self.clear_weight),
            "last_obs_ts": float(self.last_obs_ts),
            "last_pos_ts": float(self.last_pos_ts),
        }

    @classmethod
    def from_row(cls, row: Mapping[str, Any]) -> ZoneConceptStats:
        return cls(
            zone_id=str(row["zone_id"]),
            concept=str(row["concept"]),
            room_label=str(row.get("room_label") or "unknown"),
            obs_weight=max(0.0, float(row.get("obs_weight", 0.0))),
            pos_weight=max(0.0, float(row.get("pos_weight", 0.0))),
            clear_weight=max(0.0, float(row.get("clear_weight", 0.0))),
            last_obs_ts=float(row.get("last_obs_ts", 0.0)),
            last_pos_ts=float(row.get("last_pos_ts", 0.0)),
        )


class RetrospectivePrevalenceField:
    """Probabilistic object-prevalence inference from uneven censored observations."""

    def __init__(self) -> None:
        self._zone_obs: dict[str, dict[str, Any]] = {}
        self._stats: dict[tuple[str, str], ZoneConceptStats] = {}
        self._observation_events: int = 0

    def clear(self) -> None:
        self._zone_obs.clear()
        self._stats.clear()
        self._observation_events = 0

    def observation_count(self) -> int:
        """Return count of recorded observation updates across zones."""
        if self._observation_events > 0:
            return int(self._observation_events)
        return int(round(sum(float(z.get("obs_weight", 0.0)) for z in self._zone_obs.values())))

    def swept_empty_zones(
        self,
        query_concept: str,
        *,
        now_ts: float,
        min_obs_weight: float = 2.0,
    ) -> list[str]:
        """Return zone IDs thoroughly observed without detecting ``query_concept``."""
        swept: list[str] = []
        for zid, zinfo in self._zone_obs.items():
            req_w = float(min_obs_weight)
            if str(zinfo.get("room_label") or "unknown") == "unknown":
                req_w = max(req_w, 3.0)
            stats = self.predict_prevalence(zid, query_concept, now_ts=now_ts)
            if stats["observed_weight"] >= req_w and stats["positive_weight"] <= 0.05:
                swept.append(zid)
        return swept

    def record_observation(
        self,
        zone_id: str,
        room_label: str,
        observed_labels: Sequence[str],
        *,
        ts: float,
        coverage: float = 1.0,
        cleared_labels: Sequence[str] = (),
    ) -> list[dict[str, Any]]:
        """Update zone exposure mass and per-concept detections or explicit clearances."""
        zid = str(zone_id or "").strip()
        if not zid:
            return []
        cov = max(0.05, min(1.0, float(coverage)))
        eff_ts = float(ts)
        room = str(room_label or "unknown").strip().lower() or "unknown"
        self._observation_events += 1

        zinfo = self._zone_obs.get(zid)
        if zinfo is None:
            zinfo = {"room_label": room, "obs_weight": cov, "last_obs_ts": eff_ts}
            self._zone_obs[zid] = zinfo
        else:
            zinfo["obs_weight"] = float(zinfo["obs_weight"]) + cov
            zinfo["last_obs_ts"] = max(float(zinfo["last_obs_ts"]), eff_ts)
            if room != "unknown":
                zinfo["room_label"] = room

        pos_concepts = {_norm_concept(lbl) for lbl in observed_labels if _norm_concept(lbl)}
        clr_concepts = {_norm_concept(lbl) for lbl in cleared_labels if _norm_concept(lbl)} - pos_concepts
        touched: list[dict[str, Any]] = []

        zone_stat = self._stats.get((zid, "__zone__"))
        if zone_stat is None:
            zone_stat = ZoneConceptStats(zid, "__zone__", room_label=room)
            self._stats[(zid, "__zone__")] = zone_stat
        zone_stat.obs_weight += cov
        zone_stat.last_obs_ts = max(zone_stat.last_obs_ts, eff_ts)
        if room != "unknown":
            zone_stat.room_label = room
        touched.append(zone_stat.to_row())

        for concept in pos_concepts:
            st = self._stats.get((zid, concept))
            if st is None:
                st = ZoneConceptStats(
                    zid,
                    concept,
                    room_label=room,
                    obs_weight=float(zinfo["obs_weight"]),
                    pos_weight=cov,
                    last_obs_ts=eff_ts,
                    last_pos_ts=eff_ts,
                )
                self._stats[(zid, concept)] = st
            else:
                st.obs_weight = max(st.obs_weight + cov, float(zinfo["obs_weight"]))
                st.pos_weight += cov
                st.last_obs_ts = max(st.last_obs_ts, eff_ts)
                st.last_pos_ts = max(st.last_pos_ts, eff_ts)
                if room != "unknown":
                    st.room_label = room
            touched.append(st.to_row())

        for concept in clr_concepts:
            st = self._stats.get((zid, concept))
            if st is None:
                st = ZoneConceptStats(
                    zid,
                    concept,
                    room_label=room,
                    obs_weight=float(zinfo["obs_weight"]),
                    clear_weight=cov,
                    last_obs_ts=eff_ts,
                )
                self._stats[(zid, concept)] = st
            else:
                st.obs_weight = max(st.obs_weight + cov, float(zinfo["obs_weight"]))
                st.clear_weight += cov
                st.last_obs_ts = max(st.last_obs_ts, eff_ts)
            touched.append(st.to_row())

        # Any previously recorded concept not seen in this zone accumulates negative exposure.
        for (k_zid, k_concept), st in self._stats.items():
            if k_zid != zid or k_concept in pos_concepts or k_concept in clr_concepts or k_concept == "__zone__":
                continue
            st.obs_weight = max(st.obs_weight + cov, float(zinfo["obs_weight"]))
            st.last_obs_ts = max(st.last_obs_ts, eff_ts)
            touched.append(st.to_row())

        return touched

    def has_zone_observations(self, zone_id: str) -> bool:
        return str(zone_id or "").strip() in self._zone_obs

    def predict_prevalence(
        self,
        zone_id: str,
        query_concept: str,
        *,
        now_ts: float,
        base_prior: float = 0.18,
        staleness_half_life_s: float = 1800.0,
    ) -> dict[str, float]:
        """Compute time-decayed Beta-Bernoulli posterior prevalence and UCB score."""
        zid = str(zone_id or "").strip()
        q_canon = _norm_concept(query_concept)
        q_tokens = _concept_tokens(query_concept)
        prior_strength = 3.0
        alpha0 = max(0.05, min(2.9, float(base_prior) * prior_strength))
        beta0 = max(0.05, prior_strength - alpha0)

        zinfo = self._zone_obs.get(zid)
        if zinfo is None:
            mean = alpha0 / (alpha0 + beta0)
            std = math.sqrt((alpha0 * beta0) / (((alpha0 + beta0) ** 2) * (alpha0 + beta0 + 1.0)))
            return {
                "observed_weight": 0.0,
                "positive_weight": 0.0,
                "clear_weight": 0.0,
                "mean": round(mean, 4),
                "std": round(std, 4),
                "ucb": round(mean + 0.35 * std, 4),
                "negative_suppression": 0.0,
            }

        eff_now = float(now_ts)
        half_life = max(1.0, float(staleness_half_life_s))
        exact = self._stats.get((zid, q_canon)) if q_canon else None

        pos_w = 0.0
        clr_w = 0.0
        if exact is not None:
            dt_obs = max(0.0, eff_now - exact.last_obs_ts)
            decay = 0.5 ** (dt_obs / half_life)
            obs_w = exact.obs_weight * decay
            dt_pos = max(0.0, eff_now - exact.last_pos_ts) if exact.last_pos_ts > 0.0 else dt_obs
            pos_w = exact.pos_weight * (0.5 ** (dt_pos / half_life))
            clr_w = exact.clear_weight * decay
        else:
            dt_z = max(0.0, eff_now - float(zinfo["last_obs_ts"]))
            decay_z = 0.5 ** (dt_z / half_life)
            obs_w = float(zinfo["obs_weight"]) * decay_z
            if q_tokens:
                for (k_zid, k_concept), st in self._stats.items():
                    if k_zid != zid or k_concept == "__zone__":
                        continue
                    c_tokens = _concept_tokens(k_concept)
                    overlap = len(q_tokens & c_tokens) / max(1, len(q_tokens | c_tokens))
                    if overlap <= 0.0:
                        continue
                    dt_c = max(0.0, eff_now - st.last_obs_ts)
                    d_c = 0.5 ** (dt_c / half_life)
                    pos_w += overlap * st.pos_weight * d_c
                    clr_w += overlap * st.clear_weight * d_c

        alpha = alpha0 + pos_w
        neg_w = max(0.0, obs_w - pos_w) + 0.5 * clr_w
        beta = beta0 + neg_w
        total = alpha + beta
        mean = alpha / total
        std = math.sqrt((alpha * beta) / ((total * total) * (total + 1.0)))
        ucb = mean + 0.35 * std
        neg_sup = max(0.0, float(base_prior) - mean) * min(1.0, obs_w / 2.0)
        return {
            "observed_weight": round(obs_w, 4),
            "positive_weight": round(pos_w, 4),
            "clear_weight": round(clr_w, 4),
            "mean": round(mean, 4),
            "std": round(std, 4),
            "ucb": round(ucb, 4),
            "negative_suppression": round(neg_sup, 4),
        }

    def score_zone_delta(
        self,
        zone_id: str,
        query_concept: str,
        *,
        now_ts: float,
        static_prior_delta: float = 0.0,
    ) -> float:
        """Fuse censored-observation posterior with static semantic prior into [-0.28, 0.35]."""
        base = max(0.05, min(0.50, 0.18 + 0.5 * float(static_prior_delta)))
        stats = self.predict_prevalence(zone_id, query_concept, now_ts=now_ts, base_prior=base)
        if stats["observed_weight"] <= 0.02:
            return float(max(-0.28, min(0.35, float(static_prior_delta))))
        posterior_delta = (stats["ucb"] - 0.18) * 0.70 - 0.55 * stats["negative_suppression"]
        # Blend with static prior when observations are sparse.
        conf = min(1.0, stats["observed_weight"] / 2.0)
        fused = conf * posterior_delta + (1.0 - conf) * float(static_prior_delta)
        return float(max(-0.28, min(0.35, fused)))

    def to_rows(self) -> list[dict[str, Any]]:
        return [st.to_row() for st in self._stats.values()]

    def load_rows(self, rows: Sequence[Mapping[str, Any]]) -> None:
        self.clear()
        for row in rows:
            try:
                st = ZoneConceptStats.from_row(row)
            except (KeyError, TypeError, ValueError):
                continue
            self._stats[(st.zone_id, st.concept)] = st
            zinfo = self._zone_obs.get(st.zone_id)
            if zinfo is None or st.obs_weight > float(zinfo["obs_weight"]):
                self._zone_obs[st.zone_id] = {
                    "room_label": st.room_label,
                    "obs_weight": st.obs_weight,
                    "last_obs_ts": st.last_obs_ts,
                }
