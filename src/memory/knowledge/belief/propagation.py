"""
belief_propagation.py — KG-Augmented Loopy Belief Propagation Mixin

包含从 InstanceTracker 提取的信念传播相关方法:
  - propagate_beliefs() — 主入口, 多轮迭代 BP
  - _bp_phase_upward()  — Phase 1: 上行传播 Object→Room
  - _bp_phase_downward() / _bp_phase_downward_gcn() / _bp_phase_downward_kg_lookup()
                         — Phase 2: 下行传播 Room→Object
  - _bp_phase_lateral() — Phase 3: 横向传播 Spatial neighbor sharing
  - _bp_phase_phantom_generation() — Phase 4: Phantom 节点生成
  - get_phantom_nodes(), promote_phantom(), get_room_type_posteriors()
  - get_exploration_targets(), get_bp_diagnostics()
"""

import logging
import math
from typing import TYPE_CHECKING

import numpy as np

from runtime.msgs.scene import (
    BELIEF_LATERAL_SHARE,
    BP_CONVERGENCE_EPS,
    BP_KG_PRIOR_BOOST,
    BP_KG_UNEXPECTED_PENALTY,
    BP_LATERAL_DECAY,
    BP_MAX_ITERATIONS,
    BP_OBJ_TO_ROOM_WEIGHT,
    BP_PHANTOM_BASE_ALPHA,
    BP_PHANTOM_MIN_ROOM_CONFIDENCE,
    BP_ROOM_TO_OBJ_WEIGHT,
    RELATION_NEAR_THRESHOLD,
    SAFETY_PRIOR_ALPHA_SCALE,
    BeliefMessage,
    PhantomNode,
    RoomTypePosterior,
)

if TYPE_CHECKING:
    from runtime.msgs.scene import Region

logger = logging.getLogger(__name__)

_BP_ROOM_TYPES: tuple[str, ...] = (
    "office",
    "kitchen",
    "corridor",
    "meeting_room",
    "bathroom",
    "stairwell",
    "lobby",
    "storage",
    "server_room",
    "warehouse",
    "lab",
    "parking",
    "outdoor",
    "elevator_hall",
    "factory",
    "hospital",
    "entrance",
    "utility_room",
    "bedroom",
    "living_room",
    "break_room",
    "laundry",
)


def _propagate_beliefs_step(
    positions_2d: np.ndarray,
    label_ids: np.ndarray,
    detection_counts: np.ndarray,
    belief_alpha: np.ndarray,
    belief_beta: np.ndarray,
    kg_prior_alpha: np.ndarray,
    credibility: np.ndarray,
    region_offsets: np.ndarray,
    region_obj_indices: np.ndarray,
    expected_matrix: np.ndarray | None,
    total_room_types: int,
    obj_to_room_weight: float = BP_OBJ_TO_ROOM_WEIGHT,
    kg_prior_boost: float = BP_KG_PRIOR_BOOST,
    room_to_obj_weight: float = BP_ROOM_TO_OBJ_WEIGHT,
    kg_unexpected_penalty: float = BP_KG_UNEXPECTED_PENALTY,
    relation_near_threshold: float = RELATION_NEAR_THRESHOLD,
    lateral_decay: float = BP_LATERAL_DECAY,
    lateral_share: float = BELIEF_LATERAL_SHARE,
    do_upward: bool = True,
    do_downward: bool = True,
    do_lateral: bool = True,
):
    """Pure-Python fallback for one numeric BP iteration."""
    n_obj = len(belief_alpha)
    n_regions = max(len(region_offsets) - 1, 0)
    n_room_types = int(expected_matrix.shape[0]) if expected_matrix is not None and expected_matrix.ndim == 2 else 0
    n_labels = int(expected_matrix.shape[1]) if expected_matrix is not None and expected_matrix.ndim == 2 else 0

    out_alpha = [float(v) for v in belief_alpha]
    out_beta = [float(v) for v in belief_beta]
    out_kg_alpha = [float(v) for v in kg_prior_alpha]
    expected_state = [-1] * n_obj
    source_region_idx = [-1] * n_obj

    room_posteriors = [0.0] * (n_regions * n_room_types)
    room_log_posteriors = [0.0] * (n_regions * n_room_types)
    room_has_posterior = [False] * n_regions
    room_best_type_idx = [-1] * n_regions
    room_best_conf = [0.0] * n_regions
    messages: list[tuple[int, int, float, float, float]] = []

    matrix_valid = expected_matrix is not None and n_room_types > 0 and n_labels > 0

    if do_upward and matrix_valid and n_regions > 0:
        log_prior = -math.log(max(total_room_types, 1))
        log_08 = math.log(0.8)
        log_005 = math.log(0.05)

        for r in range(n_regions):
            start = int(region_offsets[r])
            end = int(region_offsets[r + 1])
            if start >= end:
                continue
            obj_slice = [int(region_obj_indices[k]) for k in range(start, end)]
            base = r * n_room_types
            max_log = -float("inf")
            for t in range(n_room_types):
                ll = 0.0
                for oi in obj_slice:
                    lbl = int(label_ids[oi])
                    if expected_matrix[t, lbl]:
                        ll += log_08
                    else:
                        ll += log_005
                lp = log_prior + ll * obj_to_room_weight
                room_log_posteriors[base + t] = lp
                if lp > max_log:
                    max_log = lp

            total = 0.0
            for t in range(n_room_types):
                ev = math.exp(room_log_posteriors[base + t] - max_log)
                room_posteriors[base + t] = ev
                total += ev

            room_has_posterior[r] = True
            if total > 0.0:
                best_t = 0
                best_p = -1.0
                for t in range(n_room_types):
                    p = room_posteriors[base + t] / total
                    room_posteriors[base + t] = p
                    if p > best_p:
                        best_p = p
                        best_t = t
                room_best_type_idx[r] = best_t
                room_best_conf[r] = best_p
            else:
                for t in range(n_room_types):
                    room_posteriors[base + t] = 0.0

    if do_downward and do_upward and matrix_valid and n_regions > 0:
        for r in range(n_regions):
            if not room_has_posterior[r] or room_best_type_idx[r] < 0 or room_best_conf[r] < 0.1:
                continue
            start = int(region_offsets[r])
            end = int(region_offsets[r + 1])
            base = r * n_room_types
            for k in range(start, end):
                oi = int(region_obj_indices[k])
                lbl = int(label_ids[oi])
                p_expected = 0.0
                for t in range(n_room_types):
                    if expected_matrix[t, lbl]:
                        p_expected += room_posteriors[base + t]
                if p_expected > 0.3:
                    delta_a = kg_prior_boost * p_expected * room_to_obj_weight
                    out_kg_alpha[oi] += delta_a
                    out_alpha[oi] += delta_a
                    expected_state[oi] = 1
                    source_region_idx[oi] = r
                    messages.append((r, oi, delta_a, 0.0, p_expected))
                elif p_expected < 0.1 and int(detection_counts[oi]) <= 2:
                    delta_b = kg_unexpected_penalty * (1.0 - p_expected)
                    out_beta[oi] += delta_b
                    expected_state[oi] = 0
                    messages.append((r, oi, 0.0, delta_b, 1.0 - p_expected))

    if do_lateral and n_obj >= 2:
        denom = max(lateral_decay * relation_near_threshold, 0.1)
        pos_arr = np.asarray(positions_2d, dtype=np.float64)
        for i in range(n_obj):
            x1, y1 = float(pos_arr[i, 0]), float(pos_arr[i, 1])
            c1 = float(credibility[i])
            for j in range(i + 1, n_obj):
                dist = math.hypot(x1 - float(pos_arr[j, 0]), y1 - float(pos_arr[j, 1]))
                if dist < relation_near_threshold:
                    decay = math.exp(-dist / denom)
                    c2 = float(credibility[j])
                    if c2 > c1 + 0.1:
                        delta = lateral_share * decay * (c2 - 0.5)
                        if delta > 0.0:
                            out_alpha[i] += delta
                    elif c1 > c2 + 0.1:
                        delta = lateral_share * decay * (c1 - 0.5)
                        if delta > 0.0:
                            out_alpha[j] += delta

    return (
        out_alpha,
        out_beta,
        out_kg_alpha,
        expected_state,
        source_region_idx,
        room_posteriors,
        room_log_posteriors,
        room_has_posterior,
        room_best_type_idx,
        room_best_conf,
        messages,
    )


class BeliefPropagationMixin:
    """KG-Augmented Loopy Belief Propagation — 信念传播 Mixin。

    依赖 self._objects, self._knowledge_graph, self._belief_model,
    self._room_type_posteriors, self._phantom_nodes, self._next_phantom_id,
    self._bp_messages_log, self._bp_iteration_count, self._bp_convergence_history,
    self.compute_regions() (由 RoomManagerMixin 提供)。
    """

    def _get_kg_expected_map(self) -> tuple[list[str], dict[str, tuple[list[str], frozenset[str]]]]:
        """Cache room expected-object lists/sets per KnowledgeGraph instance."""
        kg = self._knowledge_graph
        if kg is None:
            return [], {}
        cache = getattr(self, "_kg_expected_cache", None)
        if cache is not None and cache[0] is kg:
            return cache[1], cache[2]

        valid_types: list[str] = []
        mapping: dict[str, tuple[list[str], frozenset[str]]] = {}
        for rtype in _BP_ROOM_TYPES:
            raw = list(kg.get_room_expected_objects(rtype))
            if raw:
                valid_types.append(rtype)
                mapping[rtype] = (raw, frozenset(raw))
        self._kg_expected_cache = (kg, valid_types, mapping)
        return valid_types, mapping

    def propagate_beliefs(self, regions: list["Region"] | None = None) -> None:
        """KG-Augmented Iterative Loopy Belief Propagation (BA-HSG v2 核心).

        与 BSG (ICRA 2024) 的本质区别:
          - BSG 用 5-layer GCN 从 HM3D 训练数据学习 CECI → 我们用 KG 结构化先验 (零训练)
          - BSG 单次 GCN 前向推理 → 我们做多轮迭代 BP 直到收敛
          - BSG 无安全约束 → 我们有 safety-aware 差异化阈值
          - BSG 的 blind nodes 只有存在性概率 → 我们的 phantom nodes 有空间先验 + 安全等级

        与 Commonsense BSG (2025) 的区别:
          - 他们用 LLM 生成空间本体 → 我们直接用 KG 结构化关系 (更快, 可离线)
          - 他们学空间分布 (位置概率) → 我们做信念传播 (存在性 + 房间类型联合推理)

        迭代结构 (每轮):
          Phase 1 — 上行: Object evidence → Room type posterior
          Phase 2 — 下行: Room type posterior → Object KG prior injection
          Phase 3 — 横向: Spatial neighbor belief sharing (distance-weighted)
          Phase 4 — 生成: Room posterior → Phantom nodes for unseen expected objects
          Phase 5 — 收敛检查: max |Δ P_exist| < ε

        Args:
            regions: Optional pre-computed regions.  When None, the mixin falls
                     back to ``self.compute_regions()`` for backward compatibility.
        """
        if not self._objects:
            return

        if regions is None:
            regions = self.compute_regions()
        self._cached_regions = regions

        # 每轮 BP 从头开始计算房间后验和 phantom (避免跨调用残留)
        self._room_type_posteriors.clear()
        self._phantom_nodes.clear()

        # 记录迭代前的 P_exist 快照 (收敛判据)
        prev_beliefs: dict[int, float] = {oid: obj.existence_prob for oid, obj in self._objects.items()}
        self._bp_messages_log.clear()

        # Build compact object/region/KG arrays once across all BP iterations.
        obj_items = list(self._objects.items())
        obj_ids = [oid for oid, _ in obj_items]
        obj_list = [obj for _, obj in obj_items]
        oid_to_idx = {oid: idx for idx, oid in enumerate(obj_ids)}
        n_obj = len(obj_list)

        positions_2d = np.array([obj.position[:2] for obj in obj_list], dtype=np.float64)
        detection_counts = np.array([obj.detection_count for obj in obj_list], dtype=np.int64)

        label_to_id: dict[str, int] = {}
        label_ids = np.empty(n_obj, dtype=np.int64)
        for idx, obj in enumerate(obj_list):
            lbl = obj.label.lower()
            lid = label_to_id.get(lbl)
            if lid is None:
                lid = len(label_to_id)
                label_to_id[lbl] = lid
            label_ids[idx] = lid

        region_offsets = [0]
        region_obj_indices: list[int] = []
        for region in regions:
            for oid in region.object_ids:
                oi = oid_to_idx.get(oid)
                if oi is not None:
                    region_obj_indices.append(oi)
            region_offsets.append(len(region_obj_indices))
        region_offsets_arr = np.array(region_offsets, dtype=np.int64)
        region_obj_indices_arr = np.array(region_obj_indices, dtype=np.int64)

        has_kg = self._knowledge_graph is not None
        valid_room_types: list[str] = []
        expected_matrix: np.ndarray | None = None
        if has_kg:
            valid_room_types, kg_map = self._get_kg_expected_map()
            n_rt = len(valid_room_types)
            n_lbl = len(label_to_id)
            if n_rt > 0 and n_lbl > 0:
                expected_matrix = np.zeros((n_rt, n_lbl), dtype=np.uint8)
                for t_idx, rtype in enumerate(valid_room_types):
                    expected_set = kg_map[rtype][1]
                    for lbl, lid in label_to_id.items():
                        if lbl in expected_set:
                            expected_matrix[t_idx, lid] = 1

        n_rt = len(valid_room_types)
        use_gcn = has_kg and self._belief_model is not None

        for iteration in range(BP_MAX_ITERATIONS):
            belief_alpha = np.array([obj.belief_alpha for obj in obj_list], dtype=np.float64)
            belief_beta = np.array([obj.belief_beta for obj in obj_list], dtype=np.float64)
            kg_prior_alpha = np.array([obj.kg_prior_alpha for obj in obj_list], dtype=np.float64)
            credibility = np.array([obj.credibility for obj in obj_list], dtype=np.float64)

            if use_gcn:
                # Phase 1 upward in Rust, Phase 2A GCN in Python, Phase 3 lateral in Rust.
                step1 = _propagate_beliefs_step(
                    positions_2d,
                    label_ids,
                    detection_counts,
                    belief_alpha,
                    belief_beta,
                    kg_prior_alpha,
                    credibility,
                    region_offsets_arr,
                    region_obj_indices_arr,
                    expected_matrix,
                    len(_BP_ROOM_TYPES),
                    BP_OBJ_TO_ROOM_WEIGHT,
                    BP_KG_PRIOR_BOOST,
                    BP_ROOM_TO_OBJ_WEIGHT,
                    BP_KG_UNEXPECTED_PENALTY,
                    RELATION_NEAR_THRESHOLD,
                    BP_LATERAL_DECAY,
                    BELIEF_LATERAL_SHARE,
                    True,
                    False,
                    False,
                )
                self._apply_room_posteriors(regions, valid_room_types, n_rt, step1[5], step1[6], step1[7])
                self._bp_phase_downward_gcn(regions)
                belief_alpha = np.array([obj.belief_alpha for obj in obj_list], dtype=np.float64)
                step3 = _propagate_beliefs_step(
                    positions_2d,
                    label_ids,
                    detection_counts,
                    belief_alpha,
                    belief_beta,
                    kg_prior_alpha,
                    credibility,
                    region_offsets_arr,
                    region_obj_indices_arr,
                    None,
                    len(_BP_ROOM_TYPES),
                    BP_OBJ_TO_ROOM_WEIGHT,
                    BP_KG_PRIOR_BOOST,
                    BP_ROOM_TO_OBJ_WEIGHT,
                    BP_KG_UNEXPECTED_PENALTY,
                    RELATION_NEAR_THRESHOLD,
                    BP_LATERAL_DECAY,
                    BELIEF_LATERAL_SHARE,
                    False,
                    False,
                    True,
                )
                out_alpha = step3[0]
                for idx, obj in enumerate(obj_list):
                    obj.belief_alpha = out_alpha[idx]
            else:
                (
                    out_alpha,
                    out_beta,
                    out_kg_alpha,
                    expected_state,
                    source_region_idx,
                    room_posteriors,
                    room_log_posteriors,
                    room_has_posterior,
                    room_best_type_idx,
                    room_best_conf,
                    messages,
                ) = _propagate_beliefs_step(
                    positions_2d,
                    label_ids,
                    detection_counts,
                    belief_alpha,
                    belief_beta,
                    kg_prior_alpha,
                    credibility,
                    region_offsets_arr,
                    region_obj_indices_arr,
                    expected_matrix,
                    len(_BP_ROOM_TYPES),
                    BP_OBJ_TO_ROOM_WEIGHT,
                    BP_KG_PRIOR_BOOST,
                    BP_ROOM_TO_OBJ_WEIGHT,
                    BP_KG_UNEXPECTED_PENALTY,
                    RELATION_NEAR_THRESHOLD,
                    BP_LATERAL_DECAY,
                    BELIEF_LATERAL_SHARE,
                    has_kg,
                    has_kg,
                    True,
                )
                if has_kg and n_rt > 0:
                    self._apply_room_posteriors(
                        regions,
                        valid_room_types,
                        n_rt,
                        room_posteriors,
                        room_log_posteriors,
                        room_has_posterior,
                    )
                for idx, obj in enumerate(obj_list):
                    obj.belief_alpha = out_alpha[idx]
                    obj.belief_beta = out_beta[idx]
                    obj.kg_prior_alpha = out_kg_alpha[idx]
                    est = expected_state[idx]
                    if est == 1:
                        obj.is_kg_expected = True
                        r_idx = source_region_idx[idx]
                        if r_idx >= 0:
                            bt = valid_room_types[room_best_type_idx[r_idx]]
                            bc = room_best_conf[r_idx]
                            obj.kg_prior_source = f"room_type:{bt}(p={bc:.2f})"
                    elif est == 0:
                        obj.is_kg_expected = False

                for r_idx, oi, da, db, weight in messages:
                    self._bp_messages_log.append(
                        BeliefMessage(
                            source_type="room",
                            source_id=regions[r_idx].region_id,
                            target_type="object",
                            target_id=obj_ids[oi],
                            message_type="existence",
                            delta_alpha=da,
                            delta_beta=db,
                            weight=weight,
                        )
                    )

            # ── Phase 4: Phantom 节点生成 — 基于房间后验的盲节点推理 ──
            if iteration == BP_MAX_ITERATIONS - 1:
                self._bp_phase_phantom_generation(regions)

            # ── Phase 5: 收敛检查 ──
            for obj in obj_list:
                obj._update_credibility()

            max_delta = 0.0
            for oid, obj in obj_items:
                delta = abs(obj.existence_prob - prev_beliefs.get(oid, 0.5))
                if delta > max_delta:
                    max_delta = delta
                prev_beliefs[oid] = obj.existence_prob

            self._bp_convergence_history.append(max_delta)
            if len(self._bp_convergence_history) > 100:
                del self._bp_convergence_history[:-100]
            self._bp_iteration_count += 1

            if max_delta < BP_CONVERGENCE_EPS:
                logger.debug("Loopy BP converged at iteration %d (Δ=%.6f)", iteration, max_delta)
                break

    def _apply_room_posteriors(
        self,
        regions: list["Region"],
        valid_room_types: list[str],
        n_rt: int,
        room_posteriors: list[float],
        room_log_posteriors: list[float],
        room_has_posterior: list[bool],
    ) -> None:
        """Materialize numeric room posteriors into `RoomTypePosterior` records."""
        for r_idx, region in enumerate(regions):
            if not room_has_posterior[r_idx]:
                continue
            base = r_idx * n_rt
            posteriors = {
                valid_room_types[t]: room_posteriors[base + t]
                for t in range(n_rt)
            }
            log_posteriors = {
                valid_room_types[t]: room_log_posteriors[base + t]
                for t in range(n_rt)
            }
            self._room_type_posteriors[region.region_id] = RoomTypePosterior(
                room_id=region.region_id,
                hypotheses=posteriors,
                _log_posteriors=log_posteriors,
            )

    # ──────────────────────────────────────────────────────────
    #  Phase 1: 上行传播 — Object → Room Type Posterior
    # ──────────────────────────────────────────────────────────

    def _bp_phase_upward(self, regions: list["Region"]) -> None:
        """Phase 1: 用观测到的物体标签更新房间类型贝叶斯后验。

        数学公式 (对数域):
          log P(room_type=t | O) ∝ log P(t) + Σ_i log P(o_i | t)

        其中:
          P(t) = 均匀先验 (1/|T|), T = KG 支持的房间类型集合
          P(o_i | t) = {
            0.8  if o_i ∈ KG.get_room_expected_objects(t)  (高似然)
            0.05 if o_i ∉ KG.get_room_expected_objects(t)  (低但非零: 开放世界)
          }

        这等价于 BSG 的 CECI 中 "从观测直方图推断完整直方图",
        但我们不需要 GCN 训练 — KG 直接提供似然函数。
        """
        if self._knowledge_graph is None:
            return

        valid_types, kg_map = self._get_kg_expected_map()
        log_prior = -math.log(max(len(_BP_ROOM_TYPES), 1))

        for region in regions:
            labels_in_room = [self._objects[oid].label.lower() for oid in region.object_ids if oid in self._objects]
            if not labels_in_room:
                continue

            log_posteriors: dict[str, float] = {}

            for rtype in valid_types:
                expected = kg_map[rtype][1]

                log_likelihood = 0.0
                for lbl in labels_in_room:
                    if lbl in expected:
                        log_likelihood += math.log(0.8)
                    else:
                        log_likelihood += math.log(0.05)

                log_posteriors[rtype] = log_prior + log_likelihood * BP_OBJ_TO_ROOM_WEIGHT

            # Softmax 归一化
            if log_posteriors:
                max_log = max(log_posteriors.values())
                exp_vals = {t: math.exp(lp - max_log) for t, lp in log_posteriors.items()}
                total = sum(exp_vals.values())
                posteriors = {t: v / total for t, v in exp_vals.items()} if total > 0 else {}

                self._room_type_posteriors[region.region_id] = RoomTypePosterior(
                    room_id=region.region_id,
                    hypotheses=posteriors,
                    _log_posteriors=log_posteriors,
                )

    # ──────────────────────────────────────────────────────────
    #  Phase 2: 下行传播 — Room Type Posterior → Object Prior
    # ──────────────────────────────────────────────────────────

    def _bp_phase_downward(self, regions: list["Region"]) -> None:
        """Phase 2: 下行传播 — 房间后验 → 物体先验注入。

        两种模式 (自动切换):
          A. GCN 推理模式 (self._belief_model 可用时):
             用训练好的 KG-BELIEF GCN 预测完整直方图 → 设 alpha/beta
             这是论文的核心贡献: neuro-symbolic GCN with KG features
          B. KG 查表模式 (fallback):
             用 KG.get_room_expected_objects + 房间后验 → 启发式 alpha/beta

        与 BSG (ICRA 2024) 的本质区别:
          BSG: 5-layer GCN, 输入仅 1 通道 (object histogram), 在 HM3D 上训练
          我们: 4-layer GCN, 输入 5 通道 (histogram + KG prior + co-occurrence
                + safety + affordances), 用 safety-weighted loss, KG 合成训练数据
        """
        if self._knowledge_graph is None:
            return

        # ── 模式 A: GCN 推理 (当训练好的模型可用时) ──
        if self._belief_model is not None:
            self._bp_phase_downward_gcn(regions)
            return

        # ── 模式 B: KG 查表 fallback ──
        self._bp_phase_downward_kg_lookup(regions)

    def _bp_phase_downward_gcn(self, regions: list["Region"]) -> None:
        """Phase 2A: 用 KG-BELIEF GCN 推理完整直方图。

        GCN 输出: per-room predicted probability for each object class
        对于每个房间中的物体:
          - predicted_prob > 0.5 → 该物体是 "期望的" → alpha 提升
          - predicted_prob < 0.2 且 detection_count <= 2 → beta 惩罚
        """
        room_labels: list[list[str]] = []
        room_types: list[str] = []
        region_list: list = []

        for region in regions:
            labels = [self._objects[oid].label for oid in region.object_ids if oid in self._objects]
            posterior = self._room_type_posteriors.get(region.region_id)
            rtype = posterior.best_type if posterior else "unknown"
            room_labels.append(labels)
            room_types.append(rtype)
            region_list.append(region)

        if not room_labels:
            return

        try:
            prob_matrix = self._belief_model.predict(room_labels, room_types)
        except Exception as e:
            logger.warning("GCN inference failed, falling back to KG lookup: %s", e)
            self._bp_phase_downward_kg_lookup(regions)
            return

        label2idx = self._belief_model.label2idx

        for r_idx, region in enumerate(region_list):
            probs = prob_matrix[r_idx]
            best_type = room_types[r_idx]

            for oid in region.object_ids:
                obj = self._objects.get(oid)
                if obj is None:
                    continue

                obj_idx = label2idx.get(obj.label.lower(), -1)
                gcn_prob = float(probs[obj_idx]) if obj_idx >= 0 else 0.0

                if gcn_prob > 0.5:
                    delta_a = BP_KG_PRIOR_BOOST * gcn_prob * BP_ROOM_TO_OBJ_WEIGHT
                    obj.kg_prior_alpha += delta_a
                    obj.belief_alpha += delta_a
                    obj.is_kg_expected = True
                    obj.kg_prior_source = f"gcn:{best_type}(p={gcn_prob:.2f})"

                    self._bp_messages_log.append(
                        BeliefMessage(
                            source_type="room",
                            source_id=region.region_id,
                            target_type="object",
                            target_id=oid,
                            message_type="existence",
                            delta_alpha=delta_a,
                            weight=gcn_prob,
                        )
                    )

                elif gcn_prob < 0.2 and obj.detection_count <= 2:
                    delta_b = BP_KG_UNEXPECTED_PENALTY * (1.0 - gcn_prob)
                    obj.belief_beta += delta_b
                    obj.is_kg_expected = False

                    self._bp_messages_log.append(
                        BeliefMessage(
                            source_type="room",
                            source_id=region.region_id,
                            target_type="object",
                            target_id=oid,
                            message_type="existence",
                            delta_beta=delta_b,
                            weight=1.0 - gcn_prob,
                        )
                    )

    def _bp_phase_downward_kg_lookup(self, regions: list["Region"]) -> None:
        """Phase 2B: KG 查表 fallback (无训练模型时使用)。

        用 KG.get_room_expected_objects + 房间后验 → 启发式 alpha/beta.
        """
        _, kg_map = self._get_kg_expected_map()
        for region in regions:
            posterior = self._room_type_posteriors.get(region.region_id)
            if posterior is None:
                continue

            best_type = posterior.best_type
            best_conf = posterior.best_confidence
            if best_type == "unknown" or best_conf < 0.1:
                continue

            for oid in region.object_ids:
                obj = self._objects.get(oid)
                if obj is None:
                    continue

                p_expected = 0.0
                obj_lbl = obj.label.lower()
                for rtype, rprob in posterior.hypotheses.items():
                    entry = kg_map.get(rtype)
                    rt_expected = entry[1] if entry is not None else frozenset(
                        self._knowledge_graph.get_room_expected_objects(rtype)
                    )
                    if obj_lbl in rt_expected:
                        p_expected += rprob

                if p_expected > 0.3:
                    delta_a = BP_KG_PRIOR_BOOST * p_expected * BP_ROOM_TO_OBJ_WEIGHT
                    obj.kg_prior_alpha += delta_a
                    obj.belief_alpha += delta_a
                    obj.is_kg_expected = True
                    obj.kg_prior_source = f"room_type:{best_type}(p={best_conf:.2f})"

                    self._bp_messages_log.append(
                        BeliefMessage(
                            source_type="room",
                            source_id=region.region_id,
                            target_type="object",
                            target_id=oid,
                            message_type="existence",
                            delta_alpha=delta_a,
                            weight=p_expected,
                        )
                    )

                elif p_expected < 0.1 and obj.detection_count <= 2:
                    delta_b = BP_KG_UNEXPECTED_PENALTY * (1.0 - p_expected)
                    obj.belief_beta += delta_b
                    obj.is_kg_expected = False

                    self._bp_messages_log.append(
                        BeliefMessage(
                            source_type="room",
                            source_id=region.region_id,
                            target_type="object",
                            target_id=oid,
                            message_type="existence",
                            delta_beta=delta_b,
                            weight=1.0 - p_expected,
                        )
                    )

    # ──────────────────────────────────────────────────────────
    #  Phase 3: 横向传播 — Spatial Neighbor Belief Sharing
    # ──────────────────────────────────────────────────────────

    def _bp_phase_lateral(self) -> None:
        """Phase 3: 空间邻近物体间的信念共享 (距离加权衰减)。

        公式: Δα_i = share × Σ_{j∈N(i)} exp(-d_ij/τ) × (C_j - 0.5)

        其中 N(i) = {j : dist(i,j) < RELATION_NEAR_THRESHOLD}
        τ = BP_LATERAL_DECAY (衰减系数, 越小衰减越快)

        这比 BSG 的 GCN 邻域聚合更直接, 且不需要学习注意力权重。
        物理直觉: 高可信度物体 "照亮" 附近区域, 让低置信物体更可信。

        优化: 使用 cKDTree 加速近邻查询 (O(n log n) vs O(n²))
        """
        obj_list = list(self._objects.values())
        n = len(obj_list)
        if n < 2:
            return

        positions = np.array([o.position[:3] for o in obj_list])

        if n > 30:
            try:
                from scipy.spatial import cKDTree

                tree = cKDTree(positions[:, :2])
                pairs = tree.query_pairs(r=RELATION_NEAR_THRESHOLD)
            except ImportError:
                diffs = positions[:, None, :2] - positions[None, :, :2]
                dists_2d = np.linalg.norm(diffs, axis=2)
                ii, jj = np.where((dists_2d < RELATION_NEAR_THRESHOLD) & (dists_2d > 0))
                pairs = {(min(a, b), max(a, b)) for a, b in zip(ii, jj)}
        else:
            pairs = [
                (i, j)
                for i in range(n)
                for j in range(i + 1, n)
                if np.linalg.norm(obj_list[i].position[:2] - obj_list[j].position[:2]) < RELATION_NEAR_THRESHOLD
            ]

        for i, j in pairs:
            o1, o2 = obj_list[i], obj_list[j]
            dist = float(np.linalg.norm(o1.position[:2] - o2.position[:2]))
            decay = math.exp(-dist / max(BP_LATERAL_DECAY * RELATION_NEAR_THRESHOLD, 0.1))

            if o2.credibility > o1.credibility + 0.1:
                delta = BELIEF_LATERAL_SHARE * decay * (o2.credibility - 0.5)
                if delta > 0:
                    o1.belief_alpha += delta
            elif o1.credibility > o2.credibility + 0.1:
                delta = BELIEF_LATERAL_SHARE * decay * (o1.credibility - 0.5)
                if delta > 0:
                    o2.belief_alpha += delta

    # ──────────────────────────────────────────────────────────
    #  Phase 4: Phantom Node Generation (Blind Nodes)
    # ──────────────────────────────────────────────────────────

    def _bp_phase_phantom_generation(self, regions: list["Region"]) -> None:
        """Phase 4: 基于房间后验 + KG 生成 phantom (blind) 节点。

        与 BSG (ICRA 2024) blind nodes 的本质区别:
          BSG: GCN 输出直方图 → 高概率类别 → blind node
          我们: KG.get_room_expected_objects(t) × P(t|O) → phantom node

        优势:
          1. 无需训练数据 (BSG 需要 HM3D 生成训练集)
          2. 可解释: 每个 phantom 知道 "为什么被创建" (来源: 哪个房间类型, 多大置信度)
          3. 带安全等级: 危险的 phantom (如 gas_cylinder in lab) 立即触发避障规划
          4. 可增量更新: 当物体被实际检测到, phantom 被 "实体化" (promote)

        Phantom 节点的位置: 房间中心 (未来可用 KG spatial prior 细化)
        """
        if self._knowledge_graph is None:
            return

        self._phantom_nodes.clear()
        self._next_phantom_id = 0

        for region in regions:
            posterior = self._room_type_posteriors.get(region.region_id)
            if posterior is None or posterior.best_confidence < BP_PHANTOM_MIN_ROOM_CONFIDENCE:
                continue

            observed_labels = {self._objects[oid].label.lower() for oid in region.object_ids if oid in self._objects}

            # 对每个高概率房间假设, 收集期望但未见的物体
            phantom_candidates: dict[str, float] = {}  # label → aggregated P
            phantom_safety: dict[str, str] = {}

            _, kg_map = self._get_kg_expected_map()
            for rtype, rprob in posterior.hypotheses.items():
                if rprob < 0.1:
                    continue
                entry = kg_map.get(rtype)
                expected = entry[0] if entry is not None else self._knowledge_graph.get_room_expected_objects(rtype)
                for obj_label in expected:
                    if obj_label.lower() not in observed_labels:
                        phantom_candidates[obj_label] = phantom_candidates.get(obj_label, 0.0) + rprob
                        # 从 KG 获取安全等级
                        if obj_label not in phantom_safety:
                            props = self._knowledge_graph.enrich_object_properties(obj_label)
                            phantom_safety[obj_label] = props.get("safety_level", "safe")

            # 创建 phantom 节点 (只保留聚合概率 > 阈值的)
            for label, agg_prob in sorted(phantom_candidates.items(), key=lambda x: -x[1]):
                if agg_prob < BP_PHANTOM_MIN_ROOM_CONFIDENCE:
                    continue

                safety = phantom_safety.get(label, "safe")
                safety_scale = SAFETY_PRIOR_ALPHA_SCALE.get(safety, 1.0)
                alpha = BP_PHANTOM_BASE_ALPHA * agg_prob * safety_scale

                phantom = PhantomNode(
                    phantom_id=self._next_phantom_id,
                    label=label,
                    room_id=region.region_id,
                    room_type=posterior.best_type,
                    position=region.center.copy() if hasattr(region, "center") else np.zeros(3),
                    belief_alpha=alpha,
                    belief_beta=1.0,
                    kg_prior_strength=agg_prob,
                    safety_level=safety,
                    source=f"kg_phantom:{posterior.best_type}(p={agg_prob:.2f})",
                )
                self._phantom_nodes[self._next_phantom_id] = phantom
                self._next_phantom_id += 1

    # ──────────────────────────────────────────────────────────
    #  Phantom Node API
    # ──────────────────────────────────────────────────────────

    def get_phantom_nodes(self) -> list[PhantomNode]:
        """获取当前所有 phantom (blind) 节点, 按存在概率降序排列。"""
        return sorted(
            self._phantom_nodes.values(),
            key=lambda p: p.existence_prob,
            reverse=True,
        )

    def promote_phantom(self, phantom_id: int, detection):
        """将 phantom 节点实体化: 当检测到与 phantom 匹配的物体时调用。

        phantom 的先验 α 被继承到新 TrackedObject 中 — 信息不丢失。
        """
        phantom = self._phantom_nodes.pop(phantom_id, None)
        if phantom is None:
            return None

        import time as _time

        obj = self._create_tracked_object(
            object_id=self._next_id,
            label=detection.label,
            position=detection.position.copy(),
            best_score=detection.score,
            last_seen=_time.time(),
            features=detection.features.copy() if detection.features.size > 0 else np.array([]),
            belief_alpha=1.5 + phantom.belief_alpha,  # 继承 phantom 先验
            belief_beta=1.0,
            kg_prior_alpha=phantom.belief_alpha,
            kg_prior_source=phantom.source,
            is_kg_expected=True,
            safety_level=phantom.safety_level,
        )
        self._objects[self._next_id] = obj
        self._next_id += 1
        return obj

    def get_room_type_posteriors(self) -> dict[int, RoomTypePosterior]:
        """获取所有房间的类型后验分布 (供 LLM 和规划器使用)。"""
        return dict(self._room_type_posteriors)

    def get_exploration_targets(self) -> list[dict]:
        """基于信念状态推荐探索目标 (结合 phantom 和房间不确定性)。

        策略:
          1. 高不确定性房间 (高熵) → 需要更多观测
          2. 高价值 phantom → 有重要的未确认物体
          3. 安全相关 phantom → 优先确认危险物体
        """
        targets = []

        for rtp in self._room_type_posteriors.values():
            if rtp.entropy > 1.5:
                region = None
                for r in getattr(self, "_cached_regions", []):
                    if r.region_id == rtp.room_id:
                        region = r
                        break
                if region is not None:
                    targets.append(
                        {
                            "type": "explore_room",
                            "room_id": rtp.room_id,
                            "reason": f"high_uncertainty (H={rtp.entropy:.2f})",
                            "position": region.center.tolist(),
                            "priority": rtp.entropy,
                        }
                    )

        for phantom in self.get_phantom_nodes()[:10]:
            priority = phantom.existence_prob
            if phantom.safety_level in ("dangerous", "forbidden"):
                priority *= 3.0  # 危险物体优先探索确认
            targets.append(
                {
                    "type": "confirm_phantom",
                    "phantom_id": phantom.phantom_id,
                    "label": phantom.label,
                    "room_id": phantom.room_id,
                    "room_type": phantom.room_type,
                    "reason": f"expected_{phantom.label} (P={phantom.existence_prob:.2f})",
                    "position": phantom.position.tolist(),
                    "priority": priority,
                    "safety_level": phantom.safety_level,
                }
            )

        targets.sort(key=lambda t: -t["priority"])
        return targets

    def get_bp_diagnostics(self) -> dict:
        """获取信念传播诊断信息 (调试和论文实验用)。"""
        return {
            "total_iterations": self._bp_iteration_count,
            "convergence_history": self._bp_convergence_history[-20:],
            "num_room_posteriors": len(self._room_type_posteriors),
            "num_phantom_nodes": len(self._phantom_nodes),
            "num_messages_last_round": len(self._bp_messages_log),
            "room_posteriors": {
                rid: {
                    "best_type": rtp.best_type,
                    "confidence": round(rtp.best_confidence, 3),
                    "entropy": round(rtp.entropy, 3),
                    "top3": sorted(rtp.hypotheses.items(), key=lambda x: -x[1])[:3],
                }
                for rid, rtp in self._room_type_posteriors.items()
            },
            "phantom_summary": [
                {
                    "label": p.label,
                    "room_type": p.room_type,
                    "P_exist": round(p.existence_prob, 3),
                    "safety": p.safety_level,
                }
                for p in self.get_phantom_nodes()[:10]
            ],
        }


from kernels.perception.vision_core.loader import load_vision_fn

_py_propagate_beliefs_step = _propagate_beliefs_step
_propagate_beliefs_step = load_vision_fn("propagate_beliefs_step", _py_propagate_beliefs_step)
