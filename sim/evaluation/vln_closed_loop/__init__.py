"""Closed-loop MuJoCo VLN evaluation harness and 3D geometry safety shield."""

from sim.evaluation.vln_closed_loop.evaluator import (
    VALID_EVAL_MODES,
    ClosedLoopEvaluator,
    EpisodeResult,
    EpisodeSpec,
    EvalConfig,
    EvalSummary,
    HTTPVLAPolicyAdapter,
    OracleWaypointPolicy,
    PerturbedNoisePolicy,
    PolicyAction,
    PolicyObservation,
    VLNPolicy,
)
from sim.evaluation.vln_closed_loop.safety_shield import (
    SafetyShield3D,
    ShieldDecision,
    project_body_to_world,
    select_aligned_target,
)

__all__ = [
    "VALID_EVAL_MODES",
    "ClosedLoopEvaluator",
    "EpisodeResult",
    "EpisodeSpec",
    "EvalConfig",
    "EvalSummary",
    "HTTPVLAPolicyAdapter",
    "OracleWaypointPolicy",
    "PerturbedNoisePolicy",
    "PolicyAction",
    "PolicyObservation",
    "SafetyShield3D",
    "ShieldDecision",
    "VLNPolicy",
    "project_body_to_world",
    "select_aligned_target",
]
