"""Semantic planning stack."""

from __future__ import annotations

import logging

from runtime.host import HostBuilder
from runtime.plugin_resolution import stack_module

from .conversation import conversation
from .memory import DEFAULT_SEMANTIC_DIR

logger = logging.getLogger(__name__)


def planner(
    llm: str = "kimi",
    save_dir: str = "",
    enable_semantic_planning: bool = True,
    *,
    llm_model: str = "",
    llm_base_url: str = "",
    llm_api_key_env: str = "",
    llm_timeout_sec: float = 10.0,
    vision_service_url: str = "",
    person_text_model_path: str = "",
    person_text_device: str = "auto",
    person_appearance_model: str = "",
    person_appearance_device: str = "auto",
    person_appearance_cpu_threads: int = 4,
    person_appearance_min_similarity: float = 0.65,
    person_appearance_margin: float = 0.03,
    visual_search: bool = False,
    allow_live_mapless: bool = False,
    approach_distance: float = 0.5,
    verification_timeout_s: float = 20.0,
    visual_search_timeout_s: float = 20.0,
    visual_search_recheck_s: float = 7.0,
    streaming_visual_search: bool = False,
    visual_search_prefetch_m: float = 3.0,
    fast_vision_url: str = "",
    vla_policy_url: str = "",
    agent_timeout_sec: float = 120.0,
    scout_enabled: bool | None = None,
    **config,
) -> HostBuilder:
    """Build visual following with optional semantic goal resolution."""
    bp = HostBuilder()
    save_dir = save_dir or DEFAULT_SEMANTIC_DIR

    try:
        LLMModule = stack_module(
            "llm",
            "pluggable",
            seed_group="llm",
            fallback="decision.modules.llm.LLMModule",
        )
        bp.add(
            LLMModule,
            alias="LLMModule",
            backend=llm,
            model=llm_model,
            base_url=llm_base_url,
            api_key_env=llm_api_key_env,
            timeout_sec=llm_timeout_sec,
        )
    except ImportError as e:
        logger.warning("LLM module not available: %s", e)

    if enable_semantic_planning:
        try:
            SemanticPlannerModule = stack_module(
                "semantic_planner",
                "default",
                seed_group="decision",
                fallback="decision.modules.semantic_planner.SemanticPlannerModule",
            )
            bp.add(
                SemanticPlannerModule,
                alias="SemanticPlannerModule",
                save_dir=save_dir,
                llm_backend=llm,
                llm_model=llm_model,
                llm_base_url=llm_base_url,
                llm_api_key_env=llm_api_key_env,
                llm_timeout_sec=llm_timeout_sec,
                approach_distance=approach_distance,
                verification_timeout_s=verification_timeout_s,
                visual_search=visual_search,
                allow_live_mapless=allow_live_mapless,
                visual_search_timeout_s=visual_search_timeout_s,
                visual_search_recheck_s=visual_search_recheck_s,
                streaming_visual_search=streaming_visual_search,
                visual_search_prefetch_m=visual_search_prefetch_m,
                fast_vision_url=fast_vision_url,
                vla_policy_url=vla_policy_url,
                persist_scene_memory=bool(config.get("persist_scene_memory", True)),
                product_session_id=str(config.get("product_session_id", "")),
            )
            eff_scout = bool(enable_semantic_planning) if scout_enabled is None else bool(scout_enabled)
            bp.merge(conversation(
                llm,
                llm_model=llm_model,
                llm_base_url=llm_base_url,
                llm_api_key_env=llm_api_key_env,
                llm_timeout_sec=llm_timeout_sec,
                agent_timeout_sec=agent_timeout_sec,
                scout_enabled=eff_scout,
            ))
        except ImportError as e:
            logger.warning("Semantic planner not available: %s", e)

    VisualServoModule = stack_module(
        "visual_servo",
        "default",
        seed_group="decision",
        fallback="decision.modules.visual_servo.VisualServoModule",
    )
    bp.add(
        VisualServoModule, alias="VisualServoModule",
        vision_service_url=vision_service_url,
        person_text_model_path=person_text_model_path,
        person_text_device=person_text_device,
        person_appearance_model=person_appearance_model,
        person_appearance_device=person_appearance_device,
        person_appearance_cpu_threads=person_appearance_cpu_threads,
        person_appearance_min_similarity=person_appearance_min_similarity,
        person_appearance_margin=person_appearance_margin,
    )

    return bp
