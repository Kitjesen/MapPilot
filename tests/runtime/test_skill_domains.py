"""Domain skill contracts describe the existing execution and result boundaries."""

import json

from decision.modules.semantic_planner import SemanticPlannerModule
from nav.skills.skills_module import NavSkills


def test_navigation_contract_separates_coordinates_requests_and_tasks():
    nav = NavSkills()
    tools = {info.func_name: info.to_tool() for info in nav.get_skill_infos()}
    coordinates = tools["navigate_to"]["inputSchema"]["properties"]
    assert "metres" in coordinates["x"]["description"]
    assert "radians" in coordinates["yaw"]["description"]
    assert "fresh map-frame" in coordinates["z"]["description"]
    assert "not the submission request_id" in tools["cancel_mission"]["description"]
    result_tool = tools["get_navigation_result"]
    result = json.loads(nav.get_navigation_result("unknown-request"))
    assert result_tool["annotations"] == {"readOnlyHint": True}
    assert set(result_tool["outputSchema"]["required"]) <= result.keys()
    assert not result["found"]
    assert result["reason"] == "request_not_owned_by_nav_skills"


def test_semantic_contract_distinguishes_parsing_grounding_and_execution():
    planner = SemanticPlannerModule()
    tools = {info.func_name: info.to_tool() for info in planner.get_skill_infos()}
    for name in ("decompose_task", "resolve_task_step", "get_scene_objects", "get_planner_status"):
        assert tools[name]["annotations"] == {"readOnlyHint": True}
    assert "send_instruction" not in tools
    assert "not a completed model request" in tools["decompose_task"]["description"]
    assert "neither checks an executable route nor publishes motion" in tools["resolve_task_step"]["description"]


def test_documentation_extractor_retains_configured_and_bare_skills():
    from tools.docs.extract_api_docs import extract_skills

    inventory = {(entry["class_name"], entry["method_name"]): entry for entry in extract_skills()}
    assert ("NavSkills", "get_navigation_result") in inventory
    assert ("AgentPlannerModule", "run_agent_task") in inventory
