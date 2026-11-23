import json

import pytest
from sim.scripts.mujoco.brainstem_cts_v39 import (
    DEPLOYED_PROFILE,
    REFERENCE_PROFILE,
    simulation_profile,
)


def test_reference_sim_profile_only_substitutes_walking_gains(tmp_path):
    profile_dir = tmp_path / "thunder/profiles"
    profile_dir.mkdir(parents=True)
    original = {
        "name": DEPLOYED_PROFILE,
        "description": "Deployed CTS v39",
        "modelPath": "model/deployed.onnx",
        "inferKp": [90, 120, 120] * 4 + [0] * 4,
        "inferKd": [7, 12, 12] * 4 + [1] * 4,
        "standUpKp": [200] * 16,
        "actionLowerLimits": [0.0] * 16,
        "forceZeroWheelOnStop": False,
    }
    source = profile_dir / f"{DEPLOYED_PROFILE}.json"
    source.write_text(json.dumps(original), encoding="utf-8")
    deployed = simulation_profile(tmp_path, gains="deployed")
    reference = simulation_profile(tmp_path, gains="reference")
    assert reference["name"] == REFERENCE_PROFILE
    assert reference["inferKp"] == [120] * 12 + [0] * 4
    assert reference["inferKd"] == [8] * 12 + [1] * 4
    assert deployed["inferKp"] == original["inferKp"]
    assert deployed["inferKd"] == original["inferKd"]
    assert deployed["modelPath"] == reference["modelPath"]
    assert all(
        value == deployed[key]
        for key, value in reference.items()
        if key not in {"name", "description", "inferKp", "inferKd"}
    )
    assert json.loads(source.read_text(encoding="utf-8")) == original
    with pytest.raises(ValueError, match="gains must be"):
        simulation_profile(tmp_path, gains="unknown")
