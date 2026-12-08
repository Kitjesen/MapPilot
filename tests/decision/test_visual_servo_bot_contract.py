from decision.modules.visual_servo import VisualServoModule


def test_visual_servo_exposes_structured_bot_contracts():
    module = VisualServoModule()
    infos = {info.func_name: info for info in module.get_skill_infos()}

    assert infos["follow_person"].output_schema["type"] == "object"
    assert infos["stop_servo"].output_schema["type"] == "object"
    assert infos["get_servo_status"].output_schema["type"] == "object"
    assert infos["get_servo_status"].read_only is True

    status = module.get_servo_status()
    assert status["available_operations"] == ["find", "follow"]


# Observations and status rate limits must survive wall-clock NTP steps.
def test_visual_servo_clock_resilience(monkeypatch):
    from runtime.msgs.geometry import Pose, PoseStamped, Vector3
    from runtime.msgs.semantic import SemanticObservation

    mono = [200.0]
    wall = [2000.0]
    monkeypatch.setattr("decision.modules.visual_servo.time.monotonic", lambda: mono[0])
    monkeypatch.setattr("decision.modules.visual_servo.time.time", lambda: wall[0])

    mod = VisualServoModule(lost_timeout=5.0)
    statuses = []
    mod.servo_status.subscribe(statuses.append)

    # Sensor source_ts lags host wall clock by 919s (e.g., NTP jump on RTC-less board).
    mod._on_observation(
        SemanticObservation(
            sequence=1,
            source_ts=1081.0,
            completed_ts=wall[0],
            source_generation=1,
            map_id="map-a",
            content_epoch=1,
            status="negative",
            robot_pose=PoseStamped(pose=Pose(position=Vector3(0.0, 0.0, 0.0)), ts=1081.0, frame_id="map"),
            detections=(),
        )
    )
    assert mod._latest_observation_source_ts == 1081.0
    assert mod._last_perception_time == 200.0

    # Backward wall-clock jump must not freeze _publish_status rate limiting.
    mod._publish_status(force=True)
    count_before = len(statuses)
    wall[0] -= 600.0
    mono[0] += 0.6
    mod._publish_status()
    assert len(statuses) == count_before + 1
