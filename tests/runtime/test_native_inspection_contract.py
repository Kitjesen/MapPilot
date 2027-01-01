from pathlib import Path

from lingtu.assembly.config.product import resolve_product_host_config
from message.topics import TOPICS
from nav.adapters.native import inspection_store as native_inspection
from runtime.tf.frames import TOPIC_ALLOWED_FRAME_IDS


def test_inspection_profile_does_not_enable_python_patrol_runtime() -> None:
    config = resolve_product_host_config(
        "nav", "real", robot="doso/thunder_v4", product_variant="semantic"
    )

    assert "enable_patrol_routes" not in config
    assert "enable_scheduler" not in config


def test_typed_inspection_topics_are_canonical() -> None:
    assert not hasattr(TOPICS, "inspection_command")
    assert not hasattr(TOPICS, "inspection_ack")
    assert TOPICS.inspection_task_request == "/nav/inspection/task/request"
    assert TOPICS.inspection_task_ack == "/nav/inspection/task/ack"
    assert TOPICS.inspection_status == "/nav/inspection/status"
    assert TOPICS.inspection_evidence_request == "/nav/inspection/evidence/request"
    assert TOPICS.inspection_evidence_result == "/nav/inspection/evidence/result"
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.inspection_task_request] == ("map",)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.inspection_task_ack] == ("map",)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.inspection_status] == ("map",)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.inspection_evidence_request] == ("map",)
    assert TOPIC_ALLOWED_FRAME_IDS[TOPICS.inspection_evidence_result] == ("map",)


def test_inspection_task_events_are_ordered_native_facts() -> None:
    from message.topics import dds_topic_name, topic_spec

    topic = TOPICS.inspection_task_event
    assert topic == "/nav/inspection/task/event"
    assert TOPIC_ALLOWED_FRAME_IDS[topic] == ("map",)
    assert topic_spec(topic).dds_topic == "rt/nav/inspection/task/event"
    assert dds_topic_name(topic) == "rt/nav/inspection/task/event"

    idl = Path("src/message/idl/inspection.idl").read_text(encoding="utf-8")
    executor = Path("src/kernels/nav/inspection_core/src/executor.rs").read_text(encoding="utf-8")
    navd_root = Path("src/kernels/nav/nav_rt/src/bin")
    navd_bin = "\n".join(
        [
            (navd_root / "navd.rs").read_text(encoding="utf-8"),
            *(
                p.read_text(encoding="utf-8")
                for p in sorted((navd_root / "navd").rglob("*.rs"))
                if p.name != "tests.rs"
            ),
        ]
    )
    assert "struct InspectionTaskEvent" in idl
    assert "pub struct TaskEventOutbox" in executor
    assert "event.sequence != self.next_sequence" in executor
    assert "pub fn flush<F>" in executor
    assert "topics::INSPECTION_TASK_EVENT.wire_key" in navd_bin
    assert "self.inspection_exec.take_task_events()" in navd_bin
    assert "insp_event_pub.publish(&msg::InspectionTaskEvent" in navd_bin


def test_inspection_evidence_dds_contract_is_complete() -> None:
    from message.topics import dds_topic_name, topic_spec

    request_topic = TOPICS.inspection_evidence_request
    result_topic = TOPICS.inspection_evidence_result
    expected = {
        request_topic: ("rt/nav/inspection/evidence/request", "InspectionEvidenceRequest"),
        result_topic: ("rt/nav/inspection/evidence/result", "InspectionEvidenceResult"),
    }

    for topic, (wire_topic, type_name) in expected.items():
        spec = topic_spec(topic)
        assert spec is not None
        assert spec.type_name == type_name
        assert spec.dds_topic == wire_topic
        assert spec.idl_type == f"lingtu.dds.{type_name}"
        assert dds_topic_name(topic) == wire_topic


def test_native_inspection_library_candidates_cover_repo_and_deployed_builds(
    monkeypatch,
) -> None:
    monkeypatch.delenv("LINGTU_INSPECTION_LIBRARY", raising=False)

    candidates = native_inspection._library_candidates()
    repo_root = Path(native_inspection.__file__).resolve().parents[4]
    library_name = native_inspection._library_names()[0]

    assert repo_root / "build" / "nav_endpoint" / "inspection" / library_name in candidates
    assert repo_root / "build" / "nav_endpoint" / "inspection" / "Release" / library_name in candidates
    assert Path("/opt/lingtu/current/lib") / library_name in candidates
