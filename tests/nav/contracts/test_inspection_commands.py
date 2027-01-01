from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
INSPECTION_CORE = ROOT / "src" / "kernels" / "nav" / "inspection_core"
INSPECTION_CARGO = INSPECTION_CORE / "Cargo.toml"
INSPECTION_EXECUTOR = INSPECTION_CORE / "src" / "executor.rs"
INSPECTION_STORE = INSPECTION_CORE / "src" / "store.rs"
INSPECTION_TYPES = INSPECTION_CORE / "src" / "types.rs"
INSPECTION_TESTS = INSPECTION_CORE / "src" / "tests.rs"
NAV_RT = ROOT / "src" / "kernels" / "nav" / "nav_rt"
NAV_RT_CARGO = NAV_RT / "Cargo.toml"
NAVD_BIN = NAV_RT / "src" / "bin" / "navd.rs"
NAV_CLIENT_C_API = ROOT / "src" / "kernels" / "nav" / "nav_client" / "src" / "nav_client_c_api.rs"
BUILD_SCRIPT = ROOT / "scripts" / "build" / "build_nav_endpoint.sh"
INSPECTION_README = ROOT / "src" / "nav" / "inspection" / "README.md"


def _read(path: Path) -> str:
    assert path.is_file(), f"expected file to exist: {path.relative_to(ROOT)}"
    parts = [path.read_text(encoding="utf-8")]
    sub = path.with_suffix("")
    if path.suffix == ".rs" and sub.is_dir():
        for child in sorted(sub.rglob("*.rs")):
            if child != path and child.name != "tests.rs":
                parts.append(child.read_text(encoding="utf-8"))
    return "\n".join(parts)


def _block_after(source: str, start: str, end: str) -> str:
    assert start in source, f"missing block start: {start}"
    tail = source.split(start, 1)[1]
    assert end in tail, f"missing block end after {start}: {end}"
    return tail.split(end, 1)[0]


def test_declares_transport_free_inspection_core_crate() -> None:
    assert not (ROOT / "src" / "nav" / "cpp" / "endpoint").exists()
    assert not (ROOT / "src" / "nav" / "cpp" / "client").exists()
    assert INSPECTION_CARGO.is_file()
    assert INSPECTION_EXECUTOR.is_file()
    assert INSPECTION_STORE.is_file()
    assert INSPECTION_TYPES.is_file()

    deps_tail = _read(INSPECTION_CARGO).split("[dependencies]", 1)[1].strip()
    assert deps_tail == ""


def test_adds_focused_rust_tests_for_inspection_core() -> None:
    test_source = _read(INSPECTION_TESTS)
    assert "Executor" in test_source
    assert "Store" in test_source


def test_navd_publishes_inspection_task_ack_events_and_status() -> None:
    navd = _read(NAVD_BIN)

    assert "topics::INSPECTION_TASK_REQUEST.wire_key" in navd
    assert "topics::INSPECTION_TASK_ACK.wire_key" in navd
    assert "topics::INSPECTION_TASK_EVENT.wire_key" in navd
    assert "topics::INSPECTION_STATUS.wire_key" in navd
    assert "topics::INSPECTION_EVIDENCE_RESULT.wire_key" in navd

    handler = _block_after(navd, "fn handle_inspection_request(", "fn tick_inspection(")
    assert "pubs.insp_ack.publish(&msg::InspectionTaskAck" in handler


def test_nav_rt_cargo_builds_inspection_core_into_navd() -> None:
    cargo = _read(NAV_RT_CARGO)

    assert 'name = "navd"' in cargo
    assert 'lingtu_inspection_core_rs = { path = "../inspection_core" }' in cargo


def test_linux_endpoint_build_script_runs_inspection_core_cargo_tests() -> None:
    script = _read(BUILD_SCRIPT)

    assert "cargo build -p lingtu_nav_rt -p lingtu_nav_client -p lingtu_inspection_core_rs" in script
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in script
    assert "lingtu_inspection" in script


def test_navd_delegates_inspection_lifecycle_to_inspection_executor() -> None:
    navd = _read(NAVD_BIN)
    handler = _block_after(navd, "fn handle_inspection_request(", "fn tick_inspection(")

    assert "enums::InspectionCommandKind::START" in handler
    assert "self.inspection_exec.start(" in handler
    assert "enums::InspectionCommandKind::PAUSE" in handler
    assert "enums::InspectionCommandKind::RESUME" in handler
    assert "enums::InspectionCommandKind::CANCEL" in handler

    stop_block = _block_after(
        handler,
        "enums::InspectionCommandKind::PAUSE | enums::InspectionCommandKind::CANCEL =>",
        "enums::InspectionCommandKind::RESUME =>",
    )
    assert "self.inspection_exec.request_pause(" in stop_block
    assert "self.inspection_exec.request_cancel(" in stop_block
    assert 'self.cancel_active_goal(if is_pause { "inspection_paused" } else { "inspection_cancelled" }, pubs);' in stop_block
    assert "self.inspection_exec.commit_pause(now_s);" in stop_block
    assert "self.inspection_exec.commit_cancel(now_s);" in stop_block
    assert stop_block.index("request_pause") < stop_block.index("cancel_active_goal")
    assert stop_block.index("request_cancel") < stop_block.index("cancel_active_goal")
    assert stop_block.index("cancel_active_goal") < stop_block.index("commit_pause")
    assert stop_block.index("cancel_active_goal") < stop_block.index("commit_cancel")


def test_inspection_core_stays_transport_free() -> None:
    combined = "\n".join(
        _read(path) for path in (INSPECTION_EXECUTOR, INSPECTION_STORE, INSPECTION_TYPES)
    )
    forbidden_tokens = (
        "lingtu_zenoh_bus",
        "BusSession",
        "dds_",
        "dds/dds.h",
        "lingtu_dds_",
        "nav_dds_runtime",
    )
    for token in forbidden_tokens:
        assert token not in combined


def test_taskless_inspection_client_and_endpoint_wire_are_removed() -> None:
    c_api = _read(NAV_CLIENT_C_API)
    navd = _read(NAVD_BIN)
    combined = c_api + "\n" + navd

    for token in (
        "lingtu_dds_InspectionCommandRequest",
        "lingtu_dds_InspectionCommandAck",
        "InspectionCommandRequest",
        "InspectionCommandAck",
        "InspectionCommandWireVersion",
        "lingtu_nav_client_start_inspection(",
        "lingtu_nav_client_pause_inspection(",
        "lingtu_nav_client_resume_inspection(",
        "lingtu_nav_client_cancel_inspection(",
    ):
        assert token not in combined

    for symbol in (
        "lingtu_nav_client_start_inspection_task",
        "lingtu_nav_client_pause_inspection_task",
        "lingtu_nav_client_resume_inspection_task",
        "lingtu_nav_client_cancel_inspection_task",
    ):
        assert symbol in c_api


def test_inspection_readme_documents_pure_rust_owner() -> None:
    readme = _read(INSPECTION_README)

    assert "inspection_core" in readme or "lingtu_inspection_core_rs" in readme
