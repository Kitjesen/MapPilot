from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAV_RT_ROOT = ROOT / "src/kernels/nav/nav_rt"
NAVD_BIN = NAV_RT_ROOT / "src/bin/navd.rs"
NAVD_CARGO = NAV_RT_ROOT / "Cargo.toml"
NAVD_E2E = NAV_RT_ROOT / "tests/integration/navd_e2e.rs"
BUILD_SCRIPT = ROOT / "scripts/build/build_nav_endpoint.sh"
GATEWAY_RUNTIME_STATUS = ROOT / "src/gateway/navigation/status.py"
GATEWAY_STATUS_ROUTES = ROOT / "src/gateway/routes/health.py"


def _read(path: Path) -> str:
    assert path.exists(), f"expected file to exist: {path.relative_to(ROOT)}"
    return path.read_text(encoding="utf-8", errors="ignore")


def _block_after(source: str, start: str, end: str) -> str:
    assert start in source, f"missing block start: {start}"
    tail = source.split(start, 1)[1]
    assert end in tail, f"missing block end after {start}: {end}"
    return tail.split(end, 1)[0]


def test_declares_transport_free_control_loop_health_core_and_behavior_test() -> None:
    navd_bin = _read(NAVD_BIN)
    e2e_test = _read(NAVD_E2E)

    for marker in (
        "loop_overrun_history: VecDeque<f64>",
        "loop_history_first_seq: u64",
        "let overrun_ms = elapsed",
        "rt.loop_overrun_history.push_back(overrun_ms);",
        '"control_loop_health": control_loop_health',
        '"total_samples": self.counters.ticks',
        '"first_sequence": self.loop_history_first_seq',
        '"overruns_ms": overruns_slice',
    ):
        assert marker in navd_bin

    assert "CARGO_BIN_EXE_navd" in e2e_test


def test_navd_observes_each_completed_tick() -> None:
    navd_bin = _read(NAVD_BIN)
    loop = _block_after(
        navd_bin,
        "while !STOP_REQUESTED.load(Ordering::Relaxed)",
        "// Motion-safe shutdown:",
    )

    control_idx = loop.index("let final_cmd = rt.compute_control(")
    elapsed_idx = loop.index("let elapsed = loop_start.elapsed();")
    overrun_idx = loop.index("let overrun_ms = elapsed")
    push_idx = loop.index("rt.loop_overrun_history.push_back(overrun_ms);")
    assert control_idx < elapsed_idx < overrun_idx < push_idx


def test_status_publisher_samples_health_and_writer_emits_full_public_json() -> None:
    navd_bin = _read(NAVD_BIN)
    status_fn = _block_after(navd_bin, "fn write_status_file(&self, path: &Path)", "fn sample_straight_line(")

    assert "let overruns_slice: Vec<f64> = self.loop_overrun_history.iter().copied().collect();" in status_fn
    assert "let control_loop_health = json!({" in status_fn
    for json_key in (
        "control_loop_health",
        "total_samples",
        "history",
        "first_sequence",
        "overruns_ms",
        "overruns",
    ):
        assert f'"{json_key}":' in status_fn
    assert 'path.with_extension("json.tmp")' in status_fn
    assert "fs::rename(&tmp, path)" in status_fn


def test_both_cmake_surfaces_build_core_and_register_focused_test() -> None:
    cargo = _read(NAVD_CARGO)

    assert 'name = "navd"' in cargo
    assert 'path = "src/bin/navd.rs"' in cargo
    assert NAVD_E2E.is_file()
    assert not (ROOT / "src/nav/cpp/endpoint").exists()
    assert not (ROOT / "tests/nav/cpp/endpoint").exists()


def test_linux_endpoint_build_gate_requires_control_loop_health_ctest() -> None:
    script = _read(BUILD_SCRIPT)
    assert "cargo test -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_inspection_core_rs" in script


def test_gateway_obeys_native_hold_and_projects_health_metrics() -> None:
    runtime_status = _read(GATEWAY_RUNTIME_STATUS)
    routes = _read(GATEWAY_STATUS_ROUTES)
    assert '"native_control_loop_health_unavailable"' not in runtime_status

    assert '"native_control_loop_unhealthy"' not in runtime_status
    assert 'snapshot.get("control_loop_health")' in runtime_status
    assert 'control_authority.get("resume_required") is True' in runtime_status
    assert 'control_loop_health.get("healthy") is not True' not in runtime_status
    assert '"control_loop_health": control_loop_health' in runtime_status

    metrics = _block_after(
        routes,
        '"/api/v1/metrics"',
        '"map": {',
    )
    assert "read_navigation_status()" in metrics
    assert 'nav_endpoint.get("tick_hz")' in metrics
    assert 'nav_endpoint.get("control_loop_health")' in metrics
    assert '"navigation": {' in metrics
    assert '"control_loop_health": dict(control_loop_health)' in metrics
