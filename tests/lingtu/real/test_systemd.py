from __future__ import annotations

import io
import json
import subprocess
import urllib.error
from dataclasses import replace
from typing import Any

import pytest

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.assembly.config.product import resolve_product_host_runtime
from lingtu.assembly.graph import ProcessSpec
from lingtu.real.systemd import (
    ServiceReadiness,
    Systemd,
    SystemdRunner,
    _ServiceInspector,
)
from lingtu.switch_contracts import ProcessError, ProcessFailed


class FakeControl:
    def __init__(
        self,
        active: set[str] | None = None,
        identities: dict[str, dict[str, int | str]] | None = None,
    ) -> None:
        self.active_targets = set(active or ())
        self.started: list[str] = []
        self.stopped: list[str] = []
        self._next_pid = 1000
        self.identities = dict(identities or {})
        for target in sorted(self.active_targets):
            self.identities.setdefault(target, self._new_identity())

    def _new_identity(self) -> dict[str, int | str]:
        self._next_pid += 1
        return {
            "pid": self._next_pid,
            "invocation_id": f"fake-invocation-{self._next_pid}",
        }

    def available(self, target: str) -> bool:
        return True

    def active(self, target: str) -> bool:
        return target in self.active_targets

    def identity(self, target: str) -> dict[str, int | str]:
        if target not in self.active_targets:
            raise ProcessError(f"target is not active: {target}")
        return dict(self.identities[target])

    def start(self, target: str, timeout_s: float) -> None:
        self.started.append(target)
        self.active_targets.add(target)
        self.identities[target] = self._new_identity()

    def stop(self, target: str, timeout_s: float) -> None:
        self.stopped.append(target)
        self.active_targets.discard(target)
        self.identities.pop(target, None)


class FakeReadiness:
    def __init__(self, fail: str | None = None) -> None:
        self.fail = fail
        self.calls: list[str] = []

    def wait(self, process: ProcessSpec, timeout_s: float) -> dict[str, Any]:
        self.calls.append(process.name)
        if process.name == self.fail:
            raise ProcessError(f"{process.name} readiness failed")
        return {"ready": True, "target": process.target}


def test_systemd_identity_returns_positive_pid_and_invocation_id() -> None:
    calls: list[list[str]] = []

    def run(command, **_kwargs):
        calls.append(command)
        return subprocess.CompletedProcess(
            command,
            0,
            stdout="MainPID=1234\nInvocationID=0123456789abcdef\n",
            stderr="",
        )

    identity = Systemd(use_sudo=False, runner=run).identity("lt-maps.service")

    assert identity == {"pid": 1234, "invocation_id": "0123456789abcdef"}
    assert calls == [
        [
            "systemctl",
            "show",
            "--property=MainPID",
            "--property=InvocationID",
            "lt-maps.service",
        ]
    ]


@pytest.mark.parametrize(
    "returncode,stdout",
    [
        (1, ""),
        (0, "MainPID=0\nInvocationID=0123456789abcdef\n"),
        (0, "MainPID=not-a-pid\nInvocationID=0123456789abcdef\n"),
        (0, "MainPID=1234\nInvocationID=\n"),
        (0, "MainPID=1234\n"),
    ],
)
def test_systemd_identity_rejects_failed_or_invalid_show_output(
    returncode: int,
    stdout: str,
) -> None:
    def run(command, **_kwargs):
        return subprocess.CompletedProcess(
            command,
            returncode,
            stdout=stdout,
            stderr="unit lookup failed" if returncode else "",
        )

    with pytest.raises(ProcessError, match=r"systemd identity failed for lt-maps\.service"):
        Systemd(use_sudo=False, runner=run).identity("lt-maps.service")


def _field_product():
    resolved = resolve_product_host_runtime("nav", "real", robot="unitree/go2")
    return compile_run_plan(
        resolved.product,
        resolved.env,
        robot="unitree/go2",
    )


def test_systemd_runner_dry_run_has_no_process_side_effects() -> None:
    control = FakeControl()
    readiness = FakeReadiness()

    report = SystemdRunner(control, readiness).apply(_field_product(), dry_run=True)

    assert report.ok is True
    assert report.status == "planned"
    assert report.planned == [
        "lt-lidar.service",
        "lt-slam.service",
        "lt-maps.service",
        "lt-nav.service",
        "lt-driver.service",
        "lt-host.service",
    ]
    assert control.started == []
    assert control.stopped == []
    assert readiness.calls == []


def test_systemd_runner_applies_plan_in_order_and_restarts_active_mode_driver() -> None:
    control = FakeControl(
        {
            "lt-driver.service",
            "lingtu-teleop-dds.service",
        }
    )
    readiness = FakeReadiness()

    report = SystemdRunner(control, readiness).apply(_field_product())

    assert report.ok is True
    assert report.status == "active"
    assert report.stop_evidence == {}
    assert control.stopped == ["lt-driver.service", "lingtu-teleop-dds.service"]
    assert control.started == [
        "lt-lidar.service",
        "lt-slam.service",
        "lt-maps.service",
        "lt-nav.service",
        "lt-driver.service",
        "lt-host.service",
    ]
    assert report.preserved == []
    assert readiness.calls == [
        "lidar",
        "slam",
        "maps",
        "nav",
        "driver",
        "host",
    ]


@pytest.mark.parametrize("localization_fails", [False, True])
def test_localization_barrier_precedes_maps_and_driver(localization_fails):
    plan = _field_product()
    control = FakeControl()
    localized = False

    class Readiness(FakeReadiness):
        def wait(self, process, timeout_s):
            if process.name == "maps":
                assert localized, "mapd waits for map-frame observations from localization"
            return super().wait(process, timeout_s)

    def on_ready(process):
        nonlocal localized
        if process.name == "slam":
            if localization_fails:
                raise RuntimeError("localization failed")
            localized = True

    runner = SystemdRunner(control, Readiness())

    if localization_fails:
        with pytest.raises(ProcessFailed, match="localization failed"):
            runner.apply(plan, on_process_ready=on_ready)
        assert "lt-maps.service" not in control.started
        assert "lt-driver.service" not in control.started
    else:
        assert runner.apply(plan, on_process_ready=on_ready).ok
        assert control.started.index("lt-slam.service") < control.started.index("lt-maps.service")


@pytest.mark.parametrize("activation_fails", [False, True])
def test_map_activation_precedes_map_observation_readiness(activation_fails):
    plan = _field_product()
    control = FakeControl()
    activated = False

    class Readiness(FakeReadiness):
        def wait(self, process, timeout_s):
            if process.name == "maps":
                assert activated, "new-map observations require the target map to be active"
            return super().wait(process, timeout_s)

    def on_started(process):
        nonlocal activated
        if process.name == "maps":
            assert process.target in control.started
            if activation_fails:
                raise RuntimeError("map activation failed")
            activated = True

    runner = SystemdRunner(control, Readiness())

    if activation_fails:
        with pytest.raises(ProcessFailed, match="map activation failed"):
            runner.apply(plan, on_process_started=on_started)
        assert "lt-driver.service" not in control.started
    else:
        assert runner.apply(plan, on_process_started=on_started).ok


def test_systemd_runner_rolls_back_only_processes_started_by_failed_transaction() -> None:
    control = FakeControl({"lt-driver.service"})
    readiness = FakeReadiness(fail="nav")

    with pytest.raises(ProcessFailed) as failure:
        SystemdRunner(control, readiness).apply(_field_product())

    report = failure.value.report
    assert report.status == "failed"
    assert report.error == "nav readiness failed"
    assert report.rolled_back == [
        "lt-nav.service",
        "lt-maps.service",
        "lt-slam.service",
        "lt-lidar.service",
    ]
    assert "lt-driver.service" not in control.active_targets
    assert "lt-driver.service" in control.stopped


def test_systemd_runner_rejects_stopping_its_own_systemd_unit() -> None:
    control = FakeControl()

    with pytest.raises(ProcessError, match=r"must run outside lt-host\.service"):
        SystemdRunner(
            control,
            FakeReadiness(),
            environment={"LINGTU_SYSTEMD_UNIT": "lt-host.service"},
        ).apply(_field_product())

    assert control.started == []
    assert control.stopped == []


def test_systemd_runner_inspect_does_not_probe_readiness_for_unavailable_unit() -> None:
    process = ProcessSpec(
        "video",
        "systemd",
        "lt-video.service",
        80,
        5,
        "mode",
        required=False,
    )

    class UnavailableControl(FakeControl):
        def available(self, target: str) -> bool:
            return False

    class RejectReadiness(FakeReadiness):
        def inspect(self, process: ProcessSpec) -> dict[str, Any]:
            raise AssertionError("readiness must not run for an unavailable unit")

    snapshot = SystemdRunner(UnavailableControl(), RejectReadiness()).inspect(process)

    assert snapshot == {
        "available": False,
        "active": False,
        "ready": False,
        "blockers": ["unit_unavailable"],
        "observed": {},
    }


def test_systemd_runner_stop_stops_all_mode_processes() -> None:
    product = _field_product()
    control = FakeControl({process.target for process in product.processes})

    report = SystemdRunner(control, FakeReadiness()).stop(product)

    assert report.ok is True
    assert report.stop_evidence == {}
    assert report.stopped == [
        "lt-host.service",
        "lt-nav.service",
        "lt-driver.service",
        "lt-maps.service",
        "lt-slam.service",
        "lt-lidar.service",
    ]
    assert "lt-driver.service" not in control.active_targets


def test_systemd_runner_quiesce_stops_all_conflicting_mode_targets() -> None:
    product = _field_product()
    control = FakeControl(set(product.stop_before_start))

    report = SystemdRunner(control, FakeReadiness()).quiesce(product)

    assert report.ok is True
    assert report.action == "quiesce"
    assert control.stopped == list(product.stop_before_start)
    assert control.active_targets == set()


def test_systemd_runner_quiesce_attempts_every_target_and_aggregates_stop_failures() -> None:
    product = _field_product()
    failed_targets = {product.stop_before_start[0], product.stop_before_start[-1]}

    class FailingStopControl(FakeControl):
        def stop(self, target: str, timeout_s: float) -> None:
            self.stopped.append(target)
            if target in failed_targets:
                raise RuntimeError(f"stop failed for {target}")
            self.active_targets.discard(target)

    control = FailingStopControl(set(product.stop_before_start))

    with pytest.raises(ProcessFailed) as failure:
        SystemdRunner(control, FakeReadiness()).quiesce(product)

    report = failure.value.report
    assert control.stopped == list(product.stop_before_start)
    assert report.ok is False
    assert report.status == "failed"
    for failed_target in failed_targets:
        assert f"{failed_target}: stop failed for {failed_target}" in (report.error or "")
    assert control.active_targets == failed_targets


@pytest.mark.parametrize("method", ["wait", "inspect"])
def test_service_readiness_probes_resolved_plan_target_after_catalog_change(monkeypatch, method) -> None:
    import lingtu.real.systemd as systemd_module

    process = _field_product().process("nav")
    current_spec = replace(
        systemd_module.service_spec("nav"),
        units=("updated-nav.service",),
        start_units=("updated-nav.service",),
        checks=("systemd",),
    )
    monkeypatch.setattr(systemd_module, "service_spec", lambda _service: current_spec)
    probes = []

    class Observer:
        def available(self, target):
            probes.append(("available", target))
            return True

        def active(self, target):
            probes.append(("active", target))
            return True

    inspector = _ServiceInspector(systemd=Observer())
    readiness = ServiceReadiness(inspector)
    detail = readiness.wait(process, 1.0) if method == "wait" else readiness.inspect(process)

    assert detail["ready"] is True
    assert probes == [("available", process.target), ("active", process.target)]

    probes.clear()
    assert inspector.status_details("nav", dds_check=False, http_check=False)["nav"]["ready"] is True
    assert probes == [("available", "updated-nav.service"), ("active", "updated-nav.service")]


def test_service_readiness_allows_inactive_navigation_when_data_is_safe() -> None:
    calls = []

    class Manager:
        def status_details(self, service, *, dds_check, http_check, target):
            calls.append((service, dds_check, http_check, target))
            return {
                service: {
                    "ready": True,
                    "blockers": [],
                    "observed": {
                        "http": {
                            "payload": {
                                "ready": False,
                                "motion_ready": False,
                                "data_ready": True,
                                "non_motion_safe": True,
                                "failed_modules": [],
                                "critical_failed_modules": [],
                            }
                        }
                    },
                }
            }

    process = ProcessSpec(
        name="gateway",
        manager="systemd",
        target="lt-host.service",
        order=1,
        timeout_s=1,
        lifecycle="mode",
    )
    readiness = ServiceReadiness(
        manager=Manager(),
        sleep=lambda _seconds: None,
        monotonic=lambda: 0.0,
    )

    detail = readiness.wait(process, 1.0)

    assert calls == [("gateway", False, True, process.target)]
    assert detail["ready"] is True
    assert detail["observed"]["http"]["payload"]["motion_ready"] is False


@pytest.mark.parametrize("data_ready,non_motion_safe", [(True, True), (False, False)])
def test_service_http_accepts_started_host(monkeypatch: pytest.MonkeyPatch, data_ready, non_motion_safe) -> None:
    payload = {
        "startup_state": "ready",
        "ready": False,
        "motion_ready": False,
        "data_ready": data_ready,
        "non_motion_safe": non_motion_safe,
        "failed_modules": [],
        "critical_failed_modules": [],
    }

    def urlopen(*_args: Any, **_kwargs: Any) -> None:
        raise urllib.error.HTTPError(
            "http://127.0.0.1:5050/ready",
            503,
            "Service Unavailable",
            {},
            io.BytesIO(json.dumps(payload).encode("utf-8")),
        )

    monkeypatch.setattr("lingtu.real.systemd.urllib.request.urlopen", urlopen)
    blockers: list[str] = []

    observed = _ServiceInspector._http("gateway", blockers)

    assert blockers == []
    assert observed["ok"] is True
    assert observed["status_code"] == 503
    assert observed["payload"] == payload


def test_service_http_rejects_unfinished_host(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    payload = {
        "startup_state": "starting",
        "ready": False,
        "motion_ready": False,
        "data_ready": True,
        "non_motion_safe": False,
        "failed_modules": [],
        "critical_failed_modules": [],
    }

    def urlopen(*_args: Any, **_kwargs: Any) -> None:
        raise urllib.error.HTTPError(
            "http://127.0.0.1:5050/ready",
            503,
            "Service Unavailable",
            {},
            io.BytesIO(json.dumps(payload).encode("utf-8")),
        )

    monkeypatch.setattr("lingtu.real.systemd.urllib.request.urlopen", urlopen)
    blockers: list[str] = []

    observed = _ServiceInspector._http("gateway", blockers)

    assert observed["ok"] is False
    assert "http_startup_not_ready:starting" in blockers
    assert "http_status:503" in blockers


@pytest.mark.parametrize("service,blocked", [("driver", False), ("camera", False), ("maps", False), ("slam", False), ("gnss", False)])
def test_service_startup_distinguishes_driver_motion_state(tmp_path, service, blocked):
    from lingtu.real.service_catalog import service_spec

    path = tmp_path / "status.json"
    path.write_text(json.dumps({"ready": False, "status": "error"}), encoding="utf-8")
    spec = replace(service_spec(service), files=(str(path),))
    inspector = _ServiceInspector(now=lambda: path.stat().st_mtime)
    blockers = []
    observed = inspector._status_files(spec, blockers)
    assert observed["files"][0]["ready"] is False
    assert observed["files"][0]["status"] == "error"
    assert bool(blockers) is blocked


def test_driver_startup_still_requires_current_status(tmp_path):
    from lingtu.real.service_catalog import service_spec

    path = tmp_path / "status.json"
    path.write_text(json.dumps({"ready": False, "status": "error"}), encoding="utf-8")
    spec = replace(service_spec("driver"), files=(str(path),))
    inspector = _ServiceInspector(now=lambda: path.stat().st_mtime + 10)
    blockers = []
    inspector._status_files(spec, blockers)
    assert blockers == [f"status_file_stale:{path}"]


def test_systemd_runner_stops_restarting_unit_during_conflict_cleanup() -> None:
    calls: list[list[str]] = []
    states = {"lt-camera.service": "activating"}

    def run(command, **_kwargs):
        calls.append(command)
        if command[:4] == ["systemctl", "show", "-p", "ActiveState"]:
            unit = command[-1]
            return subprocess.CompletedProcess(command, 0, stdout=f"{states.get(unit, 'inactive')}\n", stderr="")
        if command[:2] == ["systemctl", "is-active"]:
            unit = command[-1]
            return subprocess.CompletedProcess(command, 0 if states.get(unit) == "active" else 3, stdout="", stderr="")
        if command[:2] == ["systemctl", "stop"]:
            states[command[-1]] = "inactive"
            return subprocess.CompletedProcess(command, 0, stdout="", stderr="")
        if command[:2] == ["systemctl", "start"]:
            states[command[-1]] = "active"
            return subprocess.CompletedProcess(command, 0, stdout="", stderr="")
        if command[:4] == ["systemctl", "show", "-p", "LoadState"]:
            return subprocess.CompletedProcess(command, 0, stdout="loaded\n", stderr="")
        return subprocess.CompletedProcess(command, 0, stdout="", stderr="")

    manager = Systemd(use_sudo=False, runner=run, sleep=lambda _s: None, monotonic=lambda: 0.0)
    assert manager.active("lt-camera.service") is False
    assert manager.stopping_needed("lt-camera.service") is True

    plan = _field_product()
    plan = replace(plan, stop_before_start=("lt-camera.service",))
    runner = SystemdRunner(manager, FakeReadiness())
    assert runner.quiesce(plan).stopped == ["lt-camera.service"]
    assert ["systemctl", "stop", "lt-camera.service"] in calls
    assert states["lt-camera.service"] == "inactive"
