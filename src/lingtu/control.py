"""Switch, report, and stop one Product for one Robot in real or sim."""

from __future__ import annotations

import argparse
import json
import os
import urllib.error
import urllib.request
from collections.abc import Iterator, Mapping
from contextlib import contextmanager, nullcontext
from contextvars import ContextVar
from pathlib import Path
from typing import Any

import lingtu.sim.switch as sim_switch
from lingtu.assembly.compile_plan import compile_profile_run_plan, compile_run_plan
from lingtu.assembly.config.native_navigation import local_planner_name
from lingtu.mode_controller import DEFAULT_MODE, DEFAULT_PROFILE, MODES, PROFILES, parse_initial_pose
from lingtu.product_lock import (
    CURRENT_RUN_FILE_NAME,
    ProductControlLock,
    resolve_current_run_path,
    resolve_product_state_dir,
)
from lingtu.products import product_name
from lingtu.real.switch import start_real_stack, stop_real_stack
from lingtu.real.systemd import SystemdRunner
from lingtu.run_plan import CURRENT_RUN_SCHEMA, RunPlan
from lingtu.sim.daemon import ensure_sim_supervisor
from lingtu.sim.supervisor import SimulationSupervisorClient, SimulationSupervisorError
from lingtu.switch_contracts import (
    InitialPose,
    ProcessFailed,
    ProcessReport,
    SwitchFailed,
    SwitchReport,
    SwitchRequest,
    is_product_session_id,
)

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
_SIM_SUPERVISOR_START_TIMEOUT_S = 30.0


class _CurrentProductNotFound(RuntimeError):
    pass


class ProductControl:
    """Public Product lifecycle for one fixed Robot and Env."""

    def __init__(
        self,
        runner: SystemdRunner | None = None,
        *,
        robot: str | None = None,
        env: str | None = None,
        env_config: Mapping[str, Any] | None = None,
        process_env: Mapping[str, str] | None = None,
        simulation_runner: sim_switch.SimSwitchRunner | None = None,
    ) -> None:
        self._runner_impl = runner
        self._simulation_runner_impl = simulation_runner
        self._process_env = process_env if process_env is not None else os.environ
        self.env = _env_name(env or self._process_env.get("LINGTU_ENV") or "real")
        self.robot = str(
            robot or self._process_env.get("LINGTU_ROBOT") or ""
        ).strip()
        self._env_config = dict(env_config or {})
        if self.env == "sim" and "backend" not in self._env_config:
            env_backend = str(
                self._process_env.get("LINGTU_ENV_BACKEND")
                or self._process_env.get("LINGTU_SIM_BACKEND")
                or ""
            ).strip()
            if env_backend:
                self._env_config["backend"] = env_backend
        self._mutation_state_dir: ContextVar[Path | None] = ContextVar(
            f"lingtu_product_control_state_dir_{id(self)}",
            default=None,
        )

    @contextmanager
    def _mutation(
        self,
        state_dir: str | Path | None = None,
    ) -> Iterator[Path]:
        """Serialize lifecycle effects across callers and nested switch callbacks."""

        inherited = self._mutation_state_dir.get()
        lock = ProductControlLock(
            state_dir if state_dir is not None else inherited,
            environment=self._process_env,
        )
        token = self._mutation_state_dir.set(lock.state_dir)
        try:
            with lock:
                yield lock.state_dir
        finally:
            self._mutation_state_dir.reset(token)

    def _resolve(
        self,
        product: str | None = None,
        *,
        product_variant: str | None = None,
        local_planner: str | None = None,
        parameter_overrides: Mapping[str, Any] | None = None,
    ) -> RunPlan:
        """Resolve one Product inside this control plane's fixed Env."""

        requested_product = str(
            product or self._process_env.get("LINGTU_PRODUCT") or ""
        ).strip()
        if not requested_product:
            raise RuntimeError("LINGTU_PRODUCT is required for Product control")
        selected_product = product_name(requested_product)
        plan = compile_run_plan(
            selected_product,
            self.env,
            robot=self.robot or None,
            local_planner=local_planner,
            env_config=self._env_config or None,
            product_variant=product_variant,
            parameter_overrides=parameter_overrides,
        )
        self._require_plan_robot(plan)
        return plan

    def up(
        self,
        *,
        profile: str = DEFAULT_PROFILE,
        gateway_impl: str | None = None,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """Launch the persistent runtime stack once in default teleop_avoid mode."""

        clean_profile = str(profile or DEFAULT_PROFILE).strip().lower()
        if clean_profile not in PROFILES:
            raise ValueError(f"profile must be one of {', '.join(PROFILES)}, got {profile!r}")
        raw_gateway_impl = (
            gateway_impl
            if gateway_impl is not None
            else str(self._process_env.get("LINGTU_GATEWAY_IMPL") or "").strip() or None
        )
        clean_gateway_impl: str | None = None
        if raw_gateway_impl is not None:
            clean_gateway_impl = str(raw_gateway_impl).strip().lower()
            if clean_gateway_impl not in {"python", "rust"}:
                raise ValueError(f"gateway_impl must be 'python' or 'rust', got {raw_gateway_impl!r}")
        plan = compile_profile_run_plan(
            clean_profile,
            self.env,
            robot=self.robot or None,
            env_config=self._env_config or None,
        )
        self._require_plan_robot(plan)
        report = self._switch(
            SwitchRequest(
                target_product=product_name(DEFAULT_MODE),
                variant=clean_profile,
            ),
            state_dir=state_dir,
            dry_run=dry_run,
            resolved_plan=plan,
            gateway_impl=clean_gateway_impl,
        )
        result: dict[str, Any] = {
            "ok": report.ok,
            "status": report.status,
            "action": "up",
            "profile": clean_profile,
            "mode": DEFAULT_MODE,
            "robot": self.robot,
            "env": report.env,
            "product": report.target_product,
            "product_variant": report.product_variant,
            "local_planner": report.local_planner,
            "product_session_id": report.product_session_id,
            "phases": list(report.phases),
            "cleanup": list(report.cleanup),
            "degraded": dict(report.degraded),
            "readiness": (
                dict(report.readiness) if report.readiness is not None else None
            ),
            "error": report.error,
        }
        if clean_gateway_impl is not None:
            result["gateway_impl"] = clean_gateway_impl
        return result

    def down(
        self,
        *,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """Safely stop motion and shut down the persistent runtime stack."""

        result = self.stop(state_dir=state_dir, dry_run=dry_run)
        return {**result, "action": "down"}

    @staticmethod
    def mode(
        target_mode: str,
        *,
        map_name: str | None = None,
        initial_pose: InitialPose | tuple[float, ...] | list[float] | None = None,
        teleop_avoid: bool | None = None,
        reset_map: bool = False,
        allow_mapless: bool = False,
        reason: str = "cli_mode_switch",
        gateway_url: str | None = None,
        timeout_s: float = 65.0,
    ) -> dict[str, Any]:
        """Switch the active runtime mode online through the persistent Gateway."""

        clean_mode = str(target_mode or "").strip().lower()
        if clean_mode not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)}, got {target_mode!r}")
        parsed_pose = parse_initial_pose(initial_pose)
        body: dict[str, Any] = {"mode": clean_mode, "reason": reason}
        if map_name is not None:
            body["map_name"] = str(map_name).strip() or None
        if parsed_pose is not None:
            body["initial_pose"] = list(parsed_pose)
        if teleop_avoid is not None:
            body["teleop_avoid"] = bool(teleop_avoid)
        if reset_map:
            body["reset_map"] = True
        if allow_mapless:
            body["allow_mapless"] = True
        return _gateway_json_request(
            "POST",
            "/api/v1/mode/switch",
            body=body,
            gateway_url=gateway_url,
            timeout_s=timeout_s,
        )

    def switch(
        self,
        product: str,
        *,
        map_name: str | None = None,
        variant: str | None = None,
        relocalize: bool = True,
        initial_pose: InitialPose | None = None,
        local_planner: str | None = None,
        parameter_overrides: Mapping[str, Any] | None = None,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """Launch a stack configuration (used by up() and MuJoCo acceptance harnesses)."""

        selected_local_planner = (
            local_planner_name(local_planner) if local_planner is not None else None
        )
        report = self._switch(
            SwitchRequest(
                target_product=product_name(product),
                variant=variant,
                map_name=map_name,
                relocalize=relocalize,
                initial_pose=initial_pose,
                local_planner=selected_local_planner,
                parameter_overrides=dict(parameter_overrides or {}),
            ),
            state_dir=state_dir,
            dry_run=dry_run,
        )
        return {
            "ok": report.ok,
            "status": report.status,
            "robot": self.robot,
            "env": report.env,
            "product": report.target_product,
            "product_variant": report.product_variant,
            "local_planner": report.local_planner,
            "product_session_id": report.product_session_id,
            "phases": list(report.phases),
            "cleanup": list(report.cleanup),
            "degraded": dict(report.degraded),
            "readiness": (
                dict(report.readiness) if report.readiness is not None else None
            ),
            "error": report.error,
        }

    def _switch(
        self,
        request: SwitchRequest,
        *,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
        resolved_plan: RunPlan | None = None,
        gateway_impl: str | None = None,
    ) -> SwitchReport:
        """Apply one resolved persistent-stack start in real or sim."""

        plan = (
            resolved_plan
            if resolved_plan is not None
            else self._resolve(
                request.target_product,
                product_variant=request.product_variant,
                local_planner=request.local_planner,
                parameter_overrides=request.parameter_overrides,
            )
        )
        if plan.process_control == "subprocess":
            if self.env != "sim" or plan.env != "sim":
                raise RuntimeError(
                    "subprocess stack launch requires ProductControl env=sim"
                )
            if dry_run:
                return sim_switch._plan_switch(request, resolved_plan=plan)
            with self._mutation(state_dir) as root:
                return sim_switch._execute_locked_switch(
                    request,
                    runner=self._simulation_runner(root),
                    environment=self._process_env,
                    state_root=root,
                    resolved_plan=plan,
                )
        if plan.process_control != "systemd":
            if dry_run:
                return SwitchReport(
                    current_product=None,
                    target_product=product_name(plan.product),
                    product_variant=plan.product_variant,
                    local_planner=plan.native_nav.get("local_planner"),
                    env=plan.env,
                    dry_run=True,
                    ok=True,
                    status="planned",
                    phases=["preflight"],
                )
            raise RuntimeError(
                "ProductControl cannot launch a RunPlan controlled by "
                f"{plan.process_control!r}"
            )
        with nullcontext() if dry_run else self._mutation(state_dir):
            return start_real_stack(
                self,
                request,
                environment=self._process_env,
                state_dir=state_dir,
                dry_run=dry_run,
                resolved_plan=plan,
                gateway_impl=gateway_impl,
            )

    def status(
        self,
        *,
        state_dir: str | Path | None = None,
    ) -> dict[str, Any]:
        """Return the current Product without changing runtime state."""

        root = resolve_product_state_dir(state_dir, environment=self._process_env)
        try:
            plan, plan_path, product_session_id = self._current_plan_and_path(root)
        except _CurrentProductNotFound:
            return {
                "ok": True,
                "status": "stopped",
                "robot": self.robot,
                "env": self.env,
                "product": None,
                "local_planner": None,
                "error": None,
            }
        result: dict[str, Any] = {
            "ok": True,
            "status": "active",
            "product_session_id": product_session_id,
            "robot": self.robot,
            "env": plan.env,
            "product": plan.product,
            "local_planner": plan.native_nav.get("local_planner"),
        }
        if plan.env == "sim" and plan.process_control == "subprocess":
            try:
                report = SimulationSupervisorClient(root).status(
                    plan_path,
                    product_session_id=product_session_id,
                    timeout_s=1.0,
                    resolved_plan=plan,
                )
            except SimulationSupervisorError as exc:
                result.update(ok=False, status="failed", error=str(exc))
                return result
            if not report.ok:
                result.update(ok=False, status="failed", error=report.error)
                return result
        optional_processes: dict[str, Mapping[str, Any]] = {}
        degraded: dict[str, Mapping[str, Any]] = {}
        if plan.process_control == "systemd":
            runner = self._systemd_runner()
            for process in plan.processes:
                if process.required:
                    continue
                detail = runner.inspect(process)
                optional_processes[process.name] = detail
                if detail.get("ready") is not True:
                    degraded[process.name] = {
                        "reason": ", ".join(detail.get("blockers", ())) or "not_ready",
                        "evidence": detail,
                    }
        result.update(processes=optional_processes, degraded=degraded, error=None)
        return result

    def stop(
        self,
        *,
        expected_product: str | None = None,
        expected_product_session_id: str | None = None,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """Stop the current Product, optionally guarded by its exact run identity."""

        try:
            report = self._stop(
                expected_product=expected_product,
                expected_product_session_id=expected_product_session_id,
                state_dir=state_dir,
                dry_run=dry_run,
            )
        except _CurrentProductNotFound:
            if expected_product is not None or expected_product_session_id is not None:
                raise RuntimeError("expected Product session is not active") from None
            return {
                "ok": True,
                "status": "stopped",
                "robot": self.robot,
                "env": self.env,
                "product": None,
                "error": None,
            }
        return {
            "ok": report.ok,
            "status": report.status,
            "robot": self.robot,
            "env": report.env,
            "product": report.product,
            "stopped": list(report.stopped),
            "stop_evidence": dict(report.stop_evidence),
            "error": report.error,
        }

    def _stop(
        self,
        *,
        expected_product: str | None = None,
        expected_product_session_id: str | None = None,
        state_dir: str | Path | None = None,
        dry_run: bool = False,
    ) -> ProcessReport:
        """Safely stop the running stack and remove its session state."""

        expected = (
            product_name(str(expected_product).strip())
            if expected_product is not None
            else None
        )
        expected_session = (
            str(expected_product_session_id)
            if expected_product_session_id is not None
            else None
        )
        if expected_session is not None and not is_product_session_id(expected_session):
            raise ValueError("expected Product session ID is invalid")

        with self._mutation(state_dir) as root:
            plan, plan_path, product_session_id = self._current_plan_and_path(root)
            current = product_name(plan.product)
            if expected is not None and current != expected:
                raise RuntimeError(f"expected active stack {expected!r}, found {current!r}")
            if expected_session is not None and product_session_id != expected_session:
                raise RuntimeError(
                    "current session does not match the compare-and-stop identity"
                )
            if plan.process_control == "subprocess" and plan.env == "sim":
                if dry_run:
                    return ProcessReport(
                        product=plan.product,
                        env=plan.env,
                        action="stop",
                        dry_run=True,
                        ok=True,
                        status="planned",
                        planned=[
                            process.target for process in plan.managed_processes
                        ],
                    )
                report = self._simulation_runner(root).stop(
                    plan_path,
                    product_session_id=product_session_id,
                )
                if report.ok:
                    (root / CURRENT_RUN_FILE_NAME).unlink(missing_ok=True)
                    try:
                        plan_path.unlink(missing_ok=True)
                    except OSError:
                        pass
                return report
            if plan.process_control != "systemd":
                raise RuntimeError(
                    "stop requires process_control=systemd or sim subprocess"
                )
            return stop_real_stack(
                self,
                plan,
                environment=self._process_env,
                state_dir=root,
                dry_run=dry_run,
            )

    def _systemd_runner(self) -> SystemdRunner:
        """Return a SystemdRunner that evaluates the same release environment."""

        return self._runner_impl or SystemdRunner(environment=self._process_env)

    def _simulation_runner(self, state_root: Path) -> sim_switch.SimSwitchRunner:
        """Return the private path-bound runner for the locked sim session."""

        return self._simulation_runner_impl or ensure_sim_supervisor(
            state_root,
            _REPOSITORY_ROOT,
            timeout_s=_SIM_SUPERVISOR_START_TIMEOUT_S,
        )

    def _current_plan_and_path(
        self,
        state_dir: Path,
    ) -> tuple[RunPlan, Path, str]:
        """Load one validated snapshot of the committed RunPlan identity."""

        if self.env == "sim":
            committed = sim_switch._load_committed_plan(
                state_dir,
                self._process_env,
            )
            if committed is None:
                raise _CurrentProductNotFound(
                    f"current run record not found: {state_dir / CURRENT_RUN_FILE_NAME}"
                )
            self._require_plan_robot(committed.plan)
            return committed.plan, committed.path, committed.product_session_id

        current = _load_current_run(state_dir, self._process_env)
        plan_path = Path(_current_text(current, "run_plan_path")).expanduser()
        if not plan_path.is_absolute():
            raise RuntimeError("current RunPlan path must be absolute")
        recorded_env = _current_text(current, "env")
        if recorded_env != self.env:
            raise RuntimeError(
                f"current RunPlan belongs to Env {recorded_env!r}, not {self.env!r}"
            )
        exact_plan_path = plan_path.resolve()
        plan = RunPlan.load(exact_plan_path)
        if _current_text(current, "product") != plan.product:
            raise RuntimeError("current Product does not match RunPlan")
        recorded_variant = current.get("product_variant")
        if recorded_variant is not None:
            if not isinstance(recorded_variant, str) or not recorded_variant.strip():
                raise RuntimeError("current Product variant is invalid")
            recorded_variant = recorded_variant.strip()
        if recorded_variant != plan.product_variant:
            raise RuntimeError("current Product variant does not match RunPlan")
        if recorded_env != plan.env:
            raise RuntimeError("current Env does not match RunPlan")
        self._require_plan_robot(plan)
        product_session_id = _current_text(current, "product_session_id")
        if not is_product_session_id(product_session_id):
            raise RuntimeError("current Product session id is invalid")
        return plan, exact_plan_path, product_session_id

    def _require_plan_robot(self, plan: RunPlan) -> None:
        recorded = plan.robot
        if self.robot and recorded != self.robot:
            raise RuntimeError(
                f"current Product belongs to Robot {recorded!r}, not {self.robot!r}"
            )
        self.robot = recorded

def _load_current_run(
    state_dir: Path,
    environment: Mapping[str, str],
) -> Mapping[str, Any]:
    path = resolve_current_run_path(state_dir, environment=environment)
    try:
        raw = path.read_bytes()
    except FileNotFoundError as exc:
        raise _CurrentProductNotFound(f"current run record not found: {path}") from exc
    payload = _decode_current_run(raw, path)
    return payload


def _decode_current_run(raw: bytes, path: Path) -> Mapping[str, Any]:
    try:
        payload = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
        raise RuntimeError(f"current run record is invalid JSON: {path}") from exc
    if not isinstance(payload, Mapping):
        raise RuntimeError(f"current run record must be a JSON object: {path}")
    if payload.get("schema_version") != CURRENT_RUN_SCHEMA:
        raise RuntimeError("current run record has unsupported schema")
    return payload


def _current_text(payload: Mapping[str, Any], field: str) -> str:
    value = payload.get(field)
    if not isinstance(value, str) or not value.strip():
        raise RuntimeError(f"current run record requires {field}")
    return value.strip()


def _env_name(value: Any) -> str:
    env = str(value or "").strip()
    if env not in {"real", "sim"}:
        raise ValueError(f"Env must be 'real' or 'sim', received {env!r}")
    return env


def _gateway_base_url(gateway_url: str | None = None) -> str:
    raw = str(gateway_url or os.environ.get("GW") or "http://127.0.0.1:5050").strip().rstrip("/")
    if not raw.startswith(("http://", "https://")):
        raise ValueError(f"Gateway URL must start with http:// or https://, got {raw!r}")
    return raw


def _gateway_json_request(
    method: str,
    path: str,
    *,
    body: Mapping[str, Any] | None = None,
    gateway_url: str | None = None,
    timeout_s: float = 10.0,
) -> dict[str, Any]:
    base = _gateway_base_url(gateway_url)
    headers: dict[str, str] = {}
    api_key = str(os.environ.get("LINGTU_API_KEY") or "").strip()
    if api_key:
        headers["X-API-Key"] = api_key
    data = None
    if body is not None:
        data = json.dumps(body, allow_nan=False).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(f"{base}{path}", data=data, headers=headers, method=method)
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode("utf-8") or "{}")
            return dict(payload) if isinstance(payload, Mapping) else {"ok": True, "result": payload}
    except urllib.error.HTTPError as exc:
        raw = exc.read().decode("utf-8", errors="replace")
        try:
            detail = json.loads(raw)
        except json.JSONDecodeError:
            detail = {"message": raw or f"HTTP {exc.code}"}
        message = str(detail.get("message") or detail.get("error") or f"HTTP {exc.code}")
        raise RuntimeError(message) from exc
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        raise RuntimeError(f"Persistent Gateway unreachable at {base}: {exc}") from exc


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Manage the persistent LingTu runtime stack (up / mode / status / down)."
    )
    parser.add_argument(
        "action",
        choices=("up", "mode", "status", "down"),
    )
    parser.add_argument(
        "target_mode",
        nargs="?",
        help=f"Target runtime mode for 'mode': {', '.join(MODES)}",
    )
    parser.add_argument(
        "--profile",
        choices=PROFILES,
        default=os.environ.get("LINGTU_PROFILE") or DEFAULT_PROFILE,
        help="Hardware/perception assembly profile for 'up' (standard, camera, semantic)",
    )
    parser.add_argument(
        "--robot",
        default=os.environ.get("LINGTU_ROBOT"),
        help="Robot model, for example doso/thunder_v4 or unitree/go2",
    )
    parser.add_argument(
        "--env",
        choices=("real", "sim"),
        default=os.environ.get("LINGTU_ENV") or "real",
    )
    parser.add_argument("--backend", help="Simulation backend for 'up --env sim', for example mujoco")
    parser.add_argument("--viewer", action="store_true", help="Open MuJoCo viewer for 'up --env sim'")
    parser.add_argument("--sim-session", help="Repository-relative simulation session YAML for 'up --env sim'")
    parser.add_argument("--map", dest="map_name", help="Saved map name for nav, explore, or resume map")
    parser.add_argument(
        "--initial-pose",
        nargs="+",
        type=float,
        metavar="COORD",
        help="Map-frame body seed: X Y Z YAW or X Y YAW.",
    )
    avoid_group = parser.add_mutually_exclusive_group()
    avoid_group.add_argument("--avoid", dest="teleop_avoid", action="store_true", help="Enable SCAN obstacle avoidance")
    avoid_group.add_argument("--no-avoid", dest="teleop_avoid", action="store_false", help="Disable SCAN obstacle avoidance")
    parser.set_defaults(teleop_avoid=None)
    parser.add_argument("--reset-map", action="store_true", help="Reset live SLAM map when already in map mode")
    parser.add_argument(
        "--mapless",
        action="store_true",
        help="Allow entering nav autonomy using live odometry without a saved map (e.g. mapless person following)",
    )
    parser.add_argument(
        "--gateway-impl",
        choices=("python", "rust"),
        default=None,
        help="Gateway implementation for 'up' (python or rust; overrides LINGTU_GATEWAY_IMPL)",
    )
    parser.add_argument("--gateway", help="Persistent Gateway URL (default: http://127.0.0.1:5050)")
    parser.add_argument("--state-dir", type=Path)
    parser.add_argument("--dry-run", action="store_true", help="Preview stack startup or shutdown without applying it")
    parser.add_argument("--json", action="store_true")
    return parser


def _print(payload: Mapping[str, Any], *, json_output: bool) -> None:
    if json_output:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return
    mode = str(payload.get("mode") or payload.get("product") or "stopped")
    status = str(payload.get("status") or ("active" if payload.get("ok") else "failed"))
    active_map = payload.get("active_map") or payload.get("map_name")
    map_suffix = f" map={active_map}" if active_map else ""
    avoid_flag = payload.get("teleop_avoid")
    avoid_suffix = f" avoid={'on' if avoid_flag else 'off'}" if isinstance(avoid_flag, bool) else ""
    print(f"{status}: mode={mode}{map_suffix}{avoid_suffix}")


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint for persistent LingTu stack lifecycle and online mode switching."""

    args = _parser().parse_args(argv)
    control: ProductControl | None = None
    exit_code = 0
    try:
        if args.action == "mode":
            if args.dry_run:
                raise ValueError("mode does not support --dry-run; no switch was sent")
            if not args.target_mode:
                raise ValueError(f"mode requires a target mode ({', '.join(MODES)})")
            initial_pose = tuple(args.initial_pose) if args.initial_pose is not None else None
            payload = ProductControl.mode(
                args.target_mode,
                map_name=args.map_name,
                initial_pose=initial_pose,
                teleop_avoid=args.teleop_avoid,
                reset_map=bool(args.reset_map),
                allow_mapless=bool(args.mapless),
                gateway_url=args.gateway,
            )
        elif args.action == "status":
            if args.target_mode:
                raise ValueError("status does not accept a positional mode argument")
            try:
                live = _gateway_json_request("GET", "/api/v1/mode", gateway_url=args.gateway, timeout_s=3.0)
                payload = {"ok": True, "status": "active", **live}
            except RuntimeError:
                control = ProductControl(robot=args.robot, env=args.env)
                payload = control.status(state_dir=args.state_dir)
        elif args.action == "up":
            if args.target_mode:
                raise ValueError("up does not accept a positional mode; use 'lingtu mode <mode>' after startup")
            env_config: dict[str, Any] = {}
            if args.sim_session:
                if args.env != "sim":
                    raise ValueError("--sim-session is only valid with --env sim")
                env_config["session"] = args.sim_session
            if args.backend:
                if args.env != "sim":
                    raise ValueError("--backend is only valid with --env sim")
                env_config["backend"] = args.backend
            if args.viewer:
                if args.env != "sim":
                    raise ValueError("--viewer is only valid with --env sim")
                env_config["viewer"] = True
            if args.gateway_impl and args.env != "real":
                raise ValueError("--gateway-impl is only valid with --env real")
            control = ProductControl(
                robot=args.robot,
                env=args.env,
                env_config=env_config or None,
            )
            payload = control.up(
                profile=args.profile,
                gateway_impl=args.gateway_impl,
                state_dir=args.state_dir,
                dry_run=args.dry_run,
            )
        elif args.action == "down":
            if args.target_mode:
                raise ValueError("down does not accept a positional mode argument")
            control = ProductControl(robot=args.robot, env=args.env)
            payload = control.down(state_dir=args.state_dir, dry_run=args.dry_run)
        else:
            raise AssertionError(f"unsupported action: {args.action}")
    except SwitchFailed as exc:
        report = exc.report
        payload = {
            **report.as_dict(),
            "robot": control.robot if control is not None else args.robot,
            "product": report.target_product,
        }
        exit_code = 1
    except ProcessFailed as exc:
        report = exc.report
        payload = {
            "ok": False,
            "status": report.status,
            "robot": control.robot if control is not None else args.robot,
            "env": report.env,
            "product": report.product,
            "error": report.error,
        }
        exit_code = 1
    except Exception as exc:
        payload = {"ok": False, "error": str(exc)}
        exit_code = 2
    _print(payload, json_output=args.json or exit_code != 0)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
