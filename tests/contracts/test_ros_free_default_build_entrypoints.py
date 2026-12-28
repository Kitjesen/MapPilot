"""Contracts for the default native build and release entrypoints."""



import shlex
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]

DEFAULT_BUILD_ENTRYPOINTS = (
    "Makefile",
    ".github/workflows/slam-aarch64-build.yml",
    ".github/workflows/release-navigation.yml",
    "docker/Dockerfile",
    "docker/Dockerfile.dev",
    "docker/docker-compose.dev.yml",
)

FORBIDDEN_DEFAULT_BUILD_MARKERS = (
    "/opt/ros",
    "colcon",
    "rosdep",
    "ros-tooling/setup-ros",
    "from ros:",
    "ros2 topic",
    "rmw_implementation",
    "scripts/deploy/s100p/",
    "scripts/ota/",
)


def test_legacy_lingtu_shell_is_physically_absent() -> None:
    """The retired root shell must not survive as an executable tombstone."""

    canonical_shell = ROOT / "scripts" / "lingtu"
    legacy_shell = ROOT / "scripts" / ("lingtu" + ".sh")

    assert canonical_shell.is_file()
    assert not legacy_shell.exists()


def test_lingtu_shell_is_only_a_product_control_adapter() -> None:
    """The shell must forward every argument to the canonical Python CLI."""

    content = (ROOT / "scripts/lingtu").read_text(encoding="utf-8")

    assert 'exec "$LINGTU_PYTHON" -m lingtu.control "$@"' in content
    assert "cmd_" not in content
    assert "systemctl" not in content


def test_real_runtime_evidence_uses_only_gateway() -> None:
    """Field evidence must use the native Gateway path only."""

    content = (ROOT / "src/diagnostics/field/runtime_evidence.py").read_text(
        encoding="utf-8",
        errors="replace",
    )
    dispatch = content.split("def run_collect(", maxsplit=1)[1].split(
        "def build_unavailable_real_runtime_report(",
        maxsplit=1,
    )[0]

    assert "return run_gateway_collect(args)" in dispatch
    assert "--collector" not in content
    assert "run_ros2_collect" not in content


def test_default_build_release_and_container_entrypoints_are_ros_free() -> None:
    """Developers, CI, releases, and containers must share the native path."""

    violations: list[str] = []
    for relative_path in DEFAULT_BUILD_ENTRYPOINTS:
        content = (ROOT / relative_path).read_text(encoding="utf-8", errors="replace").lower()
        for marker in FORBIDDEN_DEFAULT_BUILD_MARKERS:
            if marker in content:
                violations.append(f"{relative_path}: {marker}")

    assert violations == [], "default build surfaces still expose ROS compatibility:\n" + "\n".join(violations)


def test_makefile_exposes_the_native_product_workflow() -> None:
    """The root developer interface must build and operate the native Product."""

    makefile = (ROOT / "Makefile").read_text(encoding="utf-8")

    for native_builder in (
        "scripts/build/build_livox_sdk2_stream.sh",
        "scripts/build/build_slam_core.sh",
        "scripts/build/build_dds_probe.sh",
        "scripts/build/build_nav_endpoint.sh",
        "scripts/build/build_driver.sh",
    ):
        assert native_builder in makefile

    assert "if [ -f scripts/build/build_mapd.sh ]" in makefile
    assert "npm --prefix web ci --silent" in makefile
    assert "npm --prefix web run build" in makefile
    native_build = makefile.split("\nbuild:\n", 1)[1].split("\nbuild-web:", 1)[0]
    assert "npm" not in native_build
    package_web = makefile.split("\npackage-web:", 1)[1].split("\n\n", 1)[0]
    assert "npm --prefix web run build" in package_web
    assert "dist/lingtu-$$(cat VERSION)-web.tar.gz" in package_web
    assert "$(PYTHON) -m pytest" in makefile
    assert "scripts/deploy/thunder/install_services.sh field-cpp" in makefile
    assert "$(PYTHON) -m lingtu.control up --profile" in makefile
    assert "$(PYTHON) -m lingtu.control mode map" in makefile
    assert "$(PYTHON) -m lingtu.control mode nav" in makefile
    assert '--map "$(MAP)"' in makefile


def test_active_ci_and_tag_release_use_native_aarch64_artifacts() -> None:
    """Active automation must validate and publish the native field runtime."""

    slam_workflow = (ROOT / ".github/workflows/slam-aarch64-build.yml").read_text(encoding="utf-8")
    release_workflow = (ROOT / ".github/workflows/release-navigation.yml").read_text(encoding="utf-8")
    package_script = ROOT / "scripts/deploy/package_native_release.sh"
    installer_script = ROOT / "scripts/deploy/install_native_release.sh"

    assert "runs-on: ubuntu-22.04-arm" in slam_workflow
    assert "src/kernels/slam/**" in slam_workflow
    assert "src/kernels/maps/map_core/**" in slam_workflow
    assert "bash scripts/build/build_slam_core.sh" in slam_workflow
    assert "runs-on: ubuntu-22.04-arm" in release_workflow
    assert "actions/setup-node" not in release_workflow
    assert "make build PYTHON=python3" in release_workflow
    assert "bash scripts/deploy/package_native_release.sh --self-test" in release_workflow
    assert "dist/*native-release*" in release_workflow
    assert package_script.is_file()
    assert installer_script.is_file()
    package_script_text = package_script.read_text(encoding="utf-8")
    installer_script_text = installer_script.read_text(encoding="utf-8")
    assert "set -euo pipefail" in package_script_text
    assert "build/dds_probe/lingtu_dds_probe" in package_script_text
    assert "git -C \"${ROOT}\" ls-files --error-unmatch" in package_script_text
    assert "build/maps/mapd" in package_script_text
    assert "--exclude='/web/***'" in package_script_text
    assert '"${ROOT}/web/dist' not in package_script_text
    assert "build/maps/liblingtu_maps.so" not in package_script_text
    assert 'INSTALLER_SOURCE="${SCRIPT_ROOT}/scripts/deploy/install_native_release.sh"' in package_script_text
    assert "Active Product requires maps/mapd" in installer_script_text
    assert "RunPlan.load" in installer_script_text
    assert "plan.processes" in installer_script_text
    assert 'process.get("lifecycle", "")' not in installer_script_text
    assert 'product_control "${TARGET_DIR}"' in installer_script_text
    assert 'product_control "${OLD_TARGET}"' in installer_script_text
    assert "restart" not in installer_script_text
    assert "reapply" not in installer_script_text
    assert '--state-dir "${STATE_DIR}"' in installer_script_text
    assert "restore_previous_release" in installer_script_text
    assert '"${PYTHON_BIN}" -m lingtu.control' in installer_script_text
    assert "systemctl" not in installer_script_text
    assert 'git -C "${source_root}" ls-files --cached -z' in package_script_text
    assert "--others --exclude-standard -z" in package_script_text
    assert "config/system/settings/self-test.yaml" in package_script_text
    assert '"install_script": "install_nav.sh"' in package_script_text


def test_development_containers_reuse_the_native_build_seam() -> None:
    """Container adapters must reuse the same native build seam."""

    dockerfile = (ROOT / "docker/Dockerfile").read_text(encoding="utf-8")
    dev_dockerfile = (ROOT / "docker/Dockerfile.dev").read_text(encoding="utf-8")
    compose_dev = (ROOT / "docker/docker-compose.dev.yml").read_text(encoding="utf-8")

    assert "RUN make build PYTHON=python3" in dockerfile
    assert "/app/build/dds_probe" in dockerfile
    assert "--extra gateway" in dockerfile
    assert "--project /tmp/lingtu" in dev_dockerfile
    assert "--extra dev" in dev_dockerfile
    compose_dev_model = yaml.safe_load(compose_dev)
    assert compose_dev_model["services"]["build-only"]["command"] == ["make", "build", "PYTHON=python3"]


def test_python_ci_installs_locked_extras_and_runs_the_synced_environment() -> None:
    """Keep required extras and per-job Python versions when CI consumes the lockfile."""

    workflow = yaml.safe_load((ROOT / ".github/workflows/test-python.yml").read_text(encoding="utf-8"))
    triggers = workflow.get("on", workflow.get(True))
    assert "uv.lock" in triggers["push"]["paths"]
    assert "docker/**" in triggers["push"]["paths"]
    for job_name, (expected_python, expected_extras) in {
        "test-shard": ("3.11", {"dev", "sim-recording", "nlp", "agent", "llm"}),
        "windows-toolchain": ("3.10", {"dev"}),
    }.items():
        steps = workflow["jobs"][job_name]["steps"]
        setup = next(step for step in steps if step.get("uses", "").startswith("actions/setup-python@"))
        assert setup["with"]["python-version"] == expected_python
        commands = [shlex.split(step["run"]) for step in steps if "run" in step]
        sync = next(command for command in commands if command[:2] == ["uv", "sync"])
        assert "--locked" in sync
        assert sync[sync.index("--python") + 1] == expected_python
        extras = {sync[index + 1] for index, token in enumerate(sync) if token == "--extra"}
        assert extras == expected_extras
        test = next(command for command in commands if "pytest" in command)
        assert test[test.index("uv"):test.index("python")] == ["uv", "run", "--locked", "--no-sync"]
    aggregate = workflow["jobs"]["test"]
    assert aggregate["needs"] == "test-shard"
    assert aggregate["if"] == "always()"
    assert aggregate["steps"] == [{"name": "Require every shard", "run": 'test "${{ needs.test-shard.result }}" = "success"'}]


def test_container_installs_are_locked_and_survive_source_cleanup() -> None:
    """A mounted/deleted checkout must not remove the installed environment."""

    for filename in ("Dockerfile", "Dockerfile.dev"):
        source = (ROOT / "docker" / filename).read_text(encoding="utf-8")
        logical_lines = source.replace("\\\n", " ").splitlines()
        syncs = [shlex.split(line[line.index("uv sync"):].split("&&", 1)[0])
                 for line in logical_lines if "uv sync" in line]
        assert syncs
        extras = [{sync[index + 1] for index, token in enumerate(sync) if token == "--extra"}
                  for sync in syncs]
        assert extras == ([{"dev"}] if filename == "Dockerfile.dev" else
                          [{"dev"}, {"gateway"}, {"gateway", "dev"}])
        for sync in syncs:
            assert "--locked" in sync
            assert "--no-editable" in sync
            assert sync[sync.index("--python") + 1] == "/usr/bin/python3"
        assert "UV_PROJECT_ENVIRONMENT=/opt/lingtu-venv" in source
        assert "PATH=/opt/lingtu-venv/bin:${PATH}" in source
        assert "UV_PYTHON_DOWNLOADS=never" in source
        assert "pip install" not in source
        if filename == "Dockerfile.dev":
            assert source.index("uv sync") < source.index("rm -rf /tmp/lingtu")
