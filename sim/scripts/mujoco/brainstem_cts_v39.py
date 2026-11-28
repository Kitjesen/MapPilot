"""Launch the CTS v39 Brainstem simulation with the training or deployed gains."""

from __future__ import annotations

import json
import os
import socket
import subprocess
from contextlib import contextmanager
from pathlib import Path
from typing import NamedTuple

REPO_ROOT = Path(__file__).resolve().parents[3]
POLICY_DIR = (
    REPO_ROOT / "sim/packages/controllers/doso/thunder_v4/cts_moe/policy"
)
DEPLOYED_PROFILE = "cts_v39_model61128_inherited_pd_20261023"
REFERENCE_PROFILE = "cts_v39_reference_sim"
SERVE = "await server.serve(port: _port);"
SERVE_LOOPBACK = "await server.serve(address: InternetAddress.loopbackIPv4, port: _port);"


class BrainstemSession(NamedTuple):
    port: int
    stub: object
    profile: str


def simulation_profile(brainstem_root: Path, *, gains: str) -> dict:
    profile = json.loads(
        (brainstem_root / f"thunder/profiles/{DEPLOYED_PROFILE}.json").read_text(
            encoding="utf-8"
        )
    )
    if gains == "reference":
        contract = json.loads(
            (POLICY_DIR / "v39_61128_deployment_contract.json").read_text(encoding="utf-8")
        )
        profile["name"] = REFERENCE_PROFILE
        profile["description"] = "CTS v39 MuJoCo simulation using the reference walking gains"
        profile["inferKp"] = contract["kp"]
        profile["inferKd"] = contract["kd"]
    elif gains != "deployed":
        raise ValueError("gains must be 'reference' or 'deployed'")
    profile["modelPath"] = str(
        (POLICY_DIR / "policy_cts_moe_v39_61128.onnx").resolve(strict=True)
    )
    return profile


@contextmanager
def open_brainstem(
    brainstem_root: Path,
    output_dir: Path,
    *,
    dart: str | os.PathLike[str] = "dart",
    onnxruntime_library: Path | None = None,
    gains: str = "reference",
    profile_file: Path | None = None,
):
    """Start the checked-in Dart simulation server and expose its loopback gRPC client."""
    import grpc
    from brainstem_api import cms_pb2_grpc
    from google.protobuf.empty_pb2 import Empty

    brainstem_root = Path(brainstem_root).resolve()
    output_dir = Path(output_dir).resolve()
    if profile_file is None:
        profile = simulation_profile(brainstem_root, gains=gains)
    else:
        profile_file = profile_file.resolve(strict=True)
        profile = json.loads(profile_file.read_text(encoding="utf-8"))
        profile["modelPath"] = str((profile_file.parent / profile["modelPath"]).resolve(strict=True))
    thunder = brainstem_root / "thunder"
    source = (thunder / "bin/server.dart").read_text(encoding="utf-8")
    if source.count(SERVE) != 1:
        raise ValueError("Brainstem simulation entrypoint differs from the expected server.dart")
    profiles = output_dir / "profiles"
    profiles.mkdir(parents=True, exist_ok=True)
    (profiles / f"{profile['name']}.json").write_text(
        json.dumps(profile, indent=2) + "\n", encoding="utf-8"
    )
    server = output_dir / "server.dart"
    # The upstream simulation server does not expose a bind address setting.
    server.write_text(source.replace(SERVE, SERVE_LOOPBACK), encoding="utf-8")
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    env = {
        **os.environ,
        "MEDULLA_PORT": str(port),
        "MEDULLA_PROFILE_DIR": str(profiles),
        "MEDULLA_DEFAULT_PROFILE": profile["name"],
    }
    if onnxruntime_library is not None:
        env["ONNXRUNTIME_DLL_PATH"] = str(onnxruntime_library.resolve(strict=True))
    packages = (brainstem_root / ".dart_tool/package_config.json").resolve(strict=True)
    with (output_dir / "brainstem.log").open("wb") as log:
        process = subprocess.Popen(
            [os.fspath(dart), f"--packages={packages}", str(server)],
            cwd=thunder,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
                grpc.channel_ready_future(channel).result(timeout=120)
                stub = cms_pb2_grpc.RobotControlStub(channel)
                if stub.GetProfile(Empty(), timeout=3).current != profile["name"]:
                    raise RuntimeError("Brainstem loaded a different simulation profile")
                yield BrainstemSession(port, stub, profile["name"])
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
