# LingTu Python SDK (`sdk/python/`)

Synchronous (`LingTuClient`) and asynchronous (`AsyncLingTuClient`) Python
clients plus the `lingtu-sdk` CLI targeting Gateway (`port 5050`). Requires
Python 3.10+. HTTP, downloads, and SSE use the standard library; live
WebSocket previews and teleop use the optional `websocket` extra.

Shared domain semantics, authentication, TLS/WSS trust, online mode control
(`/api/v1/mode*`: `mode_status`, `switch_mode`, `stop_mode`), SSE, teleop, and
verification boundaries are owned by [`sdk/README.md`](../README.md).

## Build and install

Build from the repository root (`setuptools>=77`):

```sh
python tools/sdk/package_python.py
python -m pip install --force-reinstall --no-deps build/sdk/dist/lingtu_sdk-*.whl
# Add live WebSocket cloud/camera/teleop sessions:
python -m pip install --force-reinstall "build/sdk/dist/lingtu_sdk-*.whl[websocket]"
lingtu-sdk --help
```

The packaging script stages `src/lingtu/sdk` into `build/sdk/python` using
`sdk/python/pyproject.toml.in` and the shared SDK version in
[`sdk/VERSION`](../VERSION) (matching `sdk/rust` and `sdk/cpp`, verified by
`scripts/deploy/sync_versions.sh --check`). Because it shares the `lingtu`
namespace with the full runtime distribution, install the standalone wheel into
the external application's own virtual environment.

## Quick usage

```python
from lingtu.sdk import AsyncLingTuClient, LingTuClient

robot = LingTuClient(host="127.0.0.1", port=5050, api_key="your-key")
print(robot.system.health())
print(robot.system.mode_status())

# HTTPS origin (uses platform trust store / SSL_CERT_FILE):
# robot = LingTuClient(base_url="https://robot-host:7443", api_key="your-key")

with robot.watch_camera(viewer_token="viewer-token") as frames:
    jpeg = next(frames)
```

`AsyncLingTuClient` exposes matching async factories (`async with`, `async for`).
Session construction is lazy; closing a `robot.teleop()` context tears down the
WebSocket so Gateway triggers its disconnect hold/release path.
