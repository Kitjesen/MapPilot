# Field CLI

Build from the workspace with `cargo build --release --offline -p lingtu_gateway --bin lingtu`. The resulting executable is separate from both the Gateway server and the existing Python launcher. No Python interpreter is invoked by the CLI.

The native Linux release includes both `bin/lingtu` and `bin/lingtu_gateway`. Run this command from the extracted package root to preview startup without starting any services.

```sh
LINGTU_REPO="$PWD" ./bin/lingtu up --profile standard --gateway-impl rust --dry-run --json
```

```sh
lingtu up --profile camera --gateway-impl rust
lingtu mode map
lingtu mode nav --map floor1 --initial-pose 2 3 0
lingtu status --json
lingtu down
```

## Field configuration

The field executable reads profiles, modes and real systemd unit mappings from the release under `LINGTU_REPO`. Linux deployments default to `/opt/lingtu/current` when installed. In a development checkout it uses the workspace containing the crate. The default profile is standard. The installed service configuration selects the gateway unless overridden by `LINGTU_GATEWAY_IMPL` or `--gateway-impl`.

A provisioned robot can use the native configuration already supplied to its installed systemd units. For explicit robot selection with `--robot` or `LINGTU_ROBOT`, the CLI uses the matching prepared profile or the installed `/etc/lingtu/stack.env` when it declares the same robot. To prepare a profile with the existing Product compiler, run the following during deployment in the installed release's project Python environment. Repeat for the profiles being deployed and regenerate whenever robot calibration or release configuration changes.

```sh
PYTHONPATH=src python src/kernels/gateway/gateway_rt/tools/prepare_profile.py unitree/go2 camera
lingtu up --robot unitree/go2 --profile camera --gateway-impl rust
```

Preparation writes one file under `/etc/lingtu/plans/<robot>/<profile>/`. For a different directory use `--directory` during preparation and `LINGTU_PLANS_DIR` at runtime. Launch copies the prepared RunPlan into the session directory and supplies its native environment to the services. A successful prepared launch commits the same current-session record format used by ProductControl. An installation relying on unit configuration alone has no compiled plan to publish.

Lifecycle commands require local Linux systemd. Startup checks required services and the Gateway's health, status and boot mode. It refuses to replace an active stack. Down requires matching fresh navd zero-speed evidence when navigation is running, even if HTTP is unavailable. An unconfirmed stop leaves the services running. Online mode changes go through the Gateway's existing controller. A successful up reports service startup only. Sensor readiness and permission for field motion require their normal independent checks.

`mode` and `status` also run on Windows. Select the cleartext HTTP endpoint using `--gateway` or `GW` (default `http://127.0.0.1:5050`). API keys come from `LINGTU_API_KEY` or the literal assignment in the gateway environment file. Sim supervisor lifecycle and HTTPS are outside this field binary. Continue using the Python launcher for those operations.

## Timing

Run `python src/kernels/gateway/gateway_rt/tools/startup.py PATH_TO_RELEASE_BINARY` on the target. The harness times process creation through exit, including one real loopback HTTP exchange for status. It reports the first invocation separately and median and p95 across 50 additional fresh processes. It does not evict the OS file cache.
