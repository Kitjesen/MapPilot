# LingTu Rust SDK (`sdk/rust/`)

Blocking external Rust client for the LingTu Gateway HTTP, SSE, and WebSocket
APIs (`port 5050`), shared with the C++ SDK via its internal C ABI (`ffi`).
This crate lives outside the root Cargo workspace (`Cargo.toml` `exclude = ["sdk/rust"]`)
and shares the unified client SDK version in [`sdk/VERSION`](../VERSION)
(synced with `sdk/cpp` and `sdk/python` via `scripts/deploy/sync_versions.sh --check`,
independent of runtime root `VERSION`).

Shared domain semantics, authentication (`X-API-Key` / media Bearer token),
TLS/WSS trust, online mode control (`/api/v1/mode*`), recording, teleop, and
verification boundaries are owned by [`sdk/README.md`](../README.md).

## Build and use

```toml
[dependencies]
lingtu-sdk = { path = "path/to/lingtu/sdk/rust" }
```

```rust
use lingtu_sdk::Client;
use std::time::Duration;

fn main() -> lingtu_sdk::Result<()> {
    let client = Client::new(
        "http://127.0.0.1:5050",
        std::env::var("LINGTU_API_KEY").ok().as_deref(),
        Duration::from_secs(10),
    )?;
    println!("{}", client.system().health()?);
    Ok(())
}
```

```bash
cargo run --manifest-path sdk/rust/Cargo.toml --example health -- http://127.0.0.1:5050
```

`Client` is cloneable and reuses its HTTP connection pool (`reqwest`,
`serde_json`, `tungstenite`; HTTPS/WSS use `rustls` with WebPKI roots; private
CA configuration is not yet supported). Redirect following and automatic retries
are disabled. Include `127.0.0.1,localhost,::1` in `NO_PROXY` for direct local
Gateway access when a proxy is configured.

## Domain views & low-level API

Every JSON operation returns `Result<serde_json::Value, Error>`.

| View | Key operations |
| --- | --- |
| `navigation()` | `go`, `go_to_click`, status/path, `goal_status`, cancel/pause/resume, exploration, relocalization, `wait_until_arrived` |
| `map()` | List/save/`save_and_wait`, operations, PCD/source downloads (`.nav/` cache primary; `download_octomap`/`build_octomap` retained for legacy compat), surface, 3D no-go CRUD, edit/crop, named locations |
| `tasks()` | Instructions, Agent/Follow lookup & cancellation, inspection routes/tasks/evidence |
| `observations()` | Scene graph, JPEG snapshot, camera/media status, temporal memory, `search_memory_embedding`, recordings |
| `system()` | State/health/session, capabilities/bootstrap/readiness, online mode control (`mode_status`, `switch_mode`, `stop_mode`, `set_mode` over `/api/v1/mode*`), E-STOP/reset, body commands, `resume_motion`, leases |

> **Legacy note:** Retained `system().product_status()` / `switch_product()` /
> `stop_product()` / `product_operation()` target the removed
> `/api/v1/product-control*` routes and are legacy-deprecated; use
> `system().mode_status()` / `switch_mode(mode, options)` / `stop_mode(options)` /
> `set_mode(mode)` against current Gateways.

Low-level helpers, SSE, WebSocket feeds, and operator teleop:

```rust,ignore
// Online mode control + low-level binary fetch
let mode = client.system().mode_status()?;
let _switched = client.system().set_mode("map")?;
let bytes = client.bytes("/api/v1/camera/snapshot", &[])?;

// SSE subscription (choose timeout > 1 s Gateway heartbeat)
let mut events = client.events_after(&[("topic", "/nav/status")], None)?;
if let Some(ev) = events.next() { println!("{}", ev?.data); }

// WebSocket preview (`cloud` | `scan` | `camera`) & teleop
let client = client.with_media_token(&std::env::var("LINGTU_MEDIA_TOKEN")?);
let mut camera = client.websocket("camera", None)?;
let mut teleop = client.teleop("operator-app")?;
let _ack = teleop.move_once(0.1, 0.0, 0.0, false, Some("op-1"))?;
let _held = teleop.hold(Some("op-hold-1"))?;
teleop.close()?;
```

Downloads stream atomically via a sibling `.part` file + rename (`parent` dir
must exist). `Error::Http { status, body }`, `Transport`, `Json`, `Io`,
`InvalidInput`, `Operation`, `Timeout`, `Unsupported`, and `WebSocket` preserve
owner details verbatim.

## Verification

```bash
cargo test --manifest-path sdk/rust/Cargo.toml
cargo fmt --manifest-path sdk/rust/Cargo.toml -- --check
cargo clippy --manifest-path sdk/rust/Cargo.toml --all-targets -- -D warnings
```
