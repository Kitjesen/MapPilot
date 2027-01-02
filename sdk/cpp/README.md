# LingTu C++ SDK (`sdk/cpp/`)

C++17 client wrapping the Rust SDK transport core (`sdk/rust/`) behind a
private sized-buffer C ABI. Public interfaces use standard-library types
(`std::string` JSON / binary payloads). Its SDK version tracks
[`sdk/VERSION`](../VERSION) (synced across `sdk/cpp`, `sdk/rust`, and
`sdk/python` via `scripts/deploy/sync_versions.sh --check`, independent of
runtime root `VERSION`).

Shared domain semantics, authentication, TLS/WSS trust, online mode control
(`/api/v1/mode*`), recording, teleop, and verification boundaries are owned by
[`sdk/README.md`](../README.md).

## Quick usage

```cpp
#include <lingtu/sdk.hpp>
#include <iostream>

int main() {
    lingtu::sdk::Client robot("http://127.0.0.1:5050", "your-api-key");
    std::cout << robot.system().health() << '\n';
}
```

Include `127.0.0.1,localhost,::1` in `NO_PROXY` when accessing a local Gateway
behind a system proxy. Pass an optional fourth argument for the independent
media Bearer token (`Client(url, api_key, timeout, viewer_token)`).

> **Online mode control & legacy note:** Use `robot.system().mode_status()`,
> `switch_mode(mode, options)`, `stop_mode(options)`, and `set_mode(mode)` for
> live `/api/v1/mode*` transitions. Retained `product_status()` /
> `switch_product()` / `stop_product()` / `product_operation()` target the
> removed `/api/v1/product-control*` routes and are legacy-deprecated.

## Build and test

Requires CMake 3.20+, a C++17 compiler, and Cargo (`../rust/Cargo.lock`). Set
`CARGO_NET_OFFLINE=true` if the Cargo cache is pre-populated; pass
`-DBUILD_TESTING=OFF` to skip Python-backed local contract tests.

```bash
# Linux
cmake -S sdk/cpp -B build/sdk/cpp -DCMAKE_BUILD_TYPE=Release
cmake --build build/sdk/cpp
ctest --test-dir build/sdk/cpp --output-on-failure
```

```powershell
# Windows (Visual Studio 2022 x64 matching x86_64-pc-windows-msvc)
cmake -S sdk/cpp -B build/sdk/cpp -G "Visual Studio 17 2022" -A x64
cmake --build build/sdk/cpp --config Release
ctest --test-dir build/sdk/cpp -C Release --output-on-failure
```

## Install, consume, and package

```bash
cmake --install build/sdk/cpp --config Release --prefix build/sdk/cpp-install
cpack --config build/sdk/cpp/CPackConfig.cmake -C Release -B build/sdk/dist
```

CPack writes `build/sdk/dist/lingtu-sdk-cpp-<version>-<platform>.{zip,tar.gz}`.
Consumers of an installed SDK need only CMake + C++17 (no Rust toolchain):

```cmake
find_package(LingTuSDK CONFIG REQUIRED)
target_link_libraries(my_client PRIVATE LingTu::SDK)
```

Configure with `-DCMAKE_PREFIX_PATH=/path/to/cpp-install` (copy `lingtu_sdk.dll`
next to the executable on Windows). For source builds, keep `sdk/cpp` and
`sdk/rust` adjacent and use `add_subdirectory(path/to/sdk/cpp lingtu-sdk)`.

## Feeds, SSE, and teleop

- **Binary feeds**: `robot.watch_cloud()`, `robot.watch_scan()`,
  `robot.watch_camera(viewer_token)` return `std::optional<Frame>` (`Frame::binary`
  distinguishes binary vs text; empty optional on clean close).
- **SSE**: `Client::events(...)` invokes a callback on the calling thread;
  return `false` to stop and close (choose timeout > 1 s heartbeat).
- **Teleop**: `robot.teleop(client_id)` exposes `move(vx, vy, yaw, manual_mode, request_id)`
  and `hold()`; `close()` or destructor closes the WebSocket so Gateway runs
  its disconnect hold/release path.
