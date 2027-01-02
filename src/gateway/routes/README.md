# Gateway Routes (`src/gateway/routes/`)

Route files register HTTP endpoints on the Gateway FastAPI app. Keep route
handlers thin: parse input, call a service/helper, return a response.

| File | Role |
| --- | --- |
| `agent_workspace.py` | Conversation workspace, sharing, and agent task routes |
| `body.py` | Explicit robot body commands (stand, sit, motor enable/disable) |
| `camera.py` | Camera snapshot and media status endpoints |
| `commands.py` | Shared operator commands: stop, lease, instruction, visual servo |
| `health.py` | Health, metrics, liveness, and readiness probes |
| `inspection.py` | Inspection route commands, status, and evidence-facing endpoints |
| `mode.py` | Online runtime mode status and switching (`/api/v1/mode*`) |
| `operations.py` | Operator actions and retained operation receipts |
| `sensor_control.py` | Sensor toggle and configuration endpoints |
| `status.py` | Read-only aggregate state, scene graph, localization, and runtime dataflow |
| `video.py` | WHEP/WebRTC signaling and video stream endpoints |

Domain-specific route modules also live in [`../maps/`](../maps/routes.py) (map
operations, saves, and tagged locations) and [`../navigation/`](../navigation/actions.py)
(navigation goals, task control, and status queries); SSE/WebSocket streams are
wired in `../services/sse.py` and `../app_factory.py`.

If a route starts making navigation, SLAM, or map lifecycle decisions itself,
move that logic to the owning module/service and keep the route as a caller.
`../app_factory.py` registers each route owner explicitly.
