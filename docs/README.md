# LingTu Documentation

**Status:** Current documentation index
**Audience:** Developers, integrators, operators, and reviewers
**Runs on:** Local development, `env=sim`, and `env=real`

Start with the shared product workflow: **mapping -> map save/reload ->
localization -> autonomous navigation -> safe stop**. Existing robot support
and calibration remain separate from this delivery priority.

## Choose one page

| Task | Read |
| --- | --- |
| Install and make a first run | [Getting started](getting-started.md) |
| Build, deploy, save/reload a map, and operate a robot | [Operations](operations.md) |
| Decide whether the workflow has passed | [Testing](testing.md) |
| Run MuJoCo or inspect simulation evidence | [Simulation](simulation.md) |
| Find a responsibility and its source of truth | [Architecture](architecture.md) |
| Follow Product lifecycle and native dataflow | [Runtime](runtime.md) |
| Change code or simplify a directory | [Development](development.md) |
| Integrate REST, MCP, or SDK clients | [API](api.md) |
| See remaining delivery gates | [Roadmap](roadmap.md) |
| Understand persistent semantic mapping and paper references | [Persistent semantic mapping](research/semantic-map.md) |

For the first delivery, read **Getting started -> Operations -> Testing**.
The other pages are references for a specific task.

## Sources of truth

Schemas, validated configuration, and owning code define behavior. These
pages explain how to use it; package READMEs hold implementation detail.
Start from [runtime declarations](../config/runtime/README.md),
[source ownership](../src/README.md), [simulation](../sim/README.md), or
[build/deploy scripts](../scripts/README.md).

## Documentation policy

The ten root pages form the maintained handbook and the Web `/guide/`.
FastAPI `/docs` remains the live OpenAPI interface. Field handoffs linked from
[Operations](operations.md#go2-connection-and-debug-records) are contextual
records, not additional handbook chapters or proof of current readiness.

Keep one explanation per responsibility and link to it. Keep generated API
inventories in sync with source. Store new run output in `artifacts/` or an
external evidence store, and preserve active field records when simplifying.
Use [evidence levels](testing.md#evidence-levels) for every capability claim.
