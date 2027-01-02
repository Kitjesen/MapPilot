# LingTu Documentation

**Status:** Current documentation index
**Audience:** Developers, integrators, operators, and reviewers
**Runs on:** Local development, `env=sim`, and `env=real`

Start with [Product](product.md): what LingTu delivers, how an operator uses it,
and which capabilities still need qualification. The shared delivery workflow is
**mapping -> map save/reload -> localization -> autonomous navigation -> safe stop**.

## Choose one page

| Task | Read |
| --- | --- |
| Understand product scope, user workflow, and delivery limits `[ZH]` | [Product](product.md) |
| Install and make a first run | [Getting started](getting-started.md) |
| Map, save/reload, navigate, take over, and stop | [Operations](operations.md) |
| Map acquisition, save audit, Agent repair, and planning pipeline `[ZH]` | [Map pipeline](map-pipeline.md) |
| Offline Go2 mapping handoff `[ZH]` | [Go2 offline mapping](operations/go2-offline-mapping.md) |
| Decide whether the workflow has passed | [Testing](testing.md) |
| Run MuJoCo or inspect simulation evidence | [Simulation](simulation.md) |
| Find a responsibility and its source of truth | [Architecture](architecture.md) |
| Follow Product lifecycle and native dataflow | [Runtime](runtime.md) |
| Change code or simplify a directory | [Development](development.md) |
| Integrate REST, MCP, or SDK clients | [API](api.md) |
| See the current task, next action, evidence and delivery gates `[ZH]` | [Roadmap](roadmap.md#current-delivery-cycle) |

### Reading paths by role

- **Field operator**: [Product](product.md) → [Getting started](getting-started.md) → [Operations](operations.md) → [Operations records](operations/README.md)
- **Simulation / QA engineer**: [Simulation](simulation.md) → [Testing](testing.md) → [`sim/`](../sim/README.md) → [`tests/`](../tests/README.md)
- **Rust kernel / runtime developer**: [Architecture](architecture.md) → [Runtime](runtime.md) → [`src/kernels/`](../src/kernels/README.md) → [`src/kernels/nav/`](../src/kernels/nav/README.md)
- **Web / SDK / Host integrator**: [API](api.md) → [`web/`](../web/README.md) → [`sdk/`](../sdk/README.md) → [Development](development.md)

## Sources of truth

Schemas, validated configuration, and owning code define behavior; package READMEs hold implementation detail:

- [Source layout](../src/README.md) · [Rust workspace](../src/kernels/README.md) · [System declarations](../config/system/README.md) · [Robot configs](../config/robots/README.md)
- [Simulation](../sim/README.md) · [Web console](../web/README.md) · [SDKs](../sdk/README.md) · [Scripts](../scripts/README.md) · [Tools](../tools/README.md) · [Tests](../tests/README.md)

## Documentation policy

| Location | Purpose | Update when |
| --- | --- | --- |
| Root handbook (`docs/*.md`) | Current product scope, procedures, contracts, and qualification policy | Supported behavior or operator workflow changes |
| [Roadmap](roadmap.md#current-delivery-cycle) | Current delivery queue, remaining work, and field gates | Evidence or priorities change |
| [`operations/`](operations/README.md) | Named field handoffs and dated run records | A field run needs its context recorded |
| [`research/`](research/README.md) | Design notes, surveys, and ablations (not release proof) | Exploratory research changes |
| Package READMEs | Implementation, build, and config detail owned by that package | The owning package changes |

- Keep **one canonical owner per fact** and link to it instead of copying volatile lists.
- Live HTTP schemas are served by FastAPI `/docs` and checked against [`docs/api.md`](api.md).
- Cite [evidence levels](testing.md#evidence-levels) for every capability claim; historical notes and local `build/` / `artifacts/` paths are not proof of field readiness.
