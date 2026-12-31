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
| Understand product scope, user workflow, and delivery limits | [Product](product.md) |
| Install and make a first run | [Getting started](getting-started.md) |
| Map, save/reload, navigate, take over, and stop | [Operations](operations.md) |
| Map acquisition, save audit, Agent repair, and planning pipeline | [Map pipeline](map-pipeline.md) |
| Offline Go2 mapping handoff | [Go2 offline mapping](operations/go2-offline-mapping.md) |
| Decide whether the workflow has passed | [Testing](testing.md) |
| Run MuJoCo or inspect simulation evidence | [Simulation](simulation.md) |
| Find a responsibility and its source of truth | [Architecture](architecture.md) |
| Follow Product lifecycle and native dataflow | [Runtime](runtime.md) |
| Change code or simplify a directory | [Development](development.md) |
| Integrate REST, MCP, or SDK clients | [API](api.md) |
| See the current task, next action, evidence and delivery gates | [Roadmap](roadmap.md#current-delivery-cycle) |

For an operator, read **Product -> Getting started -> Operations**. For delivery,
continue with **Testing -> Roadmap**. Developers use Architecture, Runtime,
Development and API as references; simulation procedures belong in Simulation.

## Sources of truth

Schemas, validated configuration, and owning code define behavior. These
pages explain how to use it; package READMEs hold implementation detail.
Start from [runtime declarations](../config/system/README.md),
[source ownership](../src/README.md), [simulation](../sim/README.md), or
[build/deploy scripts](../scripts/README.md).

## Documentation policy

The root handbook pages are the maintained user, developer, and qualification
documentation. FastAPI `/docs` remains the live OpenAPI interface. The directory
boundaries are:

| Location | Purpose | Update when |
| --- | --- | --- |
| Root handbook | Current product scope, procedures, contracts and qualification policy | Supported behavior or operator workflow changes |
| [Roadmap](roadmap.md#current-delivery-cycle) | One current task, remaining work and delivery gates | Evidence or priorities change |
| `operations/` | Field handoffs and operational records (such as [Go2 offline mapping](operations/go2-offline-mapping.md)) | A named run needs its context recorded |
| `research/` | Focused reference notes (such as [SLAM localizer ROS notes](research/slam-localizer-ros-notes.md)) | Research evidence changes |
| Package READMEs | Implementation, build and configuration details owned by that package | The owning package changes |

Historical records and design notes are not proof of current readiness and are
not maintained as root handbook chapters. Published capabilities must refer to
the relevant evidence, not simply to a historical note or an old successful run.

Keep one explanation per responsibility and link to it. Keep generated API
inventories in sync with source. Store new run output in `artifacts/` or an
external evidence store, and preserve active field records when simplifying.
Handbook snapshots and unreviewed run exports belong in generated artifacts.
Generated evidence kept only in local `build/` or `artifacts/` directories is
listed as a code-formatted repository path, rather than a checkout-local link.
Retain its provenance and evidence limits; a path alone is not published proof.
Use [evidence levels](testing.md#evidence-levels) for every capability claim.
Before publishing, review the local material and obtain confirmation as recorded
in [the current delivery rules](roadmap.md#current-delivery-cycle).
