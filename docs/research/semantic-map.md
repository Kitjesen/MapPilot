# Persistent semantic mapping

**Status:** Design and implementation audit, 2026-10-02  
**Scope:** The shared mapping -> save/reload -> localization -> autonomous
navigation product path, with semantic queries and language task planning as
optional capabilities.

This document separates three things that are easy to mix together:

1. the native geometric map that can authorize motion;
2. a persistent semantic index that explains what the geometry may represent;
3. an LLM-facing representation that can answer a task without becoming a
   second planner or map owner.

The papers in [the local index](papers/README.md) motivate the design. They do
not define LingTu's wire contracts and do not prove field readiness.

## The six terms are not six semantic relations

The following names come from the LingTu map and navigation contracts. They are
different products with different owners and lifetimes, rather than six fields
that should all be copied into `object_memory`.

| Term | Meaning in LingTu | Lifetime | Can it authorize motion? |
| --- | --- | --- | --- |
| `live point cloud` | Current or rolling registered sensor observations used to update the live map and show recent geometry | milliseconds to minutes | No; it is observation evidence |
| `occupancy` | Voxel or grid belief that space is occupied, free, or unknown | live and/or saved derived artifact | Only through the native navigation contract; a display projection is not enough |
| `collision geometry` | 3D body-clearance representation, including the inflated collision envelope queried by SCAN/local safety | live, generation-stamped | Yes, as an input to native collision and final safety checks |
| `elevation` | Estimated surface height and local support shape | live or saved derived artifact | No by itself; it cannot establish clearance or free space |
| `local traversability` | Rolling control-risk/support data for the current robot and Product | short-lived, Product-dependent | Only through the declared native traversability owner; it is not semantic memory |
| `saved map` | The complete versioned map package: source geometry, metadata, navigation artifacts, and optional products | persistent, bound to `map_id` and `content_epoch` | Only after activation and all native readiness gates pass |

The source of these exact boundaries is the repository's native map contract,
especially [`src/maps/README.md`](../../src/maps/README.md),
[`docs/runtime.md`](../runtime.md), and the mapd/navigation code. No single
paper defines this six-item list. The research papers mainly inform the
semantic layer described below.

The important non-duplication rule is:

```text
object_memory.geometry_ref -> map_id + content_epoch + frame_id + spatial bounds
```

`object_memory` points at native geometry. It does not contain a private copy
of occupancy, collision geometry, elevation, or traversability.

## Proposed semantic layers

The useful product structure is deliberately small:

```text
native geometric map
  ├─ live point cloud
  ├─ occupancy / free / unknown evidence
  ├─ collision geometry
  ├─ elevation and support estimates
  └─ Product-specific local traversability

persistent semantic index
  ├─ object_memory: stable objects and their geometry references
  ├─ place/region nodes: rooms, floors, doors, stairs, named areas
  ├─ relations: near, inside, connected_to, above, blocks, leads_to
  └─ observation history and confidence

LLM representation
  └─ compact, read-only text/JSON projection of the semantic index
```

The first semantic release should keep only stable, useful nodes. It should
not persist every per-point embedding or every transient person detection.
This follows the task-driven compression idea in [Clio](https://arxiv.org/abs/2404.13696),
the object-centric representation in [FindAnything](https://arxiv.org/abs/2504.08603),
and the compact language-facing representation in [Tag Map](https://proceedings.mlr.press/v270/zhang25e.html).

## What `object_memory` means

`object_memory` is a map-bound object index, not another point-cloud map and
not the current frame's `SceneGraph`. One record should carry enough evidence
to find a candidate and enough identity to avoid silently attaching an old
object to a new map:

```text
object_id                 stable within one map identity
map_id
content_epoch
frame_id                  normally map
kind                      structural, furniture, device, person, etc.
label                     canonical label
aliases                   operator and open-vocabulary names
centroid / extent         3D summary geometry
geometry_ref              native voxel/submap/bounds reference
static_dynamic_class      structural, semi-static, or dynamic
existence_confidence
label_confidence
first_seen / last_seen
observation_count
state                     stable, moved, removed, uncertain, or stale
source                    sensor/model/review provenance
```

Relations are separate typed edges so that a weak label does not become a
false geometric fact:

```text
(object_42, inside, room_3)
(object_42, near, desk_7)
(room_3, connected_to, corridor_1)
(door_2, leads_to, room_3)
```

Every edge should carry the same map identity plus its own confidence and
last-observed time. `near` and `inside` are semantic hypotheses; native
collision and route queries remain authoritative for movement.

The hierarchy pattern is supported by [HOV-SG](https://arxiv.org/abs/2403.17846),
[Open3DSG](https://arxiv.org/abs/2312.02343), and [OrionNav](https://arxiv.org/abs/2410.06239).
The long-lived association and stale/moved handling are closer to
[SuperMap](https://arxiv.org/abs/2608.22896) and [DualMap](https://arxiv.org/abs/2506.01950).
These are design references, not classes already present in LingTu.

## How a semantic relation is added

The relation must be produced from a typed observation transaction:

```text
RGB-D / LiDAR observation
  -> map-frame geometry and detections
  -> deterministic object association
  -> object and relation update
  -> semantic artifact snapshot
  -> query/resolver
  -> native preview plan
  -> normal goal admission and motion gates
```

The association code, rather than an LLM, decides whether a new observation
matches an existing object. It uses the available 3D centroid/extent, label
compatibility, feature similarity, time continuity, and observation quality.
One missed frame lowers confidence; it does not immediately delete a stable
object. A moved object changes state and geometry history. A dynamic person or
temporary obstacle is retained as short-lived context and is not silently
written into static navigation geometry.

For LLM use, expose a small read-only projection such as:

```json
{
  "map_id": "building_a",
  "content_epoch": 42,
  "frame_id": "map",
  "objects": [
    {"object_id": "object_42", "label": "chair", "room": "office",
     "state": "stable", "confidence": 0.91}
  ]
}
```

The LLM may return a semantic candidate or a task decomposition. A
deterministic resolver then rechecks the active map identity, object freshness,
geometry reference, approach pose, and native `preview_plan`. Only the native
planner can turn that candidate into an executable route. This preserves the
boundary described by [DualMap](https://arxiv.org/abs/2506.01950) and the
language-facing map idea in [Tag Map](https://proceedings.mlr.press/v270/zhang25e.html)
without giving an LLM authority over coordinates, collision, or velocity.

## Task decomposition and robot execution

The robot-facing loop should be split into four contracts:

```text
user instruction
  -> LLM TaskPlan / TaskStep
  -> semantic query against the current hierarchical graph
  -> typed GoalCandidate
  -> native preview_plan
  -> native goal admission and execution
```

For example, “去会议室，找到靠近桌子的箱子，然后停在它前面” becomes
symbolic steps, rather than a list of model-invented coordinates:

```json
{
  "task_id": "task-001",
  "steps": [
    {"id": "room", "action": "resolve_room", "label": "meeting_room"},
    {"id": "box", "action": "resolve_object", "label": "box",
     "relation": {"predicate": "near", "label": "table"}},
    {"id": "go", "action": "navigate_to_candidate", "target_ref": "box",
     "stand_off_m": 1.0}
  ]
}
```

The current repository already has the transport and lifecycle surfaces:

| Stage | Existing surface |
| --- | --- |
| Submit natural language | MCP `send_instruction`, Gateway `/api/v1/instruction` |
| Ask for an LLM task loop | MCP `run_agent_task` when the semantic planner Product is loaded |
| Read the scene | MCP `get_scene_graph`; the returned snapshot now includes hierarchy fields when available |
| Rule/LLM decomposition | `SemanticPlannerModule.decompose_task` and `AgentPlannerModule` |
| Ground the active step | MCP `resolve_task_step`; queries the current `SceneGraph` and returns a candidate with `map_id`, `content_epoch`, and `frame_id` without dispatching motion |
| Semantic motion request | `navigate_to_object` / planner-owned instruction submission |
| Coordinate navigation adapter | `NavSkills.navigate_to`, which still goes through `nav.goals` |
| Native execution status | `get_navigation_status`, `get_navigation_result`, and native task status |

The first-stage `decompose_task` contract stops here. A rule-parsed command
returns `status: "parsed"` with a `task_plan.v1` symbolic plan. A complex command
returns `status: "needs_llm"` together with the decomposition prompt; it does
not invent a navigation subgoal. The later `parse_decomposition_response`
step accepts the LLM JSON and still strips coordinate, pose, and map-frame
fields before a semantic resolver is allowed to inspect the scene.

The next boundary is deliberately read-only: `resolve_task_step` takes that
symbolic plan, selects its pending step, and asks the existing fast resolver
to match a room or object in the current graph. For example, a `navigate`
step targeting `office` can return the room-center candidate, while a `find`
step with `relation=near` and `reference=desk` queries `box near desk`. The
result carries the graph's map identity and content epoch. It is a candidate,
not a motion admission; native preview and the navigation task lifecycle still
come later.

The normal instruction path now stops compound sentences at
`TASK_DECOMPOSITION_REQUIRED` instead of sending the whole sentence through
the single-goal navigation shortcut. Once the LLM returns a `task_plan.v1`
payload, the active step can be grounded explicitly and checked against the
current navigation map identity.

The actual authority chain is:

```text
MCP / Gateway
  -> AgentPlanner or SemanticPlanner
  -> semantic resolver
  -> nav.goals
  -> native global planner
  -> native local planner and collision gates
  -> lingtu-driver
  -> robot
```

MCP does not need a direct velocity or Brainstem tool. The existing `@skill`
discovery provides a control surface while keeping the native planner and
driver as the motion owners. `emergency_stop` remains a separate operator or
system safety action, not a normal LLM task step.

There is one current limitation to resolve before claiming a fully symbolic
LLM product: the internal AgentLoop still includes a coordinate-oriented
`navigate_to` handler for compatibility and tests. The semantic product should
eventually expose `resolve_target -> preview_plan -> execute_goal(plan_id)` to
the model and keep raw coordinate submission as an operator or planner-owned
adapter. The native gate already exists; this is a tool-catalog and task-plan
contract gap, not a reason to give the model direct driver access.

## How to verify the hierarchical scene graph

Verification is staged. A scene graph JSON containing rooms is not enough.

### L0: runtime message contract

Use a fixed tracker snapshot containing a floor, two rooms, groups, a door,
objects, and a `near` relation. Verify that:

1. the adapter preserves floor, room, group, object, and relation IDs;
2. room centers are retained;
3. `graph_level` is `hierarchical`;
4. `validate_hierarchy()` returns no errors;
5. serialization and deserialization preserve all hierarchy edges;
6. an unknown child or a hierarchy cycle is rejected by the structural check.

This is now covered by
[`tests/perception/test_scene_hierarchy.py`](../../tests/perception/test_scene_hierarchy.py).

### L1: semantic query and plan preview

Feed the validated graph to the semantic resolver and resolve:

```text
room = meeting_room
object = box
relation = near(table)
```

The result must include `object_id`, `map_id`, `content_epoch`, `frame_id`,
and semantic evidence. The resolver then calls native `preview_plan`; a
non-feasible preview must not call `send_goal`. A feasible preview produces a
native plan token or equivalent goal-admission receipt.

### L2: task lifecycle

Drive the same task through success, native rejection, localization
`DEGRADED`, timeout, cancellation, and map-identity change. The current step
must be the only step that can advance; a late recovery result from an old task
must not issue a new goal. The task result must distinguish LLM completion from
verified native motion completion.

### L3/L4: simulation and supervised field

Run the no-motion Product and native preview tests first. Simulation can prove
the task and navigation contracts, but it does not prove real locomotion.
Supervised field motion is the final gate after the graph, preview, localization,
collision, and stop paths are all green.

## What is implemented today

The answer to “这些层都已经梳理并把代码写好了吗” is **还没有全部完成**.
There is useful infrastructure, but not an end-to-end persistent semantic-map
product:

| Area | Current state | Evidence |
| --- | --- | --- |
| Native geometric layers | Implemented and owned by `mapd`/native navigation | [`src/maps/README.md`](../../src/maps/README.md), [`docs/runtime.md`](../runtime.md) |
| Runtime `SceneGraph` | Carries the flat compatibility fields plus tracker hierarchy records, map identity, content epoch, room centers, and structural validation | [`src/runtime/msgs/semantic.py`](../../src/runtime/msgs/semantic.py), [`src/perception/pipeline.py`](../../src/perception/pipeline.py), [`tests/perception/test_scene_hierarchy.py`](../../tests/perception/test_scene_hierarchy.py) |
| Semantic point labels | Per-frame projection exists; the current reconstruction path still needs one consistent frame contract before native ingestion | [`src/perception/reconstruction/reconstruction_module.py`](../../src/perception/reconstruction/reconstruction_module.py) |
| Semantic voxel core | Implemented as a native query/update/store foundation | [`src/maps/include/lingtu/maps/semantic/occupancy.hpp`](../../src/maps/include/lingtu/maps/semantic/occupancy.hpp), [`src/maps/cpp/semantic/occupancy.cpp`](../../src/maps/cpp/semantic/occupancy.cpp) |
| `semantic_map.bin` | Save/build support exists, but it is explicitly query-only and is not an activation-ready planning artifact | [`src/maps/cpp/build/pipeline.cpp`](../../src/maps/cpp/build/pipeline.cpp) |
| Live semantic ingestion in `mapd` | Not complete; there is no finished semantic DDS observation contract wired into `LiveMapEngine` | [`src/maps/cpp/mapd/`](../../src/maps/cpp/mapd/), [`src/message/idl/maps.idl`](../../src/message/idl/maps.idl) |
| Persistent `object_memory` | Not implemented as a map-bound native artifact with stable identity, history, and moved/stale state | [`src/memory/README.md`](../../src/memory/README.md) describes memory ownership |
| LLM semantic resolver to native preview | Offline contract now covers symbolic decomposition, hierarchy grounding, preview gating, and rejection; plan-token execution and persistent identity remain unfinished | [`tests/integration/semantic/test_task_flow.py`](../../tests/integration/semantic/test_task_flow.py), [`src/memory/README.md`](../../src/memory/README.md) |

The existing Python memory modules are useful semantic context, room/object
knowledge, temporal sightings, and vector retrieval. They are intentionally
not the owner of LiDAR accumulation, occupancy, save/reload, localization, or
motion. A new Python database for `object_memory` would create the second map
identity problem we are trying to avoid.

## Implementation order

The missing work should be done in this order, with one owner per boundary:

1. Make semantic labels and their points use the same declared frame.
2. Carry `map_id`, `content_epoch`, `reset_epoch`, and observation sequence
   through the semantic observation contract.
3. Add a typed semantic-label DDS input to `mapd`, reusing the existing map
   observation identity rather than sending the point cloud a second time.
4. Attach the existing semantic voxel core to live `mapd` state and reset it
   on map activation/reset.
5. Save semantic voxels and object records in the same native `MapStore`
   staging/activation transaction; do not add a second active-map store.
6. Add deterministic object association and relation confidence/history.
7. Expose a read-only semantic query and a native approach-pose/preview-plan
   resolver.
8. Connect an LLM only to the compact query and task-decomposition surface.

The first release is complete only when an LLM can be disabled and the native
mapping, save/reload, localization, global planning, local safety, and stop
path still work unchanged.
