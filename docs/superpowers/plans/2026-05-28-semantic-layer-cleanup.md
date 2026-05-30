# Semantic Layer Cleanup Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the semantic perception and memory layers describe the real module graph clearly without changing navigation behavior.

**Architecture:** Treat `PerceptionModule` as the primary scene-perception module and classify detector, encoder, tracker, and projection as internal capabilities/backends. Keep `ReconstructionModule` and memory modules as separate consumers of `scene_graph`, and make the standalone `EncoderModule` opt-in so the default full stack no longer suggests an unused parallel encoder path.

**Tech Stack:** Python Module-First blueprints, pytest, markdown architecture docs.

---

### Task 1: Document The Real Semantic Layer Contract

**Files:**
- Create: `docs/architecture/semantic_layer_contract.md`

- [x] **Step 1: Write the architecture contract**

Create a document with this content:

```markdown
# Semantic Layer Contract

LingTu's semantic layer is not a linear `Detector -> Encoder -> Memory` pipeline.
The runtime contract is centered on `PerceptionModule.scene_graph`.

## Runtime Boundary

`PerceptionModule` is the primary scene-perception module. It consumes camera
frames, depth, camera intrinsics, and odometry, then publishes:

- `scene_graph`: object, relation, and region context for semantic planning,
  memory, reconstruction, gateway, teleop, and visual servo consumers.
- `detections_3d`: projected object detections for semantic planner consumers.

Detector, encoder, tracker, and projection implementations are capabilities
inside `PerceptionModule`, not peer layers in the default full-stack runtime.

## Clean Layer Names

| Layer | Runtime role | Main modules |
| --- | --- | --- |
| L3 Scene Perception | Build live object and scene context from RGB-D and odometry. | `PerceptionModule` |
| L3 Optional Scene Reconstruction | Maintain RGB-D semantic reconstruction from the same camera and scene context. | `ReconstructionModule` |
| L4 Semantic Memory | Persist and query scene, location, temporal, and vector memory from `scene_graph + odometry`. | `SemanticMapperModule`, `VectorMemoryModule`, `EpisodicMemoryModule`, `TaggedLocationsModule`, `TemporalMemoryModule` |
| L4 Decision | Resolve instructions into navigation goals or visual-servo targets. | `SemanticPlannerModule`, `LLMModule`, `VisualServoModule` |

## Capability Components

`DetectorModule` and `EncoderModule` remain valid standalone modules for
experiments and isolated tests. They are not the default full-stack path.

`PerceptionModule` owns the production scene-perception pipeline:

```text
color/depth/camera_info/odometry
  -> detector backend
  -> optional encoder backend
  -> depth projection
  -> instance tracking
  -> scene_graph + detections_3d
```

## Wiring Contract

`PerceptionModule.scene_graph` fans out to:

- `SemanticPlannerModule`
- `VisualServoModule`
- `SemanticMapperModule`
- `VectorMemoryModule`
- `EpisodicMemoryModule`
- `TemporalMemoryModule`
- `ReconstructionModule`
- `GatewayModule`
- `MCPServerModule`
- optional frontier and teleop consumers

This fan-out is the stable boundary. Consumers must not depend on detector or
encoder internals.

## Non-Goals

- Do not split `PerceptionModule` into detector, encoder, projection, and
  tracker modules until a consumer needs independent scheduling or a shared
  embedding service.
- Do not place memory modules under perception. Memory consumes scene context;
  it does not produce the live scene graph.
- Do not introduce ROS 2 coupling into normal semantic modules.
```

- [x] **Step 2: Review the document for ambiguity**

Check that it distinguishes evidence-level runtime modules from capability
components and states that standalone detector/encoder modules are opt-in.

### Task 2: Make Standalone Encoder Opt-In

**Files:**
- Modify: `src/core/blueprints/stacks/perception.py`

- [x] **Step 1: Change the stack docstring**

Replace the top docstring with:

```python
"""Scene perception stack.

PerceptionModule is the default RGB-D scene-perception boundary. It owns the
detector, encoder, projection, and tracker capabilities needed to publish
scene_graph and detections_3d.
"""
```

- [x] **Step 2: Gate `EncoderModule` behind explicit config**

Change the import/add block so `EncoderModule` is added only when
`enable_standalone_encoder=True` is passed. Keep `PerceptionModule` in the
default path and continue passing the selected `encoder` into it.

Expected implementation shape:

```python
from semantic.perception.semantic_perception.perception_module import PerceptionModule

...
bp.add(PerceptionModule, ..., encoder_type=encoder, ...)

if config.get("enable_standalone_encoder", False):
    from semantic.perception.semantic_perception.encoder_module import EncoderModule
    bp.add(EncoderModule, encoder=encoder)
```

- [x] **Step 3: Keep behavior-compatible comments**

Add one short comment explaining that the standalone encoder is experimental
and not wired into the full-stack scene graph path.

### Task 3: Update Targeted Tests

**Files:**
- Modify: `src/core/tests/test_new_features.py`
- Modify: `src/core/tests/test_sim_semantic_pipeline_blueprint.py`

- [x] **Step 1: Update no-CLIP full-stack test**

Change `test_34_no_clip_startup` so it passes
`enable_standalone_encoder=True` and continues asserting that the standalone
encoder degrades safely when explicitly requested.

- [x] **Step 2: Add default-stack assertion**

In `test_sim_blueprint_wires_real_semantic_pipeline`, assert:

```python
assert "EncoderModule" not in system.modules
```

This locks the new default boundary: `PerceptionModule` is the scene-perception
runtime module, and standalone encoder is opt-in.

- [x] **Step 3: Add opt-in stack assertion**

Add a new test that builds a semantic full stack with
`enable_standalone_encoder=True` and asserts:

```python
assert "EncoderModule" in system.modules
```

### Task 4: Verify

**Files:**
- Test only

- [x] **Step 1: Run focused semantic stack tests**

Run:

```powershell
python -m pytest src/core/tests/test_sim_semantic_pipeline_blueprint.py src/core/tests/test_new_features.py::test_34_no_clip_startup -q
```

Expected: all selected tests pass.

- [x] **Step 2: Run isolated decoupled perception tests**

Run:

```powershell
python -m pytest src/core/tests/test_perception_decoupled.py -q
```

Expected: standalone `DetectorModule` and `EncoderModule` still pass their
isolated contract tests.

- [x] **Step 3: Report remaining risk**

Report whether broad full-stack tests were skipped because the current worktree
already contains unrelated changes.
