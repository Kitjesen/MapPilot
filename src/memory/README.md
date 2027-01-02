# Memory

`memory/` stores semantic context around a robot run. It answers questions
such as “what did we see here?”, “what is this place called?”, and “what
objects were observed recently?”. It helps semantic tasks, operator queries,
inspection review, and exploration heuristics.

It is not the robot's geometric map. LiDAR accumulation, map save/reload,
localization, traversability, global planning, and final motion remain owned by
the native map, SLAM, and navigation services. A memory result can suggest or
resolve a semantic target; it cannot authorize motion or replace TopoNav3D
and the local planner.

The [episodic and spatial memory notes](../../docs/research/episodic-spatial-memory.md)
trace a passing observation through later image recall and an explicit return
visit; see [`GLOSSARY.md`](GLOSSARY.md) for the Chinese memory terminology
(`目击`, `情景`, `空间记忆`, `任务记忆`, `现场确认`). They describe the local
replay, evidence limits and remaining work on long-term identity and persistence.

## What is active today

The memory stack is created by
[`src/lingtu/assembly/host/stacks/memory.py`](../lingtu/assembly/host/stacks/memory.py)
only when the resolved Host enables semantic planning. The standard `map` and
`nav` Products therefore do not depend on this directory for the core
建图 → 保存/重载 → 定位 → 自主导航 path.

| Runtime module | What it remembers | Where it is used |
| --- | --- | --- |
| `modules/semantic.py` | Room/object knowledge and a semantic topology graph derived from `SceneGraph` | Semantic planner room summaries, object queries, and exploration hints |
| `modules/episodic.py` | Sampled capture poses and current detections, including new labels at a stationary pose | Recent history summaries and MCP queries within the running Host |
| `modules/locations.py` | Operator-named poses and aliases in `tagged_locations.json` | Named-goal resolution and location APIs when the module is present |
| `modules/vector.py` | Text embeddings of detected labels, plus a separate cache of actual image embeddings with a compatible CLIP backend | Candidate viewpoints and on-demand image ranking |
| `modules/temporal.py` | JSONL summaries, SQLite object rows and a bounded `visual_frames` table of JPEG thumbnails, observations and site reviews | Temporal queries and visual history across Host sessions |

The [semantic Host](../lingtu/assembly/host/wiring/semantic.py) sends the same
`SemanticObservation` to the planner and the episodic, temporal and vector
modules. Each index retains its own sampling policy. A retained track in the
fused graph alone cannot create a new sighting. Standalone compositions may
still supply a scene graph and pose separately.

With `visual_search` enabled, the [planner's online memory](../decision/semantic_navigation/scene_memory.py)
retains sparse photos even without an active task or a detected label. A capture
can contribute at most one hit to a site. The [visibility check](spatial/visibility.py)
uses calibrated depth at the old surface and a nearby reference. Occlusion,
partial coverage and missing depth leave the position unresolved. A confirmed
local clearance or a distinct dominant colour change retires that candidate
while preserving the sighting and its review.

The default live budget is 48 thumbnails including the 12 latest full frames.
With `persist_scene_memory`, a configured `TemporalMemoryModule.save_dir`,
a map ID and a positive content epoch, the existing writer stores retained
thumbnails, metadata and available object crops in `temporal_memory.db`.
The writer stores larger captures' detection crops before the full scene is
resized, limiting the region's longest edge to 320 pixels. The crops and
their query-time features expire with the source row. The visual table keeps up
to `max_records` rows across maps (default 1,000). On the same map and epoch
the Host opens the latest 48 archived thumbnails and restores up to 96
unresolved surface patches for comparison with a new frame. Older stored
views can be retrieved by ID, capture cutoff or matching labels and reviews.
Full frames are process-local. A restored patch contributes no live landmark
hits. Room topology, operator tags and task state keep their existing owners.

Agent, chat and MCP use `query_memory` to read photos, positions and later
reviews. `as_of` is an inclusive capture-time cutoff in Unix seconds.
`similar_to` takes a saved snapshot ID and excludes the example from the
results. A compatible CLIP encoder ranks all retained photos on that map and epoch
through the capture cutoff. A background worker indexes new and unindexed
photos after the writer commits them. Queries can also compute missing
features. Embeddings are cached in the source rows and expire with them.
Only a bounded selection of older photos is loaded for display after ranking.
Scores are visual hints. Without it, text queries still return label and
time matches. [Tests](../../tests/decision/test_scene_changes.py) cover
multiple instances, late labels, negative observations, pagination and restart.

For a change over time, use `timeline=true` with an object label. In a history
query `site` focuses on one location record and `since` starts an inclusive capture
interval ending at `as_of`. Either enables the timeline. It selects retained
observations and reviews by capture time without image ranking. A single
extra thumbnail holds the latest detection or matching surface until that
run ends. The camera also retains cited photos on its next observation.
A clean stop or map switch saves the tail in its original context.

The timeline reports retained detections, reviews and key frames per site.
Use `all_frames=true` for a paged view of every retained event photo in
the interval. The default is the same summary with representative photos.
These counts cannot establish the number of distinct physical objects.

[Episode summaries](spatial/episodic.py) link a direct detection,
optional later surface support, and the first contrary observation.
A matching depth surface can narrow a clearance interval. Only a direct
sighting can establish colour. Missing support within a time range leaves
the change window absent. For a pair with direct photos, `comparison`
distinguishes simultaneous detections from a new sighting after clearance.
The 3D separation describes two measurements. It cannot establish identity.
[Timeline tests](../../tests/decision/test_visual_episodes.py)
cover repeated sightings, map changes, cache eviction and restart.

With a photo and site, `relative=before|through|after` filters the retained
observations before a summary is built. `detail=true` reads one direct
detection, with the capture or thumbnail identified as its source. A review
box describes an earlier surface and cannot supply a direct sighting.

For a regional visual search, use `similar_to` and `site` together. The
existing index worker prepares missing region vectors on demand, using
batches of up to four images with a batch-capable encoder. An
`indexing` response describes pending work. Repeat the same query to read
the finished ranking. Each record contributes its highest-scoring crop.
The reference and co-visible sites are left out. `exclude_sites` narrows
just this search. See [the evidence and limits](../../docs/research/interactive-visual-memory.md)
and [the region search tests](../../tests/decision/test_region_recall.py).

The [conversation store](../decision/tasks/conversation.py) keeps explicit
operator statements separate from sensor observations. A visual note cites
one or two direct detections. Read it by either snapshot and site through
`read_robot_memory`. Quoting and filtering photos only changes the draft or
current query. An approved note cannot change the camera record, rankings or
motion state. See [the note tests](../../tests/decision/test_visual_notes.py).

These modules are optional Host components. Their unit tests prove their local
contracts; they do not prove that a `map`/`nav` field RunPlan loads them or that
their output is safe to execute as a motion command.

Vector retrieval has an additional admission rule: a stored observation is a
semantic candidate only when its scene, pose, and navigation-state snapshot
are fresh and bound to the active map/version. Older or unbound observations
remain useful for history queries, but they are not sent directly to the motion
stack. Changing maps re-evaluates candidate eligibility without deleting the
history. For a visual object search, a vector hint can select a view only
when its capture time and sequence also match a retained snapshot. A return
visit requires the usual planning preview and fresh visual confirmation.

## The four code areas

The folders describe implementation responsibility rather than four different
“memory products”:

| Folder | Owns | Important entry points |
| --- | --- | --- |
| `modules/` | Host adapters, subscriptions, skills, and outputs | The five modules listed above |
| `spatial/` | Places, named locations, episodes, room inference, and semantic topology data structures | `places.py`, `tagged_locations.py`, `episodic.py`, `topology_graph.py` |
| `knowledge/` | Room/object relations, semantic priors, and lateral belief propagation | `room_object_kg.py`, `semantic_prior.py`, `belief/` |
| `storage/` | Persistence used by active consumers | `temporal_store.py` and the SQLite backend used by episodic memory |

## Two location stores that still need one owner

There are two intentionally visible location entry points:

- `spatial/tagged_locations.py` stores operator tags in a Host JSON file.
- `spatial/places.py` reads canonical map-bound POIs from mapd `pois.tsv` and
  serves the `/api/v1/places` APIs.

They do not synchronize automatically. The map-bound POI path is the durable
direction for productization; the JSON tag path remains a compatibility layer
until name/alias migration and map-change behavior are complete. See
[`docs/roadmap.md`](../../docs/roadmap.md#map-bound-places).

## What is deliberately not here

- Point-cloud or occupancy-map ownership
- SLAM or `map ← odom` correction
- Relocalization health and degraded-state transitions
- TopoNav3D global paths, local collision checks, or `cmd_vel`

Keeping these boundaries explicit prevents semantic history from being used as
navigation truth. The next useful memory work is to finish the map-bound place
ownership migration, then decide which optional semantic modules deserve a
field RunPlan; adding more storage abstractions or an unconnected mission
logger does not advance the core navigation product.
