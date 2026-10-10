# LingTu research notes

This directory contains research references used to shape product decisions.
The papers and notes here are evidence for design choices, not evidence that
LingTu already implements the techniques described in them.

The product boundary remains the native mapping -> save/reload -> localization
-> autonomous navigation workflow. Research code must not become a second map
owner or bypass native collision, traversability, localization, or motion
gates.

See [Persistent semantic mapping](semantic-map.md) for the
current design, the map-layer vocabulary, the `object_memory` proposal, and
the implementation status. Downloaded papers are indexed in
[papers/README.md](papers/README.md).

Use [Semantic-map dataset plan](semantic-dataset-plan.md) for the evidence
ladder, current local dataset inventory, and the next multimodal recording
milestone.

Use [Semantic-dataset benchmarks](semantic-dataset-benchmarks.md) for the
downloaded 3DSSG adapter, the first reproducible scene-graph run, and the
planned Replica, SemanticKITTI, and KITTI-360 validation stages.

Use [Semantic-dataset progress](semantic-dataset-progress.md) for the
timestamped execution record, commands, outputs, evidence levels, and the
next acceptance gate.

Use [Semantic-navigation implementation](semantic-navigation-implementation.md)
for the OVI-MAP, OneMap, and HOV-SG comparison and the evidence required before
calling the text-to-motion loop a paper-level result.

Use [2026 semantic-navigation comparison](semantic-navigation-2026-comparison.md)
for the verified SysNav, VL-Nav, and language-to-goal platform matrix and the
first HabitatSim implementation slice.

Use [VL-Nav reproduction](vlnav.md) as the current implementation and evidence
ledger: the fixed 2026 paper version, selection kernel, server setup, and the
remaining perception-to-navigation loop.

Use [Room / floor / object validation](room-hierarchy-validation.md) for the
smallest HOV-SG-aligned hierarchy check, the official-dataset room-label gap,
and the next permitted room/region data gate.

Use [Natural-language person-follow experiment](person-follow.md) for the
real-video Qwen3-VL target-selection and tracking evidence, the retained
reacquisition failures, and the passing controlled RGB-D/native MuJoCo follow
test. Their combined language-to-motion loop remains unverified.
