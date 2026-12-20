# Simulation Compatibility

`sim/compat/` keeps the direct Python simulation engine, fallback sensor code,
and reference assets needed by existing compatibility paths.

## Contents

- `engine/`: the legacy in-process Python engine and its direct-engine worlds.

## Boundary

This directory is not a Catalog root and does not define the generic runtime.
New packages belong in `sim/packages/`; new runtime behavior belongs in
`sim/runtime/`. Add compatibility code here only when an existing supported
path still requires it.
