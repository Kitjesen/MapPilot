# LingTu Web — UI and interaction design

This is the current design source of truth. It follows the operator's requested
neutral light/dark palette, an icon-only brand, and a scene-first workspace.
The previous navy/fluorescent-green direction is retired.

## Purpose

Help an operator understand one robot's environment, position, motion, and next
action. Inspection routes, maps, recordings, and diagnostics remain available;
the default view should not require understanding process names or DDS topics.

## Information architecture

- Global controls: a draggable circular paper-plane launcher expands the
  workspace menu, scene actions, Stop, and Settings. It does not reserve a
  full-width header above the scene.
- Scene: one persistent 3D canvas and one contextual inspector. The inspector
  has Status, Layers, and Actions. Detailed map/location/localization tools
  replace the inspector in the same column and provide a Back action.
- Status: connection, measured pose and velocity, planning state, sensor availability.
  Raw coordinates, command components, and rates expand on demand.
  Keep the default view concise: one short status per section, with explanations
  inside details. Avoid repeating disconnected messages and introductory prose.
- Layers: explain what each visible layer represents, with point counts and
  path legends beside their related display controls. Common display toggles
  come first; terrain and specialist diagnostics are progressive disclosure.
- Actions: map tools, saved locations, localization and recording.
  Availability follows the existing Product and motion gates.
- Keyboard teleop is an explicit scene mode, initially off, not an inspector panel.
  Its compact strip floats inside the canvas and exposes only a speed cap,
  input hints and connection state. Keep the inspector usable. Exit or opening a workspace
  drawer unmounts the controller and releases input. Never resume a held key on entry.
  Recording remains in the inspector. Camera preview is shown in the left
  map/scene area through the existing preview surface, with an explicit visible
  control; it must not be hidden behind an inspector-only card.
  Mapping uses green local surface points and a separate blue current scan.
  Keep source identity inside the canvas and explanations in Layers.
- Settings: appearance and system information. It is not a duplicate navigator.

## Data honesty

Connection, control ownership, motion permission, and task state are separate.
A connected stream does not prove readiness for motion. Show missing or stale
values as unavailable; never show placeholder zero speed as measured stop.

The registered scan is a current sensor observation. Accumulated/saved map
points and sampled local safety diagnostics are different layers. A point-free
area does not prove that the full collision grid is clear. Explain this beside
the layer controls and inside sensor details, not only in documentation.

Use actual trajectory samples and scan-time transforms. The robot body follows
measured pose. Without joint telemetry, legs use a fixed display stance; do not
animate fictional walking. A background reference grid is not a live map.

Actionable connection failures and motion holds remain visible while inspecting
layers or actions, in a compact canvas overlay shown only when attention is
needed. Normal connection status belongs to Status, with control details there.
An accepted command is not a confirmed physical outcome.

## Visual language

Use shared tokens in src/App.css. Light: #f5f5f5 canvas, white surfaces,
#1a1c1f text. Dark: #181818 canvas, #212121 surfaces, #ededed text. Primary
controls and selected navigation are neutral. Muted amber indicates a relevant
hold or warning; red is reserved for stop, errors, or destructive actions.

Use the self-hosted Inter and Noto Sans SC UI stack, with local system fallbacks,
tabular figures for telemetry, and monospace for technical identifiers. Main
title 20–22 px; body 15 px; UI labels 14 px; section headings 16 px; secondary
data at least 13 px. Give numerical values stable widths.

Panels use 14–18 px corners, quiet borders, and restrained shadows. Glass is
limited to layered chrome and floating surfaces. Avoid glowing indicators,
ornamental gradients, moving backgrounds, and pulsing normal status.

## Interaction

- Selecting a point previews a goal; a deliberate confirmation submits it.
- Ordinary navigation clicks select a target on the current body-height plane,
  so a ceiling, wall or live return cannot silently set the goal's height. This
  is a UI reference, not observed ground or a guarantee that a route exists.
  The scene menu exposes Same level / 3D surface for both single and continuous
  points; Alt-click temporarily selects a 3D surface. Explicit surface picking
  uses the observed vertex, and height remains editable in the goal settings.
  Keep the selected height visible with two decimal places. Clearing the height
  input leaves it unset and suspends preview instead of silently choosing zero.
- Preview is read-only and is available independently of the motion-start gate.
  A changed start pose invalidates the preview, while the selected goal stays.
  Keep planning feedback in one compact lower-left glass goal card; do not duplicate
  it in toasts. The default card groups target distance, height, planning feedback,
  Settings, Start navigation, and Cancel. Coordinates, speed, and arrival range
  expand through Settings. Camera preview shrinks while a goal is selected and never covers
  the goal actions. Compact secondary view buttons on narrow screens.
- Stop following the camera when selecting a goal. Open saved navigation maps
  in top view; local risk and live scans are opt-in overlays, separate from the
  static traversability legend. Empty paths mean no route found in this attempt.
- Show camera preview directly in the left Scene/map area, with a visible
  close/toggle control. The ordinary preview and browser full-screen view use
  the same preview surface; full-screen uses `documentElement` and keeps the
  global Stop control available. Entering full-screen collapses the inspector;
  exiting restores its previous state. Use `contain` so the full frame stays
  visible.
  A socket connection alone is not live video; use fresh decoded frames and
  actual camera status. Decode new JPEGs before replacing the displayed frame.
- Successful or cancelled task cards dismiss after eight seconds. Failed or
  paused tasks remain visible. Normal goal replacement is not an obstacle alert.
- Resume keeps the selected goal and waits for displayed native state to confirm
  that the control hold has cleared; HTTP acknowledgement is not the UI state.
- Clicking outside a navigation menu only dismisses it, never selects a goal.
- Inspector tabs support arrows, Home/End, clear focus, and a selected state.
- Changing tools preserves the live canvas and its camera.
- Software Stop stays in the global operator dock. Existing reset and motion gates,
  acknowledgement handling, and keyboard-release behavior remain intact.
- Read-only observation exposes viewing/settings, no motion or map mutations.
- Use 160–180 ms opacity/short displacement feedback. Respect reduced motion.
  Never interpolate status numbers or invent movement to make the UI feel live.

## Mapping observation view

The `map` Product opens the local surface point-cloud view. The optional top-down observation view uses a height-band projection. Native `maps.occupancy`
provides the rolling height-band projection: teal is observed free space,
coral is an occupied return, and hatched gray is unknown. These are observation
states, not ground-support or traversability claims. Show the window dimensions
and observed/unknown area within that window, never a map-completion percentage.
Outside the rolling window carries no statement about prior mapping.

The point-cloud view is a separate display of observed surfaces. Live radar is
an independent opt-in overlay; toggling it must not replace or hide the map.
During mapping, clicking inspects the actual grid cell and never submits a
navigation goal. Brief advice belongs in the fixed inspection card; fuller
reading guidance stays in one disclosure. Unavailable or stale grids disappear
instead of keeping old free-space coloring; point clouds can remain as a
clearly labelled reference. Saved navigation maps retain their separate static
support/clearance view and explicit path-preview/send interaction.

## Responsive layout

Desktop uses a flexible canvas and a 290–310 px inspector. Inspector content
uses its natural height rather than an empty full-height white container; long
content can scroll within the available space. Tools never add a third column.
Below 800 px the scene stays first and the inspector follows it;
all controls remain reachable through the compact operator dock. Map identity
and context avoid the launcher and target-mode controls at narrow widths.
Critical text wraps.

## Verification boundary

Validate build, affected UI contracts, and actual browser interaction. Local
preview is disconnected from the robot during design work. Browser rendering
checks are not field navigation acceptance or proof of Go2 deployment.

Scene content starts directly with the map and inspector. Map identity and
read-only/simulation context live in a small canvas overlay, clear of the
draggable launcher and target-mode controls. There is no standalone scene
header, normal-status strip, or permanent point-count/legend/instruction footer.
Map identity uses muted light text without a card. Target-mode controls use a
dark translucent surface matching the 3D canvas in both application themes;
selection is a subtle light fill rather than a white button.
Show compact actionable failure and recovery feedback inside the canvas when
needed; do not reserve space for a normal-state message.

## Operator workflow refinement (implementation in progress)

The primary task is to select a destination, understand the proposed route,
start deliberately, monitor execution, and stop or recover when needed. Judge
layout decisions by this sequence rather than by the number of visible cards.

- Keep a stable, directly clickable Stop control outside the collapsible
  launcher during robot operation, including while disconnected. Route it to
  the existing command owner; do not add an extra confirmation or claim a
  hardware emergency stop. Show request failure and distinguish a stop request
  from measured standstill. Stop now stays fixed outside the launcher and uses
  the existing stop callback.
- Consolidate connection, localization, measured velocity, and available session
  distance in one Status panel. These remain separate facts, not one green
  readiness badge. Put task progress in the task card, with no duplicate planner
  narration in the inspector. Keep diagnostic details one disclosure away.
- Camera starts closed and opens explicitly through the map toolbar icon.
  Closed means a compact entry; opening means a loading state; fresh frames mean
  video. If an opened stream fails, retain the interruption state and its close
  control instead of silently hiding it. Preserve the user's choice during a task.
- Give the goal/task card one stable location. Cover selected, preview pending,
  ready, request pending, executing, paused, blocked, completed, and failed states
  using existing contracts. Single-goal and waypoint controls must expose only
  actions the respective backend supports; a shared appearance must not invent
  pause/resume support. Request acceptance never substitutes for execution state.
- Keep click-to-preview and explicit Start. Dragging the view or dismissing a
  menu must not select a target. Editing a target invalidates its old preview.
  Preserve selected goals through recoverable connection failures.
- Keep the map visually dominant. Identity is quiet text; mode selection is a
  dark translucent control. Main actions need stable contrast, not excessive
  transparency. Preserve the paper-plane brand and existing font stack.
- Use at least 44 by 44 CSS px hit areas as a product target for primary motion
  controls, visible keyboard focus, and click/touch alternatives to hover and
  dragging. This is a product target, not a claim that WCAG AA universally
  requires 44 px. Check ordinary text against 4.5:1 contrast on rendered surfaces.

Implement in bounded slices: Stop access and camera defaults; consolidated
Status; task-card continuity; then responsive and input polish. For each slice,
exercise the affected task in the real frontend with fixture data. Include
disconnect during a command, reopening controls, keyboard focus, and the small
computer's viewport. Supervised field usability remains separate from browser
verification. Record success, unintended actions, and hesitation when an operator
selects/starts/cancels a goal; do not declare usability or WCAG conformance from
an automated test count.

### References and skill roles

- Existing Impeccable: visual hierarchy, restrained materials, layout and critique.
- Existing UI/UX Pro Max: searchable reference material, not the design authority.
- [Vercel Web Interface Guidelines](https://github.com/vercel-labs/agent-skills/tree/main/skills/web-design-guidelines):
  frontend interaction review. Apply rules to supported LingTu tasks; do not add
  dependencies, URL synchronization for every transient control, or stop dialogs
  simply because a general website guideline suggests them.
- [Community Web Accessibility skill](https://github.com/magnus919/agent-skills/tree/main/web-accessibility):
  keyboard, focus, semantics, input adaptation and bounded verification.
- [NN/g progressive disclosure](https://www.nngroup.com/articles/progressive-disclosure/)
  and [status visibility](https://www.nngroup.com/articles/visibility-system-status/):
  defer uncommon detail while retaining frequent actions and truthful feedback.
- [QGroundControl Fly View](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/fly_view.html):
  map/video workspace reference, not a source for quadruped motion semantics.
- [W3C target size](https://www.w3.org/WAI/WCAG22/Understanding/target-size-minimum.html)
  and [contrast](https://www.w3.org/WAI/WCAG22/Understanding/contrast-minimum.html):
  check exact criteria separately from stronger product goals.


### Implemented UI slice — 2026-10-10

- Camera entry sits beside goal mode selection; no empty camera card before
  opening. Closing the video returns keyboard focus to its map entry.
- One robot status card presents connection, localization, measured speed and
  session mileage. Pose, joints and command diagnostics live in one disclosure.
- Goal and existing task cards use dark surfaces with locally scoped contrast
  tokens. Primary goal/task buttons have at least 44 px height.
- Stop is a fixed 48 px button outside the launcher DOM and React event tree;
  using it must not open the hover launcher. Small-screen task cards reserve
  its space. Existing stop semantics and task ownership are unchanged.
- Selection and execution share the map's bottom-left task area. CurrentTaskCard
  keeps its mounted state and existing task subscription while its output portals
  into SceneView. A new draft temporarily takes that area; no new task state
  machine or pause semantics were introduced.
- The inspector can collapse in all modes and return its width to the canvas.
  Camera opening restores it. Stop remains outside that visibility choice.
- Neutral point color is the default, with height color available in Layers.
  Only the display material and reference-grid opacity change; map geometry,
  stored points, picking coordinates and planner input are unchanged.
- Route point numbers focus the corresponding 3D location without submitting a
  goal. Reordering and deletion use the existing route draft operations.

Local browser fixtures exercise camera opening/closing, stop callback, automatic
preview without goal submission, explicit Start, 1440/768/390 px layouts, and
disconnection visibility. These checks do not establish field motion readiness.
