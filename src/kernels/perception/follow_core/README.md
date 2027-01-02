# TriLock — Tri-Tier Gated Cloud-Edge Person-Following Core (`lingtu_follow_core`)

**Status:** Design specification and pure-Rust core implementation  
**Applies to:** [`lingtu_follow_core`](Cargo.toml), [`lingtu_follow_rt`](../follow_rt/Cargo.toml), [`FollowRuntime`](../follow_rt/src/lib.rs), [`lingtu_vision_core`](../vision_core/Cargo.toml)  
**Contract:** System 2 Cloud VLM (0–1 Hz async, optional) · System 1 Edge Rust (`15–30 Hz` target) · System 0 Pure-Rust 3D Nav & Safety (`50+ Hz`)

```text
  System 2 · Cloud VLM (0–1 Hz async, optional)
  └─ OpenAI-compatible VLM: NL select / Yellow-zone Re-ID / candidate review
                      │ (<= 1 in-flight, 2.0 s timeout, >= 1.0 s cooldown)
                      ▼
  System 1 · Edge Rust (lingtu_follow_core + lingtu_follow_rt in lingtu_gateway)
  ├─ Stage 1: Perceive & Track     (follow_rt::intake, projection.rs, byte_track.rs, candidates.rs)
  ├─ Stage 2: Tri-Zone Gate/Memory (person_tracker/, engine/, follow_rt::runtime)
  └─ Stage 3: Motion & Recovery    (motion.rs, engine/)
                      │ (bounded map-frame 3D goals via FollowGoalSink, <= 2.5 Hz)
                      ▼
  System 0 · Pure-Rust 3D Nav & Safety (50+ Hz)
  └─ navd (TopoNav3D + SCAN) ──► /nav/cmd_vel ──► lingtu_driver ──► Quadruped Robot
```

## Overview

**TriLock** separates person following into three independent engineering gates and three runtime tiers so cloud latency never stalls safety and appearance uncertainty never hijacks navigation:

> **Identity != Position != Motion**  
> Cloud Timeout Never Stalls Safety · Native 3D Owns Final Stop

| Tier | Runtime | Cadence | Stages & Responsibilities | Boundaries |
| :--- | :--- | :--- | :--- | :--- |
| **System 2** | Remote OpenAI-compatible VLM | 0–1 Hz async | **VLM Adjudicator**: NL selection (`RunVlmSelect`), Yellow-zone Re-ID (`RunVlmVerify`), selection poster review (`RunCandidateReview`) | Optional; `2.0 s` RTT budget, `<= 1` auto request in flight globally, `>= 1.0 s` cooldown |
| **System 1** | Edge Rust (`lingtu_follow_rt` hosted in `lingtu_gateway`, `lingtu_follow_core`, `lingtu_vision_core` PyO3 bridge) | 15–30 Hz target *(live SHM/Zenoh intake configured via `LiveIntakeConfig`: `min_period_ms` default `33 ms` / `30 Hz`, `dino_refresh_s` default `0.25 s`, local TensorRT YOLO & DINO engines)* | **1. Perceive & Track** -> **2. Tri-Zone Gate & Memory** -> **3. Motion & Recovery** | `#![forbid(unsafe_code)]` in `lingtu_follow_core` & `lingtu_vision_core` (`lingtu_follow_rt` isolates `unsafe` to FFI/SHM), zero `pyo3` inside `lingtu_follow_rt` / `lingtu_gateway`, zero new Cargo deps |
| **System 0** | Pure-Rust (`navd` + `SCAN` + `lingtu_driver`) | 50+ Hz | **TopoNav3D + SCAN** -> **Driver Arbitration & E-STOP** -> **Quadruped Robot** | Owns 3D voxel collision, final stop, and executable velocity; no 2D costmap override |

---

## Stage 1 — Perceive & Track (`follow_rt::intake` · `projection.rs` · `byte_track.rs` · `candidates.rs`)

- **RGB-D + 3D Odom Synchronization, Mode Seeking & Purity**: Projects bboxes into `map` frame from synchronized RGB, depth, camera intrinsics, and full 3D odometry quaternion attitude (`pose_quat_to_mat4`, `<= 0.10 s` RGB/odom/depth skew, matching camera dimensions). `histogram_layers()` aligns the 3-bin foreground depth window to its local **Mean-Shift mode** (*Comaniciu & Meer, TPAMI 2002*) so stereo near-tail noise does not bias range closer. Missing map pose or stale depth clears `Detection3D.position = None` instead of leaking camera-frame XYZ onto navigation targets.
- **2D MOT + Camera Motion Compensation (`ByteTracker2D`)**:
  - **Attitude ray-shift prior**: `camera_ray_shift_prior` computes pixel displacement from `R_curr^T * R_prev * [0, 0, 1]` + `CameraShiftEstimator` MAD refinement.
  - **Primary association gate**: Minimal OC-SORT (*`noahcao/OC_SORT@8462e7e`*) with Hybrid-SORT `HMIoU = IoU * HIoU` (*AAAI 2024, `ymzis69/HybridSORT`*) and OCM / OCR / ORU recovery without a 7D Kalman filter.
  - **Gated IoU–ReID fusion**: BoT-SORT fusion (*2022*) blends normalized `DINO` ReID distance (`0.5 * d_cos` when `d_cos < 0.35` and `d_iou < 0.65`, relaxed vs upstream `0.50` for 10–15 Hz quadruped gaps), with multi-person DINO features pre-extracted before `ByteTracker2D` in `follow_rt` and MuJoCo controllers.
  - **Occlusion re-link & dynamic updates**: Appearance-gated `GIoU` (*CVPR 2019*) re-links missed targets beyond IoU overlap (`cos > 0.72 && giou >= -0.25 && hiou >= 0.50`); Deep OC-SORT dynamic appearance (*ICIP 2023*, `DA_ALPHA_BASE = 0.90` vs upstream `0.95`) and StrongSORT NSA velocity scaling (*TMM 2023*) weight appearance and velocity EMA by detection confidence.
- **Non-Veto Poster Annotation**: `candidates::candidate_geometry_with_dims()` emits `"planar_hint": bool | null` during interactive target selection (`skew <= 0.10 s`, `valid_samples >= 64`, `valid_fraction >= 0.80`, `plane_rms_m <= 0.015`, `p90 - p10 <= 0.08`, `|foreground_gap_m| <= 0.05`) without auto-rejecting candidates or poisoning runtime tracking.

---

## Stage 2 — Tri-Zone Gate & Dual-Memory Identity (`person_tracker/` · `engine/` · `follow_rt::runtime`)

For stabilized candidates (`det_*` synthetic IDs excluded; `co_visible_ids` captured on lock frame 0 and refreshed per frame), `PersonTracker` computes three DINOv2 (`384`-D) cosine scores:
- $A$: cosine to immutable lock vector `dino_reference`
- $T$: $\max(A, \max_{v \in \text{dino\_verified\_views}} \cos(f, v))$ (pending `MATCH` verdicts excluded until fresh-frame commit)
- $L$: $\max_{v \in \text{local\_views}} \cos(f, v)$

With $G = \text{dino\_min\_similarity}$ (`0.65`), $M = \max(\text{dino\_margin}, 0.03)$, and $Y = \min(G, 0.45)$:

| Zone | Condition | Behavior |
| :--- | :--- | :--- |
| **Pre-exclude** | Reviewed `non_person`, `co_visible_ids`, non-increasing `ts`, synthetic `det_*`, or coarse kinematic jump `> 2.0 m + 3.0 m/s * max(dt - 0.3 s, 0)` (tight `0.20 m + 3.0 m/s * dt` enforced downstream in continuity/reacquire) | Dropped prior to identity scoring |
| **Green** | Same ID continuity (`gap <= 1.0 s`, `T >= G`), or short-gap predicted continuation (`gap <= 0.5 s`, `T >= G`), or 3-frame local reacquire (`T >= G`, margin `>= M`) | Fast local lock; zero cloud call |
| **Yellow** | Not Green and (`T >= Y`, or back-view exception `0.35 <= T < Y && L >= 0.85` with continuity and `!crowd_overlap`) after 3 confirming frames | Async `RunVlmVerify` escalation (when VLM enabled) |
| **Red** | Below Yellow thresholds (including `0.20` single stranger) | **Zero** VLM calls, **zero** crop copies, **zero** search pause |

### Dual-Memory Anchor Isolation

| Slot | Capacity | Writer Gate | Recall Privilege |
| :--- | :--- | :--- | :--- |
| `dino_reference` | 1 (`384`-D) | Initial lock only (immutable) | **Green** ($A$) |
| `dino_verified_views` | `<= 8` (+ `<= 2` crops) | Fresh observation within `0.5 s` of VLM `MATCH`, continuous kinematics, and `cos(f_new, f_sent) >= G` | **Green** & **Yellow** ($T$) |
| `local_views` | `<= 4` (`384`-D) | Stable ID `>= 3` hits, Green active, `A >= max(G, 0.65)`, `conf >= 0.75`, `!crowd_overlap` (`IoU <= 0.15`), novelty `< 0.95` | **Yellow back-view exception only** ($L$) |

### Stale-Proof Async VLM Flight
- `VerifyFlight` binds `(request_id, generation, candidate_id, source_ts, deadline_mono)`, paired with a global `Semaphore(1)` slot, `AbortHandle` preemption, `>= 1.0 s` cooldown, `<= 0.25 s` launch-time evidence age (`pending_identity_meta().created_mono`), and `2.0 s` `tokio::time::timeout`.
- `VerifyOutcome::Timeout` / `Unavailable` immediately release the flight without inserting `OTHER` rejection backoff (`FollowEngine::expire_verification()` runs before early returns in both `on_observation` and `tick_watchdog`).

---

## Stage 3 — Motion & Recovery Policy (`motion.rs` · `engine/`)

| Component | Key Bounds & Behavior | Reference / Diff |
| :--- | :--- | :--- |
| **BreadcrumbTrail** | Up to `32` points / `8.0 s`, `>= 0.20 m` spacing, `> 0.5 s` gap clear, monotonic `0.25 m` reach cursor, cross-floor Z `[-0.8, 2.2] m`, `<= 1.2 m` anchor jump | `next_goal()` uses corner-preserving chord lookahead (`MAX_CHORD_DEV_M = 0.15 m`) so straight legs do not stall against the `0.25 m` publish deadband while sharp L-corners pass through the vertex |
| **StandoffHysteresis** | Enters `Hold` at `r <= follow_distance` (`1.5 m`, cancels distant sub-goals with `visual_servo_standoff_hold`), resumes `Advance` at `r >= follow_distance + 0.25 m` | Upstream `open-navigation/opennav_docking@9d7819a`; local diff emits `<= 2.5 Hz` bounded `map`-frame goals (`0.25 m` / `10 deg` deadbands) to `navd`/`SCAN` instead of direct `50 Hz` Twist commands |
| **3D Adaptive Filter** | One Euro (`1€`) filter (`min_cutoff = 0.65 Hz`, `beta = 1.8`, `d_cutoff = 1.0 Hz` on `filtered_speed_mps`, confidence-scaled, clamped `[0.12, 0.46]`) + Deep OC-SORT dynamic appearance (`conf >= 0.55`) | Casiez et al., ACM CHI 2012; suppresses stationary jitter while reducing low-FPS walking lag and single-frame speed spikes |
| **Freshness & Search** | Cancels active goal on `>= 0.5 s` 3D position loss (`visual_servo_position_stale`); runs one bounded `8.0 s` search episode (`<= 1` VLM pause `<= 2.0 s`) | Cloud timeout never extends search or stalls safety stop |

---

## Verification & Claim Boundaries

```bash
# Pure-Rust crates & closed-loop 16-scenario evaluation (Linux/macOS/Windows)
cargo test -p lingtu_follow_core --release --offline
cargo run --release --offline -p lingtu_follow_core --example follow_eval
cargo test -p lingtu_follow_rt --offline
cargo test -p lingtu_gateway --offline
cargo test -p lingtu_vision_core --release --no-default-features --offline

# Verify zero PyO3 linkage in runtime & gateway binaries
cargo tree -p lingtu_gateway -p lingtu_follow_rt --offline

# Build lingtu_vision_core PyO3 extension (Linux)
bash scripts/build/build_python_kernels.sh

# Python parity, ONNX pipeline & MuJoCo closed-loop RGB-D follow acceptance
python -m pytest tests/perception/test_trilock_py_engine.py tests/perception/test_rust_follow_core_parity.py -q
python -m sim.scripts.mujoco.rgbd_follow_acceptance --smoke --engine trilock --out-dir build/trilock-mujoco-smoke
python -m sim.scripts.mujoco.rgbd_follow_acceptance --lost-search-probe --engine trilock --out-dir build/trilock-mujoco-lost
```

On Windows PowerShell, build the PyO3 extension with:

```powershell
.\scripts\build\build_vision_core_windows.ps1
# Or manually:
$env:PYO3_PYTHON = (Resolve-Path ".venv\Scripts\python.exe").Path
cargo build -p lingtu_vision_core --release --offline --target-dir build/cargo-target
Copy-Item -Force build\cargo-target\release\lingtu_vision_core.dll build\kernels\lingtu_vision_core.pyd
```

**Claim boundary (`docs/testing.md`):** `cargo test`, `follow_eval`, and `pytest` prove local Rust/Python logic contracts and ONNX tensor wiring; `rgbd_follow_acceptance.py` with truth odometry proves MuJoCo RGB-D + native `navd`/`SCAN` + Thunder V4 physical locomotion as a component test, and does **not** constitute LTLIO SLAM or Jetson Orin NX / Unitree Go2 field-motion qualification.
