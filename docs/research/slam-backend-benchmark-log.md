# SLAM Backend Benchmark & Upgrade Log (`docs/research/`)

**Status:** Active experimental ledger (not field-qualification proof; see [`docs/testing.md`](../testing.md#evidence-levels))  
**Branch:** `feat/slam-backend-hardening` (rebased on `main` `8cae3be4`)  
**Engine Constraint:** Pure safe Rust (`#![forbid(unsafe_code)]`, zero external solver crates in `lingtu_map_opt_core`)

---

## 1. Evidence & Claim Boundaries

| Evidence Level | Meaning | What it proves / does NOT prove |
| :--- | :--- | :--- |
| **L1** | Rust & Web unit/contract tests (`cargo test`, `node --test`, `tsc -b`) | Math correctness, Jacobians, wire codecs, safety gates. Does **not** prove real-sensor accuracy. |
| **L2** | Offline replays on public datasets (`ISPRS Mid-360`, `Hilti 2022`) | Real-sensor outdoor/canopy/indoor accuracy vs published SOTA. Does **not** prove Orin NX ARM64 real-time throughput or field-robot motion safety. |
| **L3** | Desktop release microbenchmarks (`--release`) | Algorithmic scaling and memory footprint. Requires separate Orin NX ARM64 profiling before field claims. |

---

## 2. Public Benchmark Ledger

### 2.1 ISPRS Mid-360 Seamless Outdoor ↔ Indoor (`stadtgarten_seq2` & `construction_seq2`)

Exact replay command:
```powershell
replay_rtk_slam.exe <data_dir>/<seq> <data_dir>/eval_ref/data/<seq>/rtk.txt <out_dir> --ba
```
Official ISPRS evaluator (`eval_ref/eval/{coords,readers,metrics,transform_imu_to_base}.py`):

| Sequence | System / Wave | Commit | Mode | 3D RMSE | 2D RMSE | U RMSE | SE3 RMSE | HBA | Notes |
| :--- | :--- | :--- | :--- | ---: | ---: | ---: | ---: | :---: | :--- |
| **`stadtgarten_seq2`** (450 m, 19 CPs: park → canopy → indoor basement) | `OKVIS-LVIG` (published SOTA) | — | Offline | `0.092 m` | — | — | `0.088 m` | — | Reference SOTA |
| | `FAST-LIO-SAM` (published) | — | Offline | `0.099 m` | — | — | `0.087 m` | — | Reference SOTA |
| | LingTu Wave 1–3 baseline | `a69d4542` | Online PGO | `0.214 m` | — | — | `0.159 m` | — | Causal 10 Hz mapping PGO (`raw_map/poses.txt`) |
| | LingTu Wave 1–3 baseline | `a69d4542` | Offline PGO+HBA | `0.136 m` | — | `0.092 m` | `0.088 m` | Yes | Canopy `TS009/TS010` false-fix leaked into tail |
| | **LingTu Wave 3.5 (Canopy Burst + Grav + HBA Gate)** | **`f0350827`** | **Offline PGO+HBA** | **`0.0825 m`** | **`0.044 m`** | **`0.073 m`** | **`0.0564 m`** | **Yes** | **Beats both SOTA on 3D & SE3**; 17/19 CPs `< 10 cm` |
| | **LingTu Wave 4 (BTC + Clamped WinBA + Online XY Guard)** | **`27d0c8b9`** | **Online PGO+BA** | **`0.1979 m`** | `0.1179 m` | `0.1589 m` | **`0.1509 m`** | **Local** | New online record vs Wave 3 (`0.214 m`); fresh offline `0.1068–0.1102 m` (18 loops) |
| | **LingTu Wave 5 (SO(3) IMU Preint FGO + Online 6-DoF Gravity PGO)** | **Wave 5** | **Online PGO+BA+FGO** | **`0.1186 m`** | **`0.1022 m`** | **`0.0601 m`** | **`0.0901 m`** | **Local** | **-40.1% online 3D / -62.2% online U vs Wave 4** (`-44.5%` vs Wave 3); cantilever-guarded 6-DoF leveling |
| | **LingTu Wave 5 (Fresh End-to-End Replay)** | **Wave 5** | **Offline PGO+HBA** | **`0.0849 m`** | **`0.0492 m`** | **`0.0692 m`** | **`0.0610 m`** | **Yes** | **New vertical U record (`6.92 cm`)**; 16 loops (`13.6 s`), beats both published SOTA on 3D & SE3 |
| **`construction_seq2`** (16 CPs: entrance RTK → 60 m GPS-denied hall → return) | `OKVIS-LVIG` (published SOTA) | — | Offline | `0.170 m` | — | — | `0.081 m` | — | Reference SOTA |
| | `FAST-LIO-SAM` (published) | — | Offline | `0.374 m` | — | — | `0.089 m` | — | Reference SOTA |
| | LingTu legacy baseline | pre-Wave 1 | Offline | `0.177 m` | — | — | — | — | Prior reference |
| | LingTu Wave 1–3 baseline | `a69d4542` | Online PGO | `0.181 m` | — | — | `0.058 m` | — | Causal 10 Hz mapping PGO |
| | LingTu Wave 1–3 baseline | `a69d4542` | Offline PGO+HBA | `0.205 m` | `0.173 m` | `0.150 m` | `0.062 m` | Yes | Free HBA swung cantilevered hall `0.254°` yaw |
| | **LingTu Wave 3.5 (Canopy Burst + Grav + HBA Gate)** | **`f0350827`** | **Offline PGO+HBA** | **`0.1345 m`** | **`0.072 m`** | **`0.114 m`** | **`0.0507 m`** | **Gated** | **Beats both SOTA on 3D (-21%) & SE3 (-37%)** |
| | **LingTu Wave 4 (BTC + Clamped WinBA + Online XY Guard)** | **`27d0c8b9`** | **Online / Offline** | **`0.1770 m` / `0.1499 m`** | `0.1321 m` / `0.0809 m` | `0.1178 m` / `0.1263 m` | **`0.0553 m` / `0.0536 m`** | **Local / Gated** | New online record (was `0.181 m / 0.058 m`); 19 offline loops |
| | **LingTu Wave 5 (SO(3) IMU Preint FGO + Cantilever-Guarded 6-DoF)** | **Wave 5** | **Online / Offline** | **`0.1770 m` / `0.1499 m`** | `0.1321 m` / `0.0809 m` | `0.1178 m` / `0.1263 m` | **`0.0553 m` / `0.0536 m`** | **Local / Gated** | Cantilever guard (`diag>=40m, out<=0.35*diag`) blocks 25 m doorway tilt into 60 m hall; 0 regression, beats both SOTA |

### 2.2 Hilti 2022 `exp14_basement_2` (Pure Indoor GPS-Denied, Multi-Room / Stairs)

| Wave / Config | Commit | Trajectory | ATE RMSE | Median | P95 | Hilti Score | Notes |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | :--- |
| Historical `out_exp14_adapt` (`max_layer=4`, `scale_aware=true`) | legacy | `traj_offline_ba_imu.txt` | `3.84 cm` | — | — | — | Frontend profile difference |
| LingTu Wave 1–2 (`slam.yaml` default) | `52087ec3` | `traj_offline_ba_imu.txt` | `4.84 cm` | `3.12 cm` | `8.94 cm` | `39.5 / 100` | Baseline before Wave 4 online BA / BTC |
| LingTu Wave 4 (`bin_exp14_adapt`, 0 loops, `slam.yaml` default) | `27d0c8b9` | `traj_online_map_imu.txt` | `4.84 cm` | `3.12 cm` | `8.94 cm` | `39.5 / 100` | 94 kfs, 0 loops (offline BA skipped by `replay_benchmark` when `loop=0`) |
| LingTu Wave 5 (`bin_exp14_adapt`, 0 loops + live `OnlineImuFgo`) | Wave 5 | `traj_online_map_imu.txt` | `4.84 cm` | `3.12 cm` | `8.94 cm` | `39.5 / 100` | 740/740 (100%) scans in `15.7 s`, 94 kfs, 0 regression under live 15-DoF FGO |

### 2.3 Systems Performance & Memory (L3 Desktop Release)

| Metric | Wave 1–3 (`f0350827`) | Target / Budget | Source |
| :--- | ---: | ---: | :--- |
| 2,000-node 30-loop sparse CSR Cholesky PGO | **`21.9 ms`** (`0.1 mm` gap) | `< 50 ms` | `pgo.rs` |
| Pure-Rust VGICP 6-DoF registration | **`3.88 ms`** (`1.98 mm / 0.067°`) | `< 10 ms` | `vgicp.rs` |
| Online keyframe point storage (`QuantizedBodyPoint` 6 B `i16`) | **`19.79 MB`** / 647 kfs (`31.33 KB/kf`, **-62.5%**) | `< 50 KB/kf` | `online_backend.rs` |
| Web Three.js GPU keyframe deformation (`KFC1` + `PGT1`) | **`3.41 ms`** / 500 kfs (**0 VBO reallocs**) | `< 8 ms` | `KeyframeMapLayer.ts` |
| Offline `optimize_map` (PGO + streaming 2-level BALM2 HBA) | **`14–17 s`** (647–844 kfs) | `< 30 s` | `pipeline.rs` |
| Unit / contract tests (Wave 5) | `map_opt_core` **78/78**, `slam_rt` **117/117**, `slamd` check GREEN | 100% green | `cargo test`, `cargo check` |

---

## 3. Two-Wave Next-Gen Upgrade Plan (Seamless Indoor + Outdoor)

### Wave 4 — Route 1: Voxel-SLAM Architecture (Online BA + BTC/STD + Online Multipath)

Primary papers:
- **Voxel-SLAM**: Z. Liu et al., *"Voxel-SLAM: A Complete, Accurate, and Versatile LiDAR-Inertial SLAM System"*, HKU MARS Lab (arXiv:2410.08935, 2024/2025)
- **BALM2**: Z. Liu & F. Zhang, *"Efficient and Consistent Bundle Adjustment on Lidar Point Clouds"*, IEEE RA-L 2023
- **BTC / STD**: C. Yuan et al., *"BTC: Binary and Triangle Combined Descriptor for 3D Place Recognition"*, IEEE T-RO 2024 / *"STD"*, ICRA 2023
- **DLIG-SLAM**: Decoupled Local/Global GNSS-LiDAR-Inertial transition framework (2025/2026)

| Sub-Wave | Module(s) | Core Algorithm | Acceptance Criteria |
| :--- | :--- | :--- | :--- |
| **4A. Pure-Rust BTC/STD 3D Triangle Place Recognition** | `map_opt_core/src/btc.rs` + `online_backend.rs` + `assembly.rs` | Extract local planar voxels → salient plane-edge/corner keypoints with binary occupancy signatures → hash 3D rotation/translation-invariant triangles `(side1, side2, side3)` → geometric RANSAC/Kabsch 6-DoF seed + plane-overlap verification, fused alongside `ScanContext` | 180° reverse traversal & multi-floor stairwell recall `> 90%` in L1 tests; zero false positives on repetitive corridors; feeds 6-DoF seeds into both online & offline loop closure |
| **4B. Online Sliding-Window BALM2 Local Voxel BA** | `map_opt_core/src/lidar_ba.rs` + `online_backend.rs` + `online_loop.rs` | Incremental sliding window (`12–16` recent keyframes) optimizing local poses against shared planar voxels (walls/floors/ceilings) with stiff odometry + gravity priors and safety rollback; runs asynchronously in the online loop worker | Real-time budget `< 40 ms/window` (L3); reduces GPS-denied indoor corridor Z/plane drift on `Hilti exp14` and `construction_seq2` without destabilizing outdoor loops |
| **4C. Online Decoupled Multipath Defense** | `map_opt_core/src/online_backend.rs` + `gnss_adaptive.rs` | Run lightweight online consistency screening (`gnss_adaptive` sliding-window + short-burst jitter check) on accumulated online GNSS priors before 4-DoF online PGO, keeping local odometry clean during canopy/doorway false-fix bursts without starving post-outage relocks | `stadtgarten_seq2` online PGO drops from `0.214 m` toward `< 0.13 m`; `construction_seq2` online PGO stays `<= 0.18 m` (zero regression on doorway relock) |

### Wave 5 — Route 2: Tight-Coupled SO(3) IMU Preintegration + Online Fixed-Lag FGO

Primary papers:
- **On-Manifold Preintegration**: C. Forster et al., *"On-Manifold Preintegration for Real-Time Visual-Inertial Odometry"*, IEEE T-RO 2017
- **iSAM2**: M. Kaess et al., *"iSAM2: Incremental Smoothing and Mapping Using the Bayes Tree"*, IJRR 2012
- **LIO-SAM / Leg-Aided FGO**: T. Shan et al. (IROS 2020) & GNSS-denied quadruped leg-odometry factor graphs (2026)

| Sub-Wave | Module(s) | Core Algorithm | Acceptance Criteria |
| :--- | :--- | :--- | :--- |
| **5A. Pure-Rust SO(3) Manifold IMU Preintegration** | `map_opt_core/src/imu_preint.rs` | Midpoint RK2 integration of `(ΔR, Δv, Δp)` with `9×9` noise covariance propagation, `15×15` analytical bias Jacobians (`∂ΔR/∂b_g, ∂Δv/∂b_g, ∂Δv/∂b_a, ∂Δp/∂b_g, ∂Δp/∂b_a`), first-order bias update without re-integration, and exact residual + Jacobians wrt `(R_i, p_i, v_i, b_i, R_j, p_j, v_j, b_j)` | Analytical Jacobians match central finite differences to `< 1e-6` across 3D rotations & accelerations; zero `unsafe`, zero new crates |
| **5B. Online Tight-Coupled Fixed-Lag Factor Graph** | `map_opt_core/src/fgo_smoother.rs` + `slam_rt/src/ltlio_backend.rs` | Sliding-window `15-DoF/node` `(R, p, v, b_g, b_a)` LM/Cholesky smoother fusing IMU preintegration + bias random-walk + LiDAR planar/odometry + screened RTK/loop factors; online bias feedback into frontend LTLIO for GPS-denied indoor persistence | Recovers injected `0.5°` startup tilt & `0.05 m/s²` accel bias in L1 tests; improves `construction_seq2` & `stadtgarten_seq2` indoor Z drift and `Hilti exp14` ATE without degrading real-time rate |

---

## 4. Commit History (Key Milestones)

- `52087ec3` (`main`): Wave 1–2 — sparse CSR Cholesky PGO, pure-Rust VGICP, ScanContext + PCM, HBA safety gate, dynamic filter.
- `3fd4cef8`: Wave 3 (P2-11) — 6-byte `i16` `QuantizedBodyPoint`, streaming window HBA, multi-hour dyadic GNSS thinning.
- `a69d4542`: Wave 3 (P2-10) — `KFC1` + `PGT1` Zenoh/WS live keyframe mesh + pose-table GPU deformation in Web 3D console.
- `f0350827`: Wave 3.5 — isolated canopy burst detection, intensive 6-DoF gravity stiffness, `poses.raw.txt`-grounded adaptation, HBA yaw/ENU gate (`stadtgarten_seq2 0.0825 m`, `construction_seq2 0.1345 m`).
- `ea88a831`: Added Git-tracked SLAM benchmark ledger (`docs/research/slam-backend-benchmark-log.md`).
- `27d0c8b9`: Wave 4 (Route 1 Voxel-SLAM) — pure-Rust `BTC/STD` 3D triangle loop descriptor (`btc.rs`), two-end clamped sliding-window `BALM2` (`lidar_ba.rs`), decoupled online GNSS multipath screening (`online_backend.rs`).
- Wave 5 (Route 2 Tight-Coupled FGO) — pure-Rust `SO(3)` manifold IMU preintegration (`imu_preint.rs`), `15-DoF/node` skyline-Cholesky fixed-lag factor graph smoother with Schur-complement marginalization (`fgo_smoother.rs`), live `OnlineImuFgo` coordinator (`online_fgo.rs`), and cantilever-guarded causal online 6-DoF gravity-calibrated PGO (`online_backend.rs`, cutting `stadtgarten_seq2` online 3D RMSE `-40.1%` to `0.1186 m`, online U `-62.2%` to `0.0601 m`, and fresh offline U to `0.0692 m` / 3D `0.0849 m`).
