# Legged-Manipulator Whole-Body Control (WBC) Survey (2024–2026)

> Reference survey compiled by 5 parallel literature agents covering 2024–2026 whole-body RL, compliant admittance/force-velocity control, online articulation/hinge estimation, RGB-D visual handle perception, and self-closing spring door traversal for LingTu's ThunderV4 + 6-DoF arm stack (`office_floor_3000m2`, MuJoCo 4.1.0).

## 1. Whole-Body RL & Hybrid Door Opening

| Work / Repo | Venue / Year | Control Architecture | Key Mechanism / Reported Metrics |
| --- | --- | --- | --- |
| **ETH Door Opening** (Zhang et al., `arXiv:2409.04882`) | CoRL 2024 | End-to-end teacher-student whole-body RL | Online privilege distillation over push/pull, hinge friction, pretensioned latch spring, and door closer; **95.0%** real ANYmal+arm success |
| **DoorMan** (`arXiv:2512.01061`, `NVlabs/GR00T-VisualSim2Real`) | arXiv 2025 / CVPR 2026 | PPO teacher -> DAgger RGB student -> GRPO fine-tuning | Staged-reset exploration over articulated doors; **80.8–85.8%** sim sub-task success, real G1 **31.7% faster** than teleop |
| **UniFP** (`arXiv:2505.20829`, `unified-force/UniFP`) | CoRL 2025 Best Paper | Unified position + sensorless force whole-body RL | Body-bracing on heavy doors and latch compliance; avg **69.0% vs 29.5%** (+39.5 pp) on B2+Z1 & G1 |
| **FACET** (`arXiv:2505.06883`, `btx0424/active-adaptation`) | CoRL 2025 | Virtual mass-spring-damper impedance reference tracking | Variable task-space stiffness/compliance; cuts collision impact up to **80%**, absorbs 200 N·s impulses |
| **VBC** (`arXiv:2403.16967`, `Ericonaldo/visual_wholebody`) | CoRL 2024 Oral | Hierarchical multi-view visual policy + whole-body RL tracker | Decouples high-level semantic targets from 18-DoF loco-manipulation tracking on B1+Z1 |
| **UMI-on-Legs** (`arXiv:2407.10353`, `real-stanford/umi-on-legs`) | CoRL 2024 / PMLR 270 | Manipulation-centric task-frame 6D EE WBC | Asynchronous 1–5 Hz policy -> 50 Hz RL tracker decoupling base motion (>70% core success) |
| **MLM** (`arXiv:2508.10538`) | arXiv 2025 / IEEE RA-L 2026 | Curriculum trajectory library + TVP history network | Multi-task Go2+Airbot WBC mitigating partial observability across reaching/pushing/doors |
| **QLIMB** (`arXiv:2612.04860`) | arXiv / IEEE RA-L 2026 | Single-stage WBC with latent belief mixing | **>83.2%** rough-terrain stair survival under random arm motion vs 0% baselines |
| **RoboDuet** (`arXiv:2403.17367`, `locomanip-duet/RoboDuet`) | arXiv 2024 / IEEE RA-L 2025 | Cooperative dual RL policies (base + arm) | 6D pose tracking on Go1/Go2+ARX for doors up to 100 cm handle height |
| **LocoMan** (`arXiv:2403.18197`, `RoboUeh/LocoMan`) | IROS 2024 | Calf-mounted lightweight 3-DoF loco-manipulators | Tight-space door opening and 6D dexterity on Go1 |
| **Unitree B1+Z1 Deployment** (`arXiv:2512.18938`, `RPL-CS-UCL`) | arXiv 2025 | Isaac Gym -> MuJoCo -> real HAL pipeline | Exposes sim-to-sim contact discrepancies before hardware deployment |
| **StageACT** (`arXiv:2509.13200`) | arXiv 2025 | Stage-conditioned imitation + WBC | Handles non-quasi-static spring-loaded latch rebound on Unitree G1 |

## 2. Admittance, Orthogonal Force-Velocity & Self-Closing Door Traversal

| Work / Repo | Venue / Year | Key Mechanism |
| --- | --- | --- |
| **MERL Safe Hybrid WBC** (`arXiv:2603.02443`) | IEEE ICRA 2026 | 50 Hz RL base + 6-DoF wrist F/T admittance (`fc` EMA LPF) + Reference Governor enforcing workspace/force bounds on Go2+arm |
| **OCS2 Actuation-Saturated Compliance** (`doi:10.1109/IROS58592.2024.10802754`, `skywoodsz/qm_control`, `danisotelo/qm_door`) | IEEE/RSJ IROS 2024 | NMPC + HQP WBC with internal saturation feedback preventing instability at torque/friction limits |
| **Whole-Body ID-MPC** (`arXiv:2511.19709`) | IEEE RA-L 2025/2026 | Full-order 80 Hz Pinocchio/Fatrop inverse-dynamics MPC producing natural lean & GRF redistribution under heavy pulls |
| **ZiMPedance** (`arXiv:2606.18883`) | IEEE RA-L 2026 | Impedance-aware ZMP MPC accounting for base-arm inertial coupling and pitch/roll moments |
| **Karayiannidis Adaptive Door Opening** (`doi:10.1109/TRO.2015.2506154`) | IEEE T-RO 2016 | Foundational orthogonal tangential-velocity + radial zero-force regulation with projected online hinge-direction adaptation |
| **Hierarchical Admittance-Impedance** (`arXiv:2611.24771`) | ISRR 2026 | Outer 6D admittance reference generator + inner torque-level Cartesian impedance + workspace-centering base assistance |
| **Spring-Loaded Legged Door Opening** (`Li et al.`, WhiteRose eprint 191848) | IEEE ICRA 2022 | Whole-body inverse dynamics + manifold tracking to open and hold spring-loaded doors under unknown closer torque |

## 3. Online Articulation Estimation & Visual Handle Perception

| Work | Venue / Year | Key Mechanism |
| --- | --- | --- |
| **DoorBot** (`arXiv:2504.09358`) | ICRA 2025 | RGB-D RANSAC door plane + handle mask + haptic push-vs-pull probing (**90%** on 20 unseen doors) |
| **ArticuBot** (`arXiv:2503.03045`) | RSS 2025 | Hierarchical 3D point-cloud policy trained on 42.3k demos across 322 articulated objects |
| **Online Estimation & Manipulation of Articulated Objects** (`arXiv:2601.01438`) | Autonomous Robots 2026 | Factor-graph fusion of visual affordances + wrist F/T + Screw Theory |
| **Force/Torque Kinematic Adaptation** (`arXiv:2608.21592`) | arXiv 2026 | Lyapunov-stable online constraint identification from wrist F/T residuals |
| **ArtiPoint / Arti4D** (`arXiv:2509.01708`) | CoRL 2025 | RGB-D tracking + factor-graph revolute/prismatic axis estimation in the wild |
| **ScrewSplat** (`arXiv:2508.02146`) | CoRL 2025 | End-to-end 3D Gaussian Splatting + kinematic screw axis optimization |
| **SVM Eye-in-Hand Servoing** (`arXiv:2502.13964`) | arXiv 2025 | Training-free wrist RGB-D visual servoing for sub-cm alignment on small handles |
| **IHMC Door Behavior Architecture** (`arXiv:2411.03532`) | arXiv 2024 | RGB-D RANSAC door-panel plane + handle protrusion clustering + reactive behavior trees |
| **Video2DoorTraversal** (`arXiv:2608.20251`) | arXiv 2026 | RGB-D 6D handle pose tracking coupled with simulated articulated DoorTwin models |
| **Quadruped ISS Visual Servoing** (`doi:10.1109/OJIES.2026.3675412`) | IEEE OJIES 2026 | Go2 task-space visual servoing robust to periodic gait heave/sway |

## 4. V1 → V2 Mapping in LingTu Route B (`whole_body_arm_wbc.py` + `visual_door_handle.py`)

| V1 Limitation | Frontier Paper Mechanism | V2 Implementation |
| --- | --- | --- |
| GT `door_meta` (`handle_xy/z`, `hinge_xy`, `swing_mode`) | DoorBot + IHMC Door Behavior | `detect_door_handle_rgbd()` (RANSAC door plane + protrusion + brass contrast, zero GT) |
| Improper `r_grasp` (`det=-1`), skew-only rot error, fixed `Q_MANIP` nullspace spike | Kinematics audit + FACET compliance | Right-handed `SO(3)` grasp (`det=+1`), exact `SO(3)` log-map, low-roll compliance, free `q1`/`q5` dynamic nullspace |
| Open-loop circular arc using GT `hinge_xy`/`handle_r` | Karayiannidis T-RO + MERL ICRA 2026 + inscribed-angle theorem | Hinge-free `t_hat = 2(t0·c)c - t0` + 200 Hz 12 Hz LPF world wrench + radial zero-force admittance + adaptive heavy-door feedforward |
| Single-direction known `swing_mode` | DoorBot + ETH CoRL 2024 | `PROBE_SWING` compliant push→pull double-probe auto-discovery; mutual stall confirms deadbolt `<1.4 s` |
| Blind release & west-hinge waypoints | Li et al. ICRA 2022 + ETH CoRL 2024 | `HOLD_CHECK` restoring-force probe → `HOLD_OPEN_TRAVERSE` arm prop for self-closing spring doors; hinge-side-agnostic `u_open` traversal lanes |
