# ICEBERG — GPS-Denied UAV Navigation

This repository holds two distinct, currently unconnected pieces of a GPS-denied quadrotor navigation project:

1. **`gps_denied_navigation/` (ROS 2 Jazzy + PX4 SITL scaffold):** A standalone ROS 2 `ament_python` package implementing a 2D occupancy-grid A* planner (`astar_grid` and `AStarPlannerNode`), launch file, and unit tests, aimed at PX4 SITL / Gazebo Harmonic (`gz_x500`) integration over Micro XRCE-DDS.
2. **3D corridor simulation, neural policy, and ONNX stack (`core/`, `controllers/`, `models/`, `hardware/`, `localization/`, `sim/`, `viewer/`, `scripts/`, `tests/`):** Integrated from [`ghqadir7827-droid/bput_uav_iceberg`](https://github.com/ghqadir7827-droid/bput_uav_iceberg). It includes a PyBullet 3D obstacle corridor, a 65 cm quadrotor model, Behavior Cloning (`NavigationPolicyMLP`) and PPO policies, an APF expert, stateless clearance guidance (`v1`–`v5`), a deterministic `SafetySupervisor`, a Three.js 3D viewer, an ONNX Runtime runner (`OnboardONNXPolicyRunner`), and a read-only flight-controller adapter stub (`RadioLinkCrossFlightAdapter`).

**Project status:** All reported benchmarks come from PyBullet simulation or workstation parity checks. There has been no physical flight test on a 65 cm quadrotor, no live run on a Raspberry Pi 5, and no closed-loop flight in PX4 SITL. `RadioLinkCrossFlightAdapter` is a stub locked behind `read_only=True`, and `/fmu/*` DDS topic visibility between PX4 SITL and ROS 2 Jazzy is still unresolved.

---

## How the Two Tracks Relate (and Provenance)

The repository started as the `gps_denied_navigation/` ROS 2 Jazzy A* package and [`docs/DEVELOPMENT_PLAN.md`](docs/DEVELOPMENT_PLAN.md). The 3D corridor simulation and ONNX edge stack from [`ghqadir7827-droid/bput_uav_iceberg`](https://github.com/ghqadir7827-droid/bput_uav_iceberg) was later merged into the same repo alongside historical campaign data (`data/`), archived reports (`reports/`, `experiments/`, [`NN_PROBLEM_INVENTORY_AND_ROOT_CAUSE_REPORT.md`](NN_PROBLEM_INVENTORY_AND_ROOT_CAUSE_REPORT.md)), and scratch diagnostics (`scratch/`).

Right now, the two tracks do **not** share runtime code or message types:

- The **3D corridor stack** runs in Python/PyBullet (or standalone ONNX Runtime + NumPy), consuming a 23-float (or 27-float for 16 rays) `DeployableObservation` and outputting Body FLU `VelocityAction` setpoints `[vx, vy, vz, yaw_rate]`.
- **`gps_denied_navigation/`** is a ROS 2 Jazzy node consuming `nav_msgs/OccupancyGrid` (`/map`) and `geometry_msgs/PoseStamped` (`/start_pose`, `/goal_pose`) to publish a 2D cell-center `nav_msgs/Path` (`/planned_path`).

They are kept in one repository because they target complementary parts of the same problem: global 2D grid routing in ROS 2/PX4 vs. local 3D obstacle avoidance and safety filtering. Bridging them—or keeping one as the primary flight path—is future work once the PX4–ROS 2 data path is working.

---

## Architecture Overview

### 1. 3D Corridor Control Loop (PyBullet / ONNX Stack)

```text
Rangefinders (12 or 16 rays) + IMU + Localization
                      |
                      v
  DeployableObservation (core/contracts.py)
  - 12 or 16 normalized rays (d / 4.0 m)
  - Body FLU relative goal unit vector (3)
  - Body FLU velocity [vx, vy, vz] (3)
  - Attitude trig [sin(r), cos(r), sin(p), cos(p)] (4)
  - Body yaw rate (1)
                      |
                      v
  NavigationPolicyMLP (models/policy_net.py, 28,740 params)
  - PyTorch (.pt) or ONNX Runtime (policy_bc_v3.onnx)
                      |  raw VelocityAction
                      v
  StatelessClearanceGuidanceArbitrator (core/guidance.py)
  - 5-ray forward check + persistent tie-breaking (v3)
                      |  guided VelocityAction
                      v
  SafetySupervisor (controllers/safety_supervisor.py)
  - Corridor wall/floor/ceiling repulsion, obstacle braking,
    and localization staleness/loss failsafes
                      |  safe VelocityAction
                      v
  IFlightControllerAdapter (hardware/fc_adapter.py)
  - MockFlightControllerAdapter (tests)
  - RadioLinkCrossFlightAdapter (stub, read_only=True interlock)
```

### 2. ROS 2 2D Grid Planner (`gps_denied_navigation/`)

```text
OccupancyGrid (/map) + PoseStamped (/start_pose, /goal_pose)
                      |
                      v
         AStarPlannerNode (ROS 2 Jazzy)
   8-connected A* with diagonal corner-cutting guard
                      |
                      v
          nav_msgs/Path (/planned_path)
                      |
                      v
   Path Follower + PX4 Offboard / uXRCE-DDS (planned, not implemented)
```

---

## Subsystems & Key Implementation Details

- **Observation & action contracts (`core/contracts.py`):** Separates privileged simulation state (`PrivilegedState`) from deployable onboard features (`DeployableObservation`). `ActionLimits` bounds commands to `vx` in `[-0.20, 0.60]` m/s, `vy` in `[-0.40, 0.40]` m/s, `vz` in `[-0.30, 0.30]` m/s, and `yaw_rate` in `[-0.50, 0.50]` rad/s. (`NavigationPolicyMLP` outputs a wider raw `tanh` range `vx` in `[-0.2, 0.8]`, `vy` in `[-0.6, 0.6]`, `vz` in `[-0.4, 0.4]`, `yaw_rate` in `[-0.6, 0.6]`, which is then clipped downstream.)
- **65 cm vehicle model & feasibility (`core/physical_dimensions.py`):** Models a 0.65 m tip-to-tip quadrotor (`collision_radius_m = 0.325`, `motor_diagonal_m = 0.46`, `body_height_m = 0.22`, `mass_kg = 1.80`). `RouteFeasibilityChecker` classifies whether obstacle gaps can physically fit the airframe, and `ScaledEnvironmentFactory` builds four corridor tiers (`LEVEL_1_BASIC` at 4.50 m width down to `LEVEL_4_FEASIBILITY_BOUNDARY` at 2.80 m width).
- **Controllers & policies (`controllers/`, `models/`):** `ControllerRegistry` (`controllers/registry.py`) registers classical baselines (`nominal_baseline`, `reactive_baseline`, `random_baseline`, `hover_hold`), `imitation_bc_policy`, `ppo_fine_tuned` (if checkpoint exists), `onnx_ppo_edge` (`ONNXEdgePolicyController`, defaulting to `models/checkpoints/policy_ppo.onnx`), and `scaled_guided_bc_v1`–`v5`. Note that `scaled_guided_bc_v3` uses the frozen `models/checkpoints/bc_policy_scaled_v2.pt` weights paired with `GuidanceConfig.for_65cm_uav_v3` (there is no separate `bc_policy_scaled_v3.pt` checkpoint).
- **Safety supervisor (`controllers/safety_supervisor.py`):** Enforces boundary buffers, obstacle caution throttling/braking, emergency reverse, and localization loss failsafes independently of the learned policy.
- **Edge ONNX runner & FC stub (`hardware/`):**
  - `OnboardONNXPolicyRunner` (`hardware/onnx_runner.py`) runs single-threaded ONNX Runtime + NumPy inference without PyTorch. Note an open discrepancy documented in [`reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md`](reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md#L240-L300): `OnboardONNXPolicyRunner` still defaults to `models/checkpoints/policy_bc.onnx` and the unscaled `GuidanceConfig(activation_threshold_m=0.85)` rather than `policy_bc_v3.onnx` and `GuidanceConfig.for_65cm_uav_v3`, and line 84 maps `NaN` inputs to `0.0` (which looks like 0 m obstacle distance on range rays) rather than saturating range dropouts to `1.0` and gating invalid state estimates.
  - `RadioLinkCrossFlightAdapter` (`hardware/fc_adapter.py`) defines the MAVLink v2 / Local NED / `GUIDED` interface and enforces `read_only=True` by raising `PermissionError` in `send_velocity_command()`. Actual `pymavlink` serial transport is not implemented yet.
- **Localization (`localization/`):** `LocalizationManager` checks packet staleness, covariance bounds, and NED/ENU conversion, with dynamic source switching disabled by default (`SimGroundTruthSource`, `MockLocalizationSource`).
- **PyBullet sim & 3D viewer (`sim/`, `viewer/`):** `CorridorSimEnv` (`sim/corridor_env.py`) provides the headless/GUI Gymnasium + PyBullet corridor. `viewer/server.py` serves a Three.js viewport on port `8050` via `viewer/eval_engine.py`.
- **ROS 2 2D A* planner (`gps_denied_navigation/`):** Pure-Python `astar_grid(...)` with 4- or 8-connected motion, octile/Manhattan heuristics, and corner-cutting prevention, wrapped by `AStarPlannerNode`.

---

## Simulation & Parity Benchmarks (vs. Hardware Status)

All numbers below come from archived simulation and workstation runs in `reports/` (evaluated against the 65 cm simulated quadrotor model, not physical flight). Note that archived markdown files under `reports/` and `experiments/` retain local workstation paths from the upstream `bput_uav_iceberg` workspace.

### PyBullet 3D Corridor Simulation (`scaled_guided_bc_v2` vs. `scaled_guided_bc_v3`)

From [`reports/EXHAUSTIVE_V2_VS_V3_REGRESSION_REPORT.md`](reports/EXHAUSTIVE_V2_VS_V3_REGRESSION_REPORT.md) (900 total episodes, all under `SafetySupervisor`):

- **Feasible dev sweep (225 seeds across Levels 1–4):** `v3` succeeded on **207/225 (92.00%)** vs. `v2` **184/225 (81.78%)** ($p = 0.00082$, McNemar exact). The main fix was eliminating Level 1 wide-corridor chatter (**40.0% -> 94.0%**), at a minor trade-off in Level 2 Dev (**90.0% vs. 92.0%**), Level 2 Conf (**90.0% vs. 94.0%**), and Level 4 Feasible (**80.0% vs. 88.0%**).
- **Untouched holdout feasible sweep (175 seeds across Levels 1–4):** `v3` succeeded on **171/175 (97.71%)** vs. `v2` **141/175 (80.57%)** ($p = 1.31 \times 10^{-7}$), with Level 1 improving **40.0% -> 96.0%** and Level 4 Feasible at **92.0% vs. 96.0%**.
- **Infeasible barrier rejection (50 odd Level 4 seeds: 25 dev + 25 untouched):** `v2` safely halted on **25/25** and **25/25**; `v3` safely halted on **24/25** and **24/25** (1 timeout in each partition).
- **Collisions:** **0 / 900** simulated episodes collided under `SafetySupervisor`.

From [`reports/V3_ROBUSTNESS_STRESS_TEST_REPORT.md`](reports/V3_ROBUSTNESS_STRESS_TEST_REPORT.md) (320 Level 2 episodes across 8 synthetic disturbance classes, 160 paired seeds):

- `v3` succeeded on **155/160 (96.88%)** vs. `v2` **145/160 (90.62%)** ($p = 0.002$), with **0 collisions** across synthetic sensor noise, localization drift, 50 ms latency, -8% actuator scale error, 0.25 s range blackouts, and initial lateral offsets. These are simulated perturbations, not measured hardware tolerances.

### ONNX Export, Parity, and Measured vs. Projected Latency

- **Numerical parity (`policy_bc_v3.onnx`, [`reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md`](reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md), [`data/milestone2a_parity_metrics.json`](data/milestone2a_parity_metrics.json)):** Self-contained Opset 18 ONNX graph (**150,205 bytes**, 25 nodes) exported from `bc_policy_scaled_v2.pt`. Across **2,274** workstation test vectors, max absolute error against PyTorch was **$1.4007 \times 10^{-6}\text{ m/s}$** (mean $5.45 \times 10^{-8}\text{ m/s}$), with **0 / 1,000** closed-loop guidance or safety-state mismatches.
- **Measured workstation latency vs. projected Pi 5 latency ([`reports/MILESTONE1_BC_V3_DEPLOYMENT_READINESS.md`](reports/MILESTONE1_BC_V3_DEPLOYMENT_READINESS.md)):**
  - **Measured (desktop):** `0.052 ms` mean inference time on an Apple M-series workstation CPU.
  - **Projected (Raspberry Pi 5, not yet measured on device):** `0.08–0.18 ms` single-thread latency on Cortex-A76 @ 2.4 GHz (`< 0.9%` of one core at 50 Hz). Per [`reports/MILESTONE2B_FILE_TRANSFER_REPORT.md`](reports/MILESTONE2B_FILE_TRANSFER_REPORT.md), artifact transfer to the Raspberry Pi 5 was blocked on SSH authentication, so on-device ARM64 benchmarks have not been run.

---

## Repository Layout

```text
iceberg_gps_denied_UAV/
├── README.md
├── LICENSE                                  # MIT License
├── requirements.txt                         # 3D sim, PyTorch, ONNX, and test dependencies
├── requirements-dev.txt                     # Minimal pytest dev dependency
├── NN_PROBLEM_INVENTORY_AND_ROOT_CAUSE_REPORT.md  # Upstream NN failure/root-cause catalog
├── docs/
│   └── DEVELOPMENT_PLAN.md                  # ROS 2 + PX4 SITL & integration roadmap
├── core/                                    # Contracts, geometry, guidance, 65 cm specs, reflection
├── controllers/                             # Registry, APF expert, BC/PPO/ONNX wrappers, SafetySupervisor
├── models/                                  # NavigationPolicyMLP, ActorCritic, training/export & checkpoints/
├── hardware/                                # ONNX runner & CrossFlight/PX4 adapter stub (read_only=True)
├── localization/                            # LocalizationManager, sim & mock sources
├── sim/                                     # PyBullet Gymnasium 3D corridor environment (CorridorSimEnv)
├── viewer/                                  # Three.js HTTP cockpit (port 8050), eval engine, snapshot helper
├── scripts/                                 # Smoke test, training, evaluation, ONNX export & GUI scripts
├── tests/                                   # 37 pytest modules for the 3D stack
├── data/                                    # Benchmark manifests, seed inventories & demonstration .npz files
├── reports/                                 # Archived simulation, audit, stress-test & parity reports
├── experiments/                             # Archived campaign logs and diagnostic outputs
├── scratch/                                 # One-off diagnostic script (test_unified_supervisor.py)
└── gps_denied_navigation/                   # ROS 2 Jazzy ament_python package (2D A* planner)
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── resource/gps_denied_navigation
    ├── gps_denied_navigation/
    │   ├── __init__.py
    │   └── astar_planner.py
    ├── launch/
    │   └── planner.launch.py
    └── test/
        └── test_astar_planner.py
```

---

## Setup

### 1. Python Stack (3D Simulation, Training, ONNX, Viewer)

Tested with Python 3.10–3.12:

```bash
git clone https://github.com/psmahanambrata/iceberg_gps_denied_UAV.git
cd iceberg_gps_denied_UAV

python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

Notes on dependencies:
- [`requirements.txt`](requirements.txt) keeps pinned versions from the upstream workstation environment and leaves `pybullet` as a comment because `pybullet 3.2.7` required a `zutil.h` source patch on macOS. On Linux, install `pybullet` separately (with `gcc`/`g++` and Python headers if building from source) before running `CorridorSimEnv` or `viewer.server`.
- `viewer/render_snapshot.py` and `scripts/run_pybullet_gui.py` also use `Pillow` (`PIL`).
- For edge inference without PyTorch, `hardware/onnx_runner.py` only requires `numpy` and `onnxruntime` (plus `core/` and `controllers/safety_supervisor.py`).

### 2. ROS 2 Stack (`gps_denied_navigation`)

- Target OS / distro: Ubuntu 24.04 (or Pop!_OS 24.04) with **ROS 2 Jazzy**, `colcon`, and `rosdep`.
- External simulator tools (kept outside this repository): `PX4-Autopilot`, Gazebo Harmonic (`gz_x500`), and `Micro-XRCE-DDS-Agent`.

---

## Running the 3D Simulation, Viewer, and ONNX Export

1. **50-step headless PyBullet smoke test:**
   ```bash
   PYTHONPATH=. python3 scripts/smoke_test.py
   ```
2. **Three.js 3D web cockpit (binds `0.0.0.0:8050`):**
   ```bash
   PYTHONPATH=. python3 -m viewer.server
   ```
   Open `http://localhost:8050` to inspect corridor geometry, switch registered controllers (`scaled_guided_bc_v1`–`v5`, `imitation_bc_policy`, `onnx_ppo_edge`, baselines), view live observations/rangefinder rays, and replay episodes.
3. **ONNX export and PyTorch parity check:**
   ```bash
   PYTHONPATH=. python3 scripts/export_and_validate_bc_v3.py
   ```
   Verifies `models/checkpoints/bc_policy_scaled_v2.pt` (SHA-256 `d02d5712...`), exports `models/checkpoints/policy_bc_v3.onnx`, and runs the 2,274-vector parity suite.

---

## Running the ROS 2 Jazzy A* Package & PX4 SITL

### Build and Launch `gps_denied_navigation`

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cp -r gps_denied_navigation ~/ros2_ws/src/
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select gps_denied_navigation
source install/setup.bash

ros2 run gps_denied_navigation astar_planner
# or:
ros2 launch gps_denied_navigation planner.launch.py
```

| Interface / Param | Type / Default | Notes |
|---|---|---|
| `/map` (sub) | `nav_msgs/msg/OccupancyGrid` | Cells `>= occupied_threshold` blocked; `-1` blocked unless `allow_unknown=true` |
| `/start_pose` (sub) | `geometry_msgs/msg/PoseStamped` | Vehicle start pose in `/map` frame |
| `/goal_pose` (sub) | `geometry_msgs/msg/PoseStamped` | Target pose in `/map` frame |
| `/planned_path` (pub) | `nav_msgs/msg/Path` | Cell-center path from start to goal |
| `occupied_threshold` | `50` | Occupancy threshold treated as obstacle |
| `allow_unknown` | `false` | Whether unknown (`-1`) cells are traversable |

### PX4 SITL & Micro XRCE-DDS Status (`/fmu/*` Topic Visibility)

Keep `PX4-Autopilot` and `Micro-XRCE-DDS-Agent` as separate checkouts outside this repo:

```bash
# Terminal 1: PX4 SITL + Gazebo Harmonic X500
cd /path/to/PX4-Autopilot
QT_QPA_PLATFORM=xcb make px4_sitl gz_x500

# Terminal 2: Micro XRCE-DDS Agent (UDP 8888)
cd /path/to/Micro-XRCE-DDS-Agent
./build/MicroXRCEAgent udp4 -p 8888   # binary path depends on build layout (e.g. build/ or build-system/)

# Terminal 3: Check ROS 2 topic visibility
source /opt/ros/jazzy/setup.bash
ros2 topic list -t
```

**Current status:** During initial testing on ROS 2 Jazzy, `MicroXRCEAgent` listened on UDP `8888` while PX4 SITL ran, but `ros2 topic list -t` showed only `/parameter_events` and `/rosout`—no `/fmu/*` topics appeared.

**Next debug steps before attempting any Offboard work:**

1. Check `uxrce_dds_client status` in the PX4 NSH console to confirm the client started and is targeting `127.0.0.1:8888` (`UXRCE_DDS_AG_IP` / `UXRCE_DDS_PORT`).
2. Confirm `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE` / `ROS_LOCALHOST_ONLY`, and `RMW_IMPLEMENTATION` match across the Agent terminal and `ros2` CLI terminal, and verify UDP loopback traffic is not filtered.
3. Verify the `Micro-XRCE-DDS-Agent` version matches the XRCE-DDS client version in your PX4 checkout, and confirm PX4's `dds_topics.yaml` enables the expected `/fmu/out/*` topics. (Also build `px4_msgs` in your ROS 2 workspace before running `ros2 topic echo` on `/fmu/*` messages.)

---

## Running Tests

### 1. Full 3D Corridor Test Suite (requires `requirements.txt` + `pybullet`)

```bash
PYTHONPATH=. pytest tests/ -v
```

### 2. Pure-NumPy Core & Safety Subset (no `torch`, `pybullet`, `gymnasium`, or `onnxruntime` needed)

```bash
PYTHONPATH=. pytest \
  tests/test_geometry.py \
  tests/test_safety_supervisor.py \
  tests/test_safe_arrest.py \
  tests/test_localization.py \
  tests/test_clearance_guidance.py \
  tests/test_rangefinder_aggregation.py \
  tests/test_sensor_coverage.py \
  tests/test_multidirectional_safety.py \
  tests/test_clearance_invariants.py \
  tests/test_guidance_persistence.py \
  tests/test_apf_expert.py -v
```

### 3. ROS 2 A\* Planner Unit Tests (standard Python, no ROS 2 required)

```bash
PYTHONPATH=gps_denied_navigation python3 -m unittest discover -s gps_denied_navigation/test -v
```

---

## Safety & Limitations

- **Not flight-ready software:** Do not run autonomous tests near people or in uncontrolled spaces.
- **Hardware interlock preserved:** `RadioLinkCrossFlightAdapter` (`hardware/fc_adapter.py`) defaults to `read_only=True` and raises `PermissionError` on `send_velocity_command()`. Keep it locked until firmware, baud rate, frame conventions (Local NED vs. ENU/FLU), and failsafes are verified on a secured bench with propellers removed.
- **Known gaps:**
  - `gps_denied_navigation/` has no SLAM/VIO node, TF transforms, obstacle inflation, path follower, or PX4 Offboard setpoint bridge yet.
  - The 3D corridor policy assumes bounded corridor geometry and a healthy localization source (`LocalizationManager`), and has only been evaluated in PyBullet simulation.
  - `hardware/onnx_runner.py` still carries the open Milestone 2A input-sanitization and default-config discrepancies noted above, and Raspberry Pi 5 inference has not been benchmarked on hardware yet.

---

## License

Released under the MIT License. See [`LICENSE`](LICENSE).
