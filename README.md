# ICEBERG — Autonomous UAV Navigation in GPS-Denied Environments

Unified autonomous navigation repository for quadrotors operating without GNSS/GPS. This repository combines:

1. **3D Corridor Neural Navigation & Edge Deployment Stack** *(integrated from [`ghqadir7827-droid/bput_uav_iceberg`](https://github.com/ghqadir7827-droid/bput_uav_iceberg))*: PyBullet 3D corridor simulation, Behavior Cloning (`NavigationPolicyMLP`) and PPO policies, APF expert, stateless clearance guidance (`v1`–`v5`), deterministic `SafetySupervisor`, Three.js 3D web cockpit, and a zero-PyTorch ONNX Runtime edge inference engine (`OnboardONNXPolicyRunner`) targeting a **65 cm physical quadrotor** with a **Raspberry Pi 5 (ARM64)** companion computer and **RadioLink CrossFlight / PX4**.
2. **ROS 2 Jazzy Grid Planning & PX4 SITL Scaffold** (`gps_denied_navigation/`): Standalone 2D occupancy-grid A\* planner (`astar_grid`), `AStarPlannerNode` ROS 2 Python node, launch file, unit tests, and PX4 SITL / Gazebo Harmonic / Micro XRCE-DDS integration roadmap.

> **Project status:** The 3D corridor simulation environment, neural policies (`bc_policy_scaled_v2.pt`, `policy_bc_v3.onnx`), deterministic safety supervisor, ONNX parity harness, and standalone A\* unit tests are implemented. Hardware command transmission in `hardware/fc_adapter.py` remains locked behind a `read_only=True` safety interlock, and live PX4 SITL / Gazebo Harmonic / uXRCE-DDS closed-loop flight validation is in progress (see [`docs/DEVELOPMENT_PLAN.md`](docs/DEVELOPMENT_PLAN.md)).

---

## Table of Contents

- [System Architecture](#system-architecture)
- [Key Subsystems](#key-subsystems)
- [Audited Simulation & ONNX Parity Benchmarks](#audited-simulation--onnx-parity-benchmarks)
- [Physical Platform Specifications](#physical-platform-specifications)
- [Repository Structure](#repository-structure)
- [Prerequisites & Setup](#prerequisites--setup)
- [Quickstart: 3D Corridor Simulation, Viewer & ONNX Edge Stack](#quickstart-3d-corridor-simulation-viewer--onnx-edge-stack)
- [Quickstart: ROS 2 Jazzy A\* Planner & PX4 SITL](#quickstart-ros-2-jazzy-a-planner--px4-sitl)
- [Running Tests](#running-tests)
- [Safety & Limitations](#safety--limitations)
- [License](#license)

---

## System Architecture

### 1. 3D Corridor Onboard Control Pipeline

```text
+-------------------------------------------------------------------+
| Physical / Simulated Sensors (12 or 16 Rangefinder Rays, IMU)     |
+-------------------------------------------------------------------+
                                  |
                                  v
+-------------------------------------------------------------------+
| DeployableObservation (23 floats for 12 rays; 27 for 16 rays)     |
|   [0:12]  Normalized rangefinder rays (d / 4.0 m)                 |
|   [12:15] Relative goal unit vector in Body FLU frame             |
|   [15:18] Estimated Body FLU velocity [vx, vy, vz] (m/s)          |
|   [18:22] Attitude trig [sin(roll), cos(roll), sin(pitch), cos(p)]|
|   [22]    Body yaw rate (rad/s)                                   |
+-------------------------------------------------------------------+
                                  |
                                  v
+-------------------------------------------------------------------+
| NavigationPolicyMLP (28,740 trainable params, LayerNorm, GELU)    |
|   PyTorch (.pt) or ONNX Runtime edge graph (policy_bc_v3.onnx)    |
+-------------------------------------------------------------------+
                                  |  Raw VelocityAction [vx, vy, vz, yaw_rate]
                                  v
+-------------------------------------------------------------------+
| StatelessClearanceGuidanceArbitrator (core/guidance.py)           |
|   5-ray forward hazard detection + directional persistence latch  |
+-------------------------------------------------------------------+
                                  |  Guided VelocityAction
                                  v
+-------------------------------------------------------------------+
| SafetySupervisor (controllers/safety_supervisor.py)               |
|   Corridor boundary repulsion, dynamic braking & failsafe filter  |
+-------------------------------------------------------------------+
                                  |  Safe Velocity Setpoint
                                  v
+-------------------------------------------------------------------+
| Flight Controller Adapter (hardware/fc_adapter.py)                |
|   RadioLink CrossFlight / PX4 (MAVLink v2, read_only interlock)   |
+-------------------------------------------------------------------+
```

### 2. ROS 2 2D Occupancy-Grid Planner Pipeline (`gps_denied_navigation/`)

```text
OccupancyGrid (/map) + PoseStamped (/start_pose, /goal_pose)
                          |
                          v
             AStarPlannerNode (ROS 2 Jazzy)
       8-connected A* with corner-cutting prevention
                          |
                          v
              nav_msgs/Path (/planned_path)
                          |
                          v
   Path Follower + PX4 Offboard / uXRCE-DDS (planned)
```

---

## Key Subsystems

1. **Frozen Observation & Action Contracts (`core/contracts.py`):**
   - Strictly separates privileged simulator/teacher state (`PrivilegedState`) from onboard deployable observations (`DeployableObservation`).
   - Supports 12-ray baseline (`SensorConfig`) and 16-ray radial-extended (`SensorConfig.radial_extended_16()`) sensing, plus NaN/Inf-safe directional clearance helpers (`compute_forward_clearance_m`, `compute_directional_clearances_m`).
   - Bounded velocity setpoints via `VelocityAction` and `ActionLimits` (`vx` in `[-0.20, 0.60]` m/s, `vy` in `[-0.40, 0.40]` m/s, `vz` in `[-0.30, 0.30]` m/s, `yaw_rate` in `[-0.50, 0.50]` rad/s; `NavigationPolicyMLP` head spans `vx` in `[-0.2, 0.8]`, `vy` in `[-0.6, 0.6]`, `vz` in `[-0.4, 0.4]`, `yaw_rate` in `[-0.6, 0.6]`).

2. **65 cm Physical UAV Model & Feasibility Checker (`core/physical_dimensions.py`):**
   - Models a 65 cm tip-to-tip quadrotor (`collision_radius_m = 0.325`, `mass_kg = 1.80`, `body_height_m = 0.22`).
   - `RouteFeasibilityChecker` analyzes obstacle cross-sections to separate geometrically passable corridors from impassable barriers.
   - `ScaledEnvironmentFactory` generates four standardized difficulty tiers (`LEVEL_1_BASIC` at 4.50 m width through `LEVEL_4_FEASIBILITY_BOUNDARY` at 2.80 m width).

3. **Controllers & Policies (`controllers/`, `models/`):**
   - `ControllerRegistry` (`controllers/registry.py`) unifies classical baselines (`NominalBaselineController`, `ReactiveBaselineController`, `RandomBaselineController`, `HoverHoldController`), `ScriptedAPFExpertController`, `BehaviorCloningPolicyController`, `PPOPolicyController`, `StatelessClearanceGuidanceController` (`v1`–`v5`), and `ONNXEdgePolicyController`.
   - `scaled_guided_bc_v3` pairs frozen weights from `models/checkpoints/bc_policy_scaled_v2.pt` with `GuidanceConfig.for_65cm_uav_v3` (5-ray forward monitoring + persistent tie-breaking to eliminate wide-corridor chatter).

4. **Deterministic Safety Supervisor (`controllers/safety_supervisor.py`):**
   - Independent barrier layer enforcing wall/floor/ceiling buffers, multi-directional obstacle braking, stalled-recovery handling, and localization staleness/loss failsafes (`SafetyState`).

5. **Embedded Edge Inference & FC Adapter (`hardware/`):**
   - `OnboardONNXPolicyRunner` (`hardware/onnx_runner.py`) runs single-threaded ONNX Runtime + NumPy inference with zero PyTorch dependency, NaN/Inf input sanitization, clearance guidance, and safety filtering.
   - `RadioLinkCrossFlightAdapter` (`hardware/fc_adapter.py`) defines the MAVLink v2 interface (`SET_POSITION_TARGET_LOCAL_NED`, Local NED, `GUIDED` mode) with a mandatory `read_only=True` bench-safety interlock alongside `MockFlightControllerAdapter`.

6. **Modular Localization (`localization/`):**
   - `LocalizationManager` validates packet age (`max_stale_age_s`), covariance uncertainty (`max_allowed_uncertainty_m`), and ENU/NED frame transformations, with dynamic source switching disabled by default.

7. **PyBullet Simulator & Three.js Web Cockpit (`sim/`, `viewer/`):**
   - `CorridorSimEnv` (`sim/corridor_env.py`) implements a headless or GUI Gymnasium + PyBullet 3D obstacle corridor with raycasting.
   - `viewer/server.py` serves an interactive Three.js 3D viewport on port `8050` with live model switching, rangefinder/telemetry HUD, and playback controls.

8. **ROS 2 Jazzy A\* Planner (`gps_denied_navigation/`):**
   - Pure-Python `astar_grid(...)` supporting 4- or 8-connected motion, octile/Manhattan heuristics, and diagonal corner-cutting prevention, wrapped in `AStarPlannerNode` subscribing to `/map`, `/start_pose`, and `/goal_pose` and publishing `/planned_path`.

---

## Audited Simulation & ONNX Parity Benchmarks

The following results are documented in the repository's audit reports under `reports/` (evaluated in simulation for the 65 cm quadrotor model; they do not represent physical flight test metrics):

- **Exhaustive Regression (`scaled_guided_bc_v2` vs `scaled_guided_bc_v3`, [`reports/EXHAUSTIVE_V2_VS_V3_REGRESSION_REPORT.md`](reports/EXHAUSTIVE_V2_VS_V3_REGRESSION_REPORT.md)):**
  - **Development Feasible Sweep (225 seeds across Levels 1–4):** `v3` achieved **92.00% success (207/225)** vs `v2` at **81.78% (184/225)** ($p = 0.00082$, McNemar exact test), solving Level 1 wide-corridor chatter (**40.0% $\to$ 94.0%**).
  - **Untouched Holdout Confirmation (175 feasible seeds):** `v3` achieved **97.71% success (171/175)** vs `v2` at **80.57% (141/175)** ($p = 1.31 \times 10^{-7}$).
  - **Collision Rate:** **0 collisions (0.0%)** across all 900 evaluated episodes under `SafetySupervisor`.
- **Disturbance Stress Testing (320 episodes / 8 disturbance classes, [`reports/V3_ROBUSTNESS_STRESS_TEST_REPORT.md`](reports/V3_ROBUSTNESS_STRESS_TEST_REPORT.md)):**
  - `v3` achieved **96.88% overall success (155/160)** vs `v2` at **90.62% (145/160)** ($p = 0.002$), with **0 collisions** across sensor noise, localization drift, 50 ms latency, actuator scale errors, 0.25 s range blackouts, and initial offsets.
- **ONNX Edge Export & Parity (`policy_bc_v3.onnx`, [`reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md`](reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md)):**
  - Self-contained Opset 18 protobuf (**150,205 bytes**, 25 nodes), exported from `bc_policy_scaled_v2.pt`.
  - Validated across **2,274 test vectors**: global max absolute error **$1.4007 \times 10^{-6}\text{ m/s}$** (mean $5.45 \times 10^{-8}\text{ m/s}$), with **0 / 1,000** closed-loop guidance or safety-state mismatches.
  - Projected Raspberry Pi 5 (Cortex-A76 @ 2.4 GHz, 1 thread) single-step latency: **$< 0.18\text{ ms}$** ($< 0.9\%$ CPU core load at 50 Hz; desktop M-series mean $0.052\text{ ms}$).

---

## Physical Platform Specifications

| Parameter | Specification |
| :--- | :--- |
| **Vehicle Footprint** | $0.65\text{ m}$ tip-to-tip diagonal ($r_{\text{drone}} = 0.325\text{ m}$, $0.46\text{ m}$ motor-to-motor) |
| **Body Height / Mass** | $0.22\text{ m}$ height / $1.80\text{ kg}$ all-up mass |
| **ActionLimits Bounds** | $v_x \in [-0.20, 0.60]\text{ m/s}$, $v_y \in [-0.40, 0.40]\text{ m/s}$, $v_z \in [-0.30, 0.30]\text{ m/s}$, $\dot{\psi} \in [-0.50, 0.50]\text{ rad/s}$ |
| **Companion Computer** | Raspberry Pi 5 (4 GB LPDDR4X, Quad ARM Cortex-A76 @ 2.4 GHz, ARM64) |
| **Edge Inference Runtime** | ONNX Runtime (`CPUExecutionProvider`, 1 thread, zero PyTorch dependency) |
| **Flight Controller** | RadioLink CrossFlight (STM32F405 / ArduPilot-RL) or PX4 via MAVLink v2 |
| **Control Loop Rate** | $20\text{ Hz}$–$50\text{ Hz}$ ($\Delta t = 0.02\text{–}0.05\text{ s}$) |

---

## Repository Structure

```text
iceberg_gps_denied_UAV/
├── README.md
├── LICENSE                                  # MIT License
├── requirements.txt                         # 3D sim, PyTorch, ONNX, and test dependencies
├── requirements-dev.txt                     # Minimal pytest dev dependency
├── docs/
│   └── DEVELOPMENT_PLAN.md                  # ROS 2 + PX4 SITL & hardware integration plan
├── core/                                    # Observation/action contracts, geometry, guidance, 65cm specs
├── controllers/                             # Registry, APF expert, BC/PPO/ONNX controllers, SafetySupervisor
├── models/                                  # NavigationPolicyMLP, ActorCritic, training/export scripts & checkpoints/
├── hardware/                                # Raspberry Pi ONNX runner & CrossFlight/PX4 FC adapter
├── localization/                            # Pluggable LocalizationManager, sim & mock sources
├── sim/                                     # PyBullet Gymnasium 3D corridor environment (CorridorSimEnv)
├── viewer/                                  # Three.js 3D web cockpit server & evaluation engine
├── scripts/                                 # Smoke test, training, evaluation, ONNX export & GUI scripts
├── tests/                                   # 37 unit & integration test modules
├── data/                                    # Benchmark manifests, seed inventories & demonstration .npz files
├── reports/                                 # Engineering, audit, stress-test & parity reports
├── experiments/                             # Campaign experiment logs and diagnostic outputs
└── gps_denied_navigation/                   # ROS 2 Jazzy ament_python package (2D A* grid planner)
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

## Prerequisites & Setup

### Python Stack (3D Simulation, Training, ONNX & Viewer)

- Python 3.10–3.12 (tested on Linux/macOS)

```bash
git clone https://github.com/psmahanambrata/iceberg_gps_denied_UAV.git
cd iceberg_gps_denied_UAV

python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

> **Note:** On some platforms, `pybullet` may need build tools (`gcc`/`g++`, Python headers) or installing from source; see the note in [`requirements.txt`](requirements.txt). For edge deployment on Raspberry Pi 5, only `numpy` and `onnxruntime` are required by `hardware/onnx_runner.py`.

### ROS 2 Stack (`gps_denied_navigation` Package)

- Ubuntu 24.04 (or Pop!_OS 24.04) with **ROS 2 Jazzy**, `colcon`, and `rosdep`.
- Optional simulator stack kept external to this repo: PX4 Autopilot SITL, Gazebo Harmonic (`gz_x500`), and `Micro-XRCE-DDS-Agent`.

---

## Quickstart: 3D Corridor Simulation, Viewer & ONNX Edge Stack

1. **Run the 50-step headless PyBullet smoke test:**
   ```bash
   PYTHONPATH=. python3 scripts/smoke_test.py
   ```

2. **Launch the interactive Three.js 3D web cockpit:**
   ```bash
   PYTHONPATH=. python3 -m viewer.server --port 8050
   ```
   Then open `http://localhost:8050` in your browser to inspect corridor geometry, switch controllers (`scaled_guided_bc_v1`–`v5`, `onnx_edge`, baselines), view live 23-float observations and rangefinder rays, and step/replay episodes.

3. **Run the ONNX export & parity verification harness:**
   ```bash
   PYTHONPATH=. python3 scripts/export_and_validate_bc_v3.py
   ```
   Verifies `models/checkpoints/bc_policy_scaled_v2.pt` (SHA-256 `d02d5712...`), exports `models/checkpoints/policy_bc_v3.onnx`, and checks numerical parity against PyTorch.

---

## Quickstart: ROS 2 Jazzy A\* Planner & PX4 SITL

### Build and Run the ROS 2 Package

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cp -r gps_denied_navigation ~/ros2_ws/src/
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select gps_denied_navigation
source install/setup.bash

# Run node or launch file
ros2 run gps_denied_navigation astar_planner
# or:
ros2 launch gps_denied_navigation planner.launch.py
```

### ROS 2 Topics & Parameters

| Topic / Parameter | Type / Default | Description |
|---|---|---|
| `/map` (sub) | `nav_msgs/msg/OccupancyGrid` | 2D occupancy grid (`>= occupied_threshold` blocked; `-1` blocked unless `allow_unknown=true`) |
| `/start_pose` (sub) | `geometry_msgs/msg/PoseStamped` | Current vehicle pose in the `/map` frame |
| `/goal_pose` (sub) | `geometry_msgs/msg/PoseStamped` | Target pose in the `/map` frame |
| `/planned_path` (pub) | `nav_msgs/msg/Path` | Planned sequence of cell-center poses |
| `occupied_threshold` | `50` | Occupancy threshold treated as obstacle |
| `allow_unknown` | `false` | Whether unknown (`-1`) cells are traversable |

### PX4 SITL & Micro XRCE-DDS Status

Keep `PX4-Autopilot` and `Micro-XRCE-DDS-Agent` as separate external trees:

```bash
# Terminal 1: PX4 SITL + Gazebo X500
cd ~/Documents/drone_ps/PX4-Autopilot
QT_QPA_PLATFORM=xcb make px4_sitl gz_x500

# Terminal 2: Micro XRCE-DDS Agent (UDP 8888)
cd ~/src/Micro-XRCE-DDS-Agent-v2.4.3
./build-system/MicroXRCEAgent udp4 -p 8888

# Terminal 3: Check topic visibility
source /opt/ros/jazzy/setup.bash
ros2 topic list -t
```

> **Known open issue:** During initial setup, the Agent listened on UDP `8888` while PX4 ran, but `/fmu/*` topics were not yet visible in ROS 2. Resolve DDS topic visibility before attempting Offboard control.

---

## Running Tests

### 1. Full 3D Corridor Test Suite (requires `requirements.txt`)

```bash
PYTHONPATH=. pytest tests/ -v
```

### 2. Pure-NumPy Core & Safety Subset (no `torch` / `pybullet` / `onnxruntime` required)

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
cd gps_denied_navigation
PYTHONPATH=. python3 -m unittest discover -s test -v
```

---

## Safety & Limitations

- **Not flight-ready software:** Do not fly autonomously near people or in uncontrolled environments.
- **Hardware interlock:** `RadioLinkCrossFlightAdapter` defaults to `read_only=True` and raises `PermissionError` on `send_velocity_command` until firmware, baud rate, frame conventions (NED vs ENU), and failsafes are verified on a secured bench with propellers removed.
- **Planner boundaries:** The ROS 2 `astar_planner` is a 2D geometric planner without TF transforms, obstacle inflation, or dynamic trajectory generation; the 3D corridor policy relies on `SafetySupervisor` and a healthy localization source.

---

## License

Released under the MIT License. See [`LICENSE`](LICENSE).
