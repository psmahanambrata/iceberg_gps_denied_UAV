# Development Plan

This plan tracks the ROS 2 Jazzy + PX4 SITL integration (`gps_denied_navigation/`) and the remaining hardware-readiness gaps for the 3D corridor ONNX stack (integrated from `ghqadir7827-droid/bput_uav_iceberg`).

## Milestone 1 — ROS 2 package baseline (`gps_denied_navigation/`)
- [x] Create a ROS 2 `ament_python` package.
- [x] Implement grid-based A* (`astar_grid`) with diagonal corner-cutting prevention.
- [x] Add standalone unit tests (`test_astar_planner.py`) for path existence, blocked goals, obstacles, and boundaries.
- [ ] Build and run `gps_denied_navigation` in the target ROS 2 Jazzy environment with `colcon`.

## Milestone 2 — ROS 2 and PX4 uXRCE-DDS data path
- [ ] Diagnose `/fmu/*` topic visibility between PX4 SITL (`gz_x500`) and `MicroXRCEAgent` on UDP `8888` (currently `ros2 topic list -t` shows only `/parameter_events` and `/rosout`):
  - Confirm `uxrce_dds_client status` in the PX4 NSH console targets `127.0.0.1:8888`.
  - Verify `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE` / `ROS_LOCALHOST_ONLY`, and `RMW_IMPLEMENTATION` match across terminals.
  - Verify PX4 client / `Micro-XRCE-DDS-Agent` protocol version match and `dds_topics.yaml` publications.
- [ ] Verify `/fmu/out/*` topics with `ros2 topic list -t` (and build `px4_msgs` in the ROS 2 workspace for typed inspection).
- [ ] Add a tested PX4 vehicle-state adapter and publish a normalized `/start_pose`.

## Milestone 3 — Localization, mapping, and frame alignment
- [ ] Select a simulated sensor (depth camera or LiDAR) in Gazebo Harmonic.
- [ ] Integrate a mapping or SLAM package appropriate for the sensor and environment.
- [ ] Verify that `/map`, `/start_pose`, and `/goal_pose` share a coordinate frame and timestamp convention.
- [ ] Add map freshness and localization-validity checks (and decide whether to couple the 2D planner with the local 3D guidance/`SafetySupervisor` layer or keep a dedicated ROS 2 path follower).

## Milestone 4 — Path following, edge readiness, and safety
- [ ] Convert planned paths into time- and dynamically-feasible trajectories (or local velocity setpoints).
- [ ] Implement PX4 Offboard setpoint publishing and required mode/arming handshake.
- [ ] Add obstacle inflation, replanning, timeout handling, and failsafe behavior.
- [ ] Close the open Milestone 2A/2B items on the 3D ONNX stack before Raspberry Pi 5 bench tests:
  - Update `hardware/onnx_runner.py` defaults (`policy_bc_v3.onnx`, `GuidanceConfig.for_65cm_uav_v3`) and fix NaN rangefinder / invalid-telemetry handling documented in `reports/MILESTONE2A_ONNX_EXPORT_AND_PARITY.md`.
  - Transfer `policy_bc_v3.onnx` and `data/milestone2a_test_vectors.json` to the Raspberry Pi 5 and measure actual ARM64 single-thread latency (replacing the current `0.08–0.18 ms` projection).
  - Keep `RadioLinkCrossFlightAdapter` (`hardware/fc_adapter.py`) locked at `read_only=True` until `pymavlink` transport, baud rate, frame conventions, and failsafes are verified on a secured bench with propellers removed.
- [ ] Validate end to end in simulation before any physical flight.

## Evaluation metrics
- Goal success rate across repeatable obstacle layouts.
- Path length and planning latency.
- Minimum obstacle clearance and safety-envelope violation steps.
- Recovery/replanning behavior when obstacles or goals change.
- Localization error against ground truth (for evaluation only).

## Current known gaps
- **ROS 2 / PX4 track:** No SLAM/VIO, sensor-to-map pipeline, path follower, PX4 Offboard controller, or verified `/fmu/*` DDS bridge yet.
- **3D corridor / hardware track:** PyBullet simulation and workstation ONNX parity checks are complete, but no Raspberry Pi 5 on-device inference benchmarks or physical 65 cm quadrotor flights have been run.
