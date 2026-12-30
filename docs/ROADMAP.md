# Development Roadmap (M0 to M5)

Each milestone delivers an executable, testable, and measurable system before advancing to the next.
Directories and packages are introduced only in the milestone where they become active.

## M0 — Foundation, Modular Architecture, and CI *(completed)*
**Goal:** Reproducible environment, modular pure C++20 core decoupled from ROS 2, first ROS 2
lifecycle adapter node, enforced modularity/SOLID standards, and passing local/remote CI gates.

**Deliverables:**
- Architecture, module map with dependency graphs, roadmap, and initial ADRs (`ADR-0001`..`ADR-0004`).
- Multi-stage `docker/Dockerfile` (`ci` lean + `dev` full stack with Gazebo Harmonic and Nav2).
- `dauernav_core`: single-responsibility modules for SE(2) geometry, domain validation, Ackermann
  parameters/limits, bicycle kinematics, Ackermann inner/outer wheel steering geometry, steering
  rate limiter, and Open/Closed `PoseIntegrator` (Euler and RK2 midpoint).
- `dauernav_vehicle`: ROS 2 `ament_cmake` package with `odometry_converter` and `KinematicsNode`
  lifecycle orchestrator with injected `PoseIntegrator`.
- `ci/run-local.sh` with `static` (including `layers.py` and `modularity.py`), `build-test`, and
  `asan`, mirrored by `.github/workflows/ci.yml`.

**Definition of Done:** `./ci/run-local.sh pr` and GitHub Actions CI green end-to-end.

---

## M1 — Ackermann Vehicle in Gazebo Harmonic + Observability *(completed)*
**Goal:** Observe the simulated vehicle responding to commands with noisy sensors and real-time
visual inspection.

**Deliverables:**
- `dauernav_description` package (modular Ackermann URDF/Xacro with coherent positive-definite
  inertias, Force-Dependent Slip tire physics, noisy 2D GPU LiDAR, noisy 100 Hz IMU, `gz_ros2_control`,
  and Gazebo ground-truth odometry publisher).
- `dauernav_bringup` package with a 52 m x 36 m Gazebo Harmonic yard/warehouse world (corridors,
  racks, crates, silos), `ros2_control` (`ackermann_steering_controller`), and `ros_gz_bridge`.
- `foxglove_bridge` + saved Foxglove Studio, PlotJuggler, and RViz2 layouts comparing ground truth
  (`/ground_truth/odom`) against raw wheel odometry (`/wheel_odom`).
- Pure C++20 `dauernav_core/odometry_metrics` module + reproducible MCAP recording/driving/evaluation
  tools (`tools/teleop_m1.sh`, `tools/drive_m1_demo.py`, `tools/record_m1_bag.sh`,
  `tools/eval_odometry_mcap.py`).

**Definition of Done:** Smooth teleoperation in Gazebo; reproducible `.mcap` recording; raw
odometry vs. ground-truth error quantified (verified M1 baseline over 32.36 m deterministic
U-turn + S-curve maneuver: Position RMSE `0.725 m`, final drift `0.958 m` / `2.96%`, Yaw RMSE
`8.87 deg`).

---

## M2 — State Estimation (EKF) and SLAM *(next)*
**Goal:** Master uncertainty modeling, sensor fusion, and mapping/localization under noisy sensors.

**Deliverables:**
- Integration of `robot_localization` (EKF fusing wheel odometry + IMU) and `slam_toolbox`
  (mapping and localization modes).
- Sensor fault injector (gyroscope bias, temporary odometry dropout, LiDAR noise).
- **Deep engineering module (20%):** lean 2D EKF implemented inside `dauernav_core` (zero ROS)
  quantitatively benchmarked (position and heading RMSE) against `robot_localization` on the same
  `.mcap` dataset.

**Definition of Done:** Consistent loop-closed map and comparative RMSE report (raw odometry vs.
custom EKF vs. `robot_localization`).

---

## M3 — Autonomous Ackermann Navigation with Nav2 + Behavior Trees
**Goal:** Master the industrial navigation stack for non-holonomic vehicles.

**Deliverables:**
- Complete **Nav2** configuration for Ackermann kinematics: **Smac Planner Hybrid-A\*** (respecting
  minimum turning radius), local/global costmaps, **Regulated Pure Pursuit** and **MPPI**
  controllers.
- Mission orchestration via **BehaviorTree.CPP** (waypoint patrol, reverse-maneuver recovery when
  trapped, safe stop on anomaly).
- Headless stress-test suite (dynamic obstacles appearing on path, narrow corridors).

**Definition of Done:** Success rate >= 90% across automated Ackermann navigation scenarios with
recorded metrics.

---

## M4 — Custom C++ Nav2 Plugin (Deep Specialization)
**Goal:** Move beyond configuration and demonstrate systems engineering depth by extending Nav2 in
C++.

**Deliverables:**
- Custom **C++ Nav2 plugin** (`nav2_core::Controller`) built atop `dauernav_core` — e.g., a
  curvature/lateral-acceleration-limited **Pure Pursuit** controller or a linearized/sampling-based
  **MPC** for Ackermann kinematics.
- Automated benchmark comparing the custom plugin against the stock Nav2 controller on cross-track
  error, steering smoothness, and per-cycle compute latency.

**Definition of Done:** Plugin dynamically loaded by Nav2 `controller_server`, covered by
unit/integration tests, and documented benchmark results.

---

## M5 — End-to-End Integration with DauerCollect (SocketCAN / J1939)
**Goal:** Close the full autonomous field-machine ecosystem.

**Deliverables:**
- `dauernav_can_bridge` package translating navigation/vehicle state (speed, steering angle,
  mission state, fault codes) into **29-bit CAN / SAE J1939** frames on `vcan0`.
- Integrated demonstration running `DauerNav` + `DauerCollect` + MQTT broker concurrently, proving
  that broker outages or `SIGKILL` on the collector never disrupt navigation or drop telemetry.

**Definition of Done:** Reproducible end-to-end test documented with Foxglove capture and verified
MQTT telemetry delivery.
