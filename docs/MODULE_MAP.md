# DauerNav Module Map & Dependency Graphs

This document is the authoritative inventory of **every file** in the DauerNav repository, its
architectural layer, its responsibility class, and its dependency relationships.

Bidirectional completeness for all governed files in the repository, coupling fan-out limits, and
adherence to anti-god-file line budgets are automatically verified on every commit and CI run by
`ci/checks/modularity.py` (alongside `ci/checks/layers.py` and `ci/checks/duplication.py`).

## 1. Responsibility Classes & Anti-God-File Budgets

| Class | Allowed Responsibilities | Max Lines (Header / Source) | Max Internal Includes | Examples |
|---|---|---|---|---|
| **Critical (Single-Responsibility)** | Strictly **1** cohesive mathematical, validation, or pure-conversion responsibility | `100` / `150` | `4` | `geometry.*`, `validation.*`, `ackermann_kinematics.*`, `steering_rate_limiter.*`, `pose_integrator.*`, `odometry_converter.*` |
| **Orchestrator** | At most **2** coordinating responsibilities (e.g., lifecycle + pipeline wiring); delegates math & serialization | `120` / `220` | `8` | `kinematics_node.*`, `ci/run-local.sh` |
| **Entrypoint** | Process bootstrap only (`init` / `spin` / `shutdown`) | N/A / `60` | `2` | `main.cpp` |
| **Test Suite** | Focused unit/integration tests for one module | N/A / `250` | N/A | `*_tests.cpp` |
| **Tooling / Build / Docs** | Infrastructure, build definitions, CI gates, governance, documentation | Kept minimal and single-purpose | N/A | `AGENTS.md`, `CMakeLists.txt`, `ci/checks/*`, `docker/*` |

## 2. Package & File Dependency Graph

```mermaid
flowchart TD
    subgraph Core["dauernav_core (Pure C++20 — Zero ROS 2)"]
      val["validation.hpp / .cpp\n[Critical: numeric invariants]"]
      geo["geometry.hpp / .cpp\n[Critical: SE(2) types & angle wrap]"]
      params["ackermann_params.hpp / .cpp\n[Critical: physical limits & clamping]"]
      kin["ackermann_kinematics.hpp / .cpp\n[Critical: bicycle kinematics & wheel angles]"]
      rate["steering_rate_limiter.hpp / .cpp\n[Critical: steering slew-rate limiter]"]
      integ["pose_integrator.hpp / .cpp\n[Critical / OCP: PoseIntegrator, Euler, Midpoint]"]
      metrics["odometry_metrics.hpp / .cpp\n[Critical: SE(2) trajectory error & drift metrics]"]

      params --> val
      kin --> params
      kin --> geo
      rate --> params
      rate --> val
      integ --> geo
      integ --> val
      metrics --> geo
      metrics --> val
    end

    subgraph Vehicle["dauernav_vehicle (ROS 2 Jazzy Adapter Layer)"]
      conv["odometry_converter.hpp / .cpp\n[Critical: ROS 2 Twist/Odometry mapping]"]
      node["kinematics_node.hpp / .cpp\n[Orchestrator: Lifecycle + step pipeline]"]
      entry["main.cpp\n[Entrypoint: rclcpp init/spin/shutdown]"]

      conv --> geo
      node --> kin
      node --> rate
      node --> integ
      node --> conv
      entry --> node
    end

    subgraph Description["dauernav_description (Modular Ackermann URDF/Xacro)"]
      xacro_top["ackermann_vehicle.urdf.xacro\n[Assembly: REP-105 vehicle model]"]
      xacro_props["vehicle_properties.xacro\n[Single source: dimensions, mass, FDS slip]"]
      xacro_inertia["inertia_macros.xacro\n[DRY: SI rigid-body inertia tensors]"]
      xacro_wheels["wheels.xacro\n[Rear traction & front steered wheels]"]
      xacro_sensors["sensors.xacro\n[Noisy IMU + 2D GPU LiDAR]"]
      xacro_r2c["ros2_control.xacro\n[gz_ros2_control + GT OdometryPublisher]"]
      xacro_mat["materials.xacro\n[Visual material palette]"]

      xacro_top --> xacro_props
      xacro_top --> xacro_inertia
      xacro_top --> xacro_wheels
      xacro_top --> xacro_sensors
      xacro_top --> xacro_r2c
      xacro_top --> xacro_mat
    end

    subgraph Bringup["dauernav_bringup (Gazebo Harmonic + Observability)"]
      launch_sim["sim_yard.launch.py\n[Orchestrator: Gazebo, bridge, controllers, Foxglove]"]
      world_sdf["dauernav_yard.sdf\n[52x36 m yard with corridors & obstacles]"]
      ctrl_yaml["ackermann_controllers.yaml\n[ros2_control Ackermann & JSB params]"]
      bridge_yaml["ros_gz_bridge.yaml\n[/clock, /scan, /imu/data, /ground_truth/odom]"]
      obs_layouts["foxglove / plotjuggler / rviz configs\n[GT vs. wheel odometry inspection]"]

      launch_sim --> xacro_top
      launch_sim --> world_sdf
      launch_sim --> ctrl_yaml
      launch_sim --> bridge_yaml
      launch_sim -.-> obs_layouts
    end
```

## 3. Runtime Control & Simulation Data Flow

### 3.1 Pure Kinematics Lifecycle Pipeline (`dauernav_vehicle`)

```mermaid
sequenceDiagram
    participant ROS as ROS 2 Topic (/cmd_vel)
    participant Node as KinematicsNode (Orchestrator)
    participant Conv as odometry_converter
    participant Kin as AckermannKinematics
    participant Rate as SteeringRateLimiter
    participant Int as PoseIntegrator (OCP Interface)
    participant Pub as ROS 2 Topic (/odom)

    ROS->>Node: geometry_msgs::msg::Twist
    Node->>Conv: twist_from_ros_msg(msg)
    Conv-->>Node: Twist2D (target_twist_)

    Note over Node: Deterministic step(dt_s, stamp)
    Node->>Kin: command_from_twist(target_twist_)
    Kin-->>Node: AckermannCommand (desired)
    Node->>Rate: apply(current_command_, desired, dt_s)
    Rate-->>Node: AckermannCommand (rate-limited)
    Node->>Kin: twist_from_command(current_command_)
    Kin-->>Node: Twist2D (realized)
    Node->>Int: integrate(pose_, realized, dt_s)
    Int-->>Node: Pose2D (updated SE(2) pose)
    Node->>Conv: odometry_to_ros_msg(pose_, realized, stamp, frames)
    Conv-->>Node: nav_msgs::msg::Odometry
    Node->>Pub: publish(odometry)
```

### 3.2 Gazebo Harmonic Simulation & Observability Pipeline (M1)

```mermaid
flowchart LR
    Teleop["teleop_m1.sh / drive_m1_demo.py\n(/cmd_vel TwistStamped)"] --> Ctrl["ackermann_steering_controller\n(ros2_control)"]
    Ctrl -- "rear vel + front steer" --> GZ["Gazebo Harmonic\n(dauernav_yard.sdf + FDS tire slip)"]
    GZ -- "joint feedback" --> Ctrl
    Ctrl --> WheelOdom["/wheel_odom + /tf\n(raw slip-prone odometry)"]
    GZ --> Bridge["ros_gz_bridge\n(/clock, /scan, /imu/data,\n/ground_truth/odom)"]
    WheelOdom --> Fox["foxglove_bridge (:8765)\nFoxglove / PlotJuggler / RViz2"]
    Bridge --> Fox
    WheelOdom --> Bag["record_m1_bag.sh\n(MCAP recording)"]
    Bridge --> Bag
    Bag --> Eval["eval_odometry_mcap.py\n(RMSE & drift report)"]
```

## 4. CI & Governance Pipeline Graph

```mermaid
flowchart LR
    Agent["Any AI Agent / Human"] --> Contract["AGENTS.md\n(+ CLAUDE.md, Copilot, CONTRIBUTING.md)"]
    Commit["git commit"] --> PreCommit["tools/hooks/pre-commit"]
    PreCommit --> Layers["ci/checks/layers.py\n(Boundaries + DAG)"]
    PreCommit --> Mod["ci/checks/modularity.py\n(Budgets + Fan-out + Map Sync)"]
    PreCommit --> Dup["ci/checks/duplication.py\n(DRY Check)"]
    PreCommit --> Fmt["clang-format (staged)"]

    Push["git push / PR"] --> Runner["ci/run-local.sh\n(Local & GitHub Actions)"]
    Runner --> Static["ci/jobs/static.sh\n(layers, modularity, duplication,\nshellcheck, clang-format, cppcheck, clang-tidy)"]
    Runner --> BuildTest["ci/jobs/build-test.sh\n(colcon build -Werror + colcon test)"]
    Runner --> Asan["ci/jobs/asan.sh\n(clang++ ASan + UBSan + LSan)"]
```

## 5. Complete Repository File Catalog

### 5.1 Pure Core (`src/dauernav_core`)

| File | Class | Responsibility |
|---|---|---|
| `src/dauernav_core/include/dauernav_core/geometry.hpp` | Critical | Declares `Pose2D`, `Twist2D`, and `normalize_angle` |
| `src/dauernav_core/src/geometry.cpp` | Critical | Implements angle normalization into `(-pi, pi]` |
| `src/dauernav_core/include/dauernav_core/validation.hpp` | Critical | Declares shared finite/positive/non-negative numeric invariant checks |
| `src/dauernav_core/src/validation.cpp` | Critical | Implements shared domain numeric validation (DRY) |
| `src/dauernav_core/include/dauernav_core/ackermann_params.hpp` | Critical | Declares `AckermannParams`, `AckermannCommand`, `WheelSteeringAngles`, validation, and clamping |
| `src/dauernav_core/src/ackermann_params.cpp` | Critical | Implements physical Ackermann parameter validation and command saturation |
| `src/dauernav_core/include/dauernav_core/ackermann_kinematics.hpp` | Critical | Declares `AckermannKinematics` (turning radius, curvature, twist mapping, wheel angles) |
| `src/dauernav_core/src/ackermann_kinematics.cpp` | Critical | Implements Ackermann bicycle kinematic equations and inner/outer wheel steering geometry |
| `src/dauernav_core/include/dauernav_core/steering_rate_limiter.hpp` | Critical | Declares `SteeringRateLimiter` for steering slew-rate enforcement |
| `src/dauernav_core/src/steering_rate_limiter.cpp` | Critical | Implements bounded steering-angle delta limiting per step `dt_s` |
| `src/dauernav_core/include/dauernav_core/pose_integrator.hpp` | Critical (OCP) | Declares abstract `PoseIntegrator` interface plus `EulerPoseIntegrator` and `MidpointPoseIntegrator` |
| `src/dauernav_core/src/pose_integrator.cpp` | Critical (OCP) | Implements first-order Euler and second-order RK2 midpoint SE(2) pose integrators |
| `src/dauernav_core/include/dauernav_core/odometry_metrics.hpp` | Critical | Declares `PoseErrorSample`, `OdometryErrorMetrics`, streaming `OdometryErrorAccumulator`, and `evaluate_odometry_error` |
| `src/dauernav_core/src/odometry_metrics.cpp` | Critical | Implements pure C++20 SE(2) position/heading RMSE, max/final error, path length, and drift ratio computation |
| `src/dauernav_core/test/geometry_tests.cpp` | Test | Unit tests for `normalize_angle` and `validation` primitives |
| `src/dauernav_core/test/ackermann_kinematics_tests.cpp` | Test | Unit tests for parameter validation, turning radius, Ackermann wheel geometry, and twist mapping |
| `src/dauernav_core/test/odometry_metrics_tests.cpp` | Test | Unit tests for wrapped heading error, trajectory RMSE, drift ratio, reset, and invalid input handling |
| `src/dauernav_core/test/steering_rate_limiter_tests.cpp` | Test | Unit tests for steering rate limiting and invalid `dt_s` handling |
| `src/dauernav_core/test/pose_integrator_tests.cpp` | Test | Unit tests verifying Euler vs. Midpoint integration accuracy and polymorphic substitutability |
| `src/dauernav_core/CMakeLists.txt` | Build | Builds, tests, and installs `dauernav_core` with strict warnings and optional sanitizers |
| `src/dauernav_core/cmake/dauernav_coreConfig.cmake.in` | Build | CMake package config template for downstream `find_package(dauernav_core)` |
| `src/dauernav_core/package.xml` | Build | Colcon/ROS package manifest for pure CMake `dauernav_core` |

### 5.2 ROS 2 Vehicle Adapter (`src/dauernav_vehicle`)

| File | Class | Responsibility |
|---|---|---|
| `src/dauernav_vehicle/include/dauernav_vehicle/odometry_converter.hpp` | Critical | Declares pure ROS 2 <-> `dauernav_core` message conversion functions |
| `src/dauernav_vehicle/src/odometry_converter.cpp` | Critical | Converts `geometry_msgs::msg::Twist` and builds `nav_msgs::msg::Odometry` with TF2 quaternion |
| `src/dauernav_vehicle/include/dauernav_vehicle/kinematics_node.hpp` | Orchestrator | Declares `KinematicsNode` lifecycle orchestrator with injected `PoseIntegrator` |
| `src/dauernav_vehicle/src/kinematics_node.cpp` | Orchestrator | Manages ROS 2 lifecycle transitions and orchestrates deterministic kinematic stepping |
| `src/dauernav_vehicle/src/main.cpp` | Entrypoint | Bootstraps ROS 2 runtime, instantiates `KinematicsNode`, spins, and shuts down |
| `src/dauernav_vehicle/test/odometry_converter_tests.cpp` | Test | Unit tests for ROS 2 `Twist` and `Odometry` message conversion |
| `src/dauernav_vehicle/test/kinematics_node_tests.cpp` | Test | Integration tests for lifecycle transitions, deterministic stepping, and injected integrators |
| `src/dauernav_vehicle/CMakeLists.txt` | Build | Builds `dauernav_vehicle_lib`, `kinematics_node`, and GTest suite via `ament_cmake` |
| `src/dauernav_vehicle/package.xml` | Build | ROS 2 package manifest declaring `dauernav_core` and ROS 2 dependencies |

### 5.3 Vehicle Description (`src/dauernav_description`)

| File | Class | Responsibility |
|---|---|---|
| `src/dauernav_description/urdf/ackermann_vehicle.urdf.xacro` | Description | Top-level REP-105 Ackermann vehicle Xacro assembly (`base_footprint -> base_link`) |
| `src/dauernav_description/urdf/vehicle_properties.xacro` | Description | Single authoritative definitions for Ackermann geometry, masses, sensor offsets, and FDS tire slip |
| `src/dauernav_description/urdf/inertia_macros.xacro` | Description | Reusable SI rigid-body inertia tensor macros (`box_inertia`, `cylinder_inertia_y`, `cylinder_inertia_z`) |
| `src/dauernav_description/urdf/materials.xacro` | Description | Shared visual material palette for chassis, hubs, tires, and sensors |
| `src/dauernav_description/urdf/wheels.xacro` | Description | Rear driven wheel and front Ackermann steered wheel Xacro macros with tire friction |
| `src/dauernav_description/urdf/sensors.xacro` | Description | `imu_link` and `lidar_link` frames with noisy Gazebo Harmonic IMU and 2D GPU LiDAR sensors |
| `src/dauernav_description/urdf/ros2_control.xacro` | Description | `gz_ros2_control` hardware interfaces and Gazebo `OdometryPublisher` ground-truth plugin |
| `src/dauernav_description/test/test_urdf_description.py` | Test | Pytest suite validating Xacro expansion, `check_urdf`, REP-105 tree, positive-definite inertias, limits, and sensors |
| `src/dauernav_description/CMakeLists.txt` | Build | Installs URDF/Xacro resources and registers `test_urdf_description` via `ament_cmake` |
| `src/dauernav_description/package.xml` | Build | ROS 2 package manifest for `dauernav_description` |

### 5.4 Simulation Bringup & Observability (`src/dauernav_bringup`)

| File | Class | Responsibility |
|---|---|---|
| `src/dauernav_bringup/launch/sim_yard.launch.py` | Orchestrator | Launches Gazebo Harmonic yard world, robot spawner, `ros_gz_bridge`, `ros2_control` spawners, `foxglove_bridge`, and optional RViz2 |
| `src/dauernav_bringup/worlds/dauernav_yard.sdf` | Simulation | 52 m x 36 m Gazebo Harmonic yard/warehouse world with Ackermann-sized corridors, racks, crates, and silos |
| `src/dauernav_bringup/config/ackermann_controllers.yaml` | Config | `controller_manager`, `joint_state_broadcaster`, and `ackermann_steering_controller` parameters |
| `src/dauernav_bringup/config/ros_gz_bridge.yaml` | Config | Gazebo-to-ROS 2 topic bridge mappings (`/clock`, `/scan`, `/imu/data`, `/ground_truth/odom`) |
| `src/dauernav_bringup/config/foxglove_m1_layout.json` | Observability | Saved Foxglove Studio layout comparing `/ground_truth/odom` vs. `/wheel_odom`, LiDAR `/scan`, and IMU noise |
| `src/dauernav_bringup/config/plotjuggler_m1_layout.xml` | Observability | Saved PlotJuggler layout plotting XY trajectories, position/velocity drift, IMU yaw rate, and Ackermann wheel angles |
| `src/dauernav_bringup/config/rviz_m1.rviz` | Observability | Pre-configured RViz2 view showing TF, vehicle model, LiDAR scan, ground truth, and wheel odometry |
| `src/dauernav_bringup/test/test_bringup_config.py` | Test | Pytest suite cross-checking controller YAML against URDF joints, bridge config, SDF plugins, layouts, and launch syntax |
| `src/dauernav_bringup/CMakeLists.txt` | Build | Installs launch, config, and world files and registers `test_bringup_config` via `ament_cmake` |
| `src/dauernav_bringup/package.xml` | Build | ROS 2 package manifest for `dauernav_bringup` |

### 5.5 CI, Docker, Hooks, Tools & Configuration

| File | Class | Responsibility |
|---|---|---|
| `.github/workflows/ci.yml` | CI | Remote GitHub Actions workflow building the `ci` image and running `static`, `build-test`, `asan` |
| `.github/copilot-instructions.md` | Governance | Thin DRY pointer directing GitHub Copilot to `AGENTS.md` |
| `.github/pull_request_template.md` | Governance | Mandatory PR engineering, modularity, DRY, and CI checklist |
| `ci/run-local.sh` | Orchestrator | Single Docker-based CI entry point shared by local hosts and GitHub Actions |
| `ci/checks/layers.py` | CI Check | Enforces layer isolation (`dauernav_core` pure; no `dauercollect/`) and acyclic header DAG |
| `ci/checks/modularity.py` | CI Check | Enforces anti-god-file line budgets, include fan-out caps, and bidirectional `MODULE_MAP.md` sync |
| `ci/checks/duplication.py` | CI Check | Enforces DRY by detecting duplicated production C++ blocks (`>= 8` normalized lines) |
| `ci/jobs/static.sh` | CI Job | Runs `layers.py`, `modularity.py`, `duplication.py`, `shellcheck`, `clang-format`, `cppcheck`, `clang-tidy` |
| `ci/jobs/build-test.sh` | CI Job | Runs full `colcon build` (`-Werror`) and `colcon test` across all packages |
| `ci/jobs/asan.sh` | CI Job | Builds and tests `dauernav_core` with Clang + `ASan` + `UBSan` + `LSan` |
| `docker/Dockerfile` | Environment | Multi-stage image definition (`ci` lean target + `dev` Gazebo/Nav2 target) |
| `docker/dev.sh` | Environment | Interactive development container launcher with `/dev/dri` and X11 passthrough |
| `tools/drive_m1_demo.py` | Tooling | Deterministic sim-time `TwistStamped` driver generating reproducible M1/M2 Ackermann yard maneuvers |
| `tools/eval_odometry_mcap.py` | Tooling | Offline MCAP evaluator computing time-aligned SE(2) position/heading RMSE and drift ratio against ground truth |
| `tools/record_m1_bag.sh` | Tooling | Reproducible `ros2 bag record` wrapper capturing M1 topics in MCAP format |
| `tools/teleop_m1.sh` | Tooling | Stamped keyboard teleoperation wrapper (`TwistStamped` on `/cmd_vel`) for ROS 2 Jazzy |
| `tools/install-hooks.sh` | Tooling | Configures `core.hookspath=tools/hooks` in a local Git clone |
| `tools/hooks/pre-commit` | Tooling | Fast commit gate: `layers.py`, `modularity.py`, `duplication.py`, and staged `clang-format` |
| `tools/hooks/pre-push` | Tooling | Pre-push gate executing `./ci/run-local.sh pr` |
| `.clang-format` | Config | Repository-wide LLVM-based C++20 formatting rules |
| `.clang-tidy` | Config | Strict static analysis (`WarningsAsErrors: '*'`), naming, cognitive complexity, and function-size limits |
| `.editorconfig` | Config | Cross-editor indentation, charset, and newline settings |
| `.gitignore` | Config | Excludes build artifacts, caches, rosbags/MCAP recordings, and local IDE scratch state |

### 5.6 Governance, Documentation & Architecture Decision Records

| File | Class | Responsibility |
|---|---|---|
| `AGENTS.md` | Governance | Canonical, agent-agnostic engineering and modularity contract (single source of truth) |
| `CLAUDE.md` | Governance | Thin DRY pointer directing Claude Code to `AGENTS.md` |
| `CONTRIBUTING.md` | Governance | Contributor setup, hook installation, and verification guide |
| `README.md` | Docs | Project overview, current status, quick-start commands, and documentation index |
| `docs/ARCHITECTURE.md` | Docs | System architecture, layer rules, SOLID/modularity standards, frames, and CAN boundary |
| `docs/MODULE_MAP.md` | Docs | This file — complete repository file inventory and dependency/flow graphs |
| `docs/ROADMAP.md` | Docs | Incremental development milestones M0..M5 with measurable completion criteria |
| `docs/adr/ADR-0001-separate-repo-and-can-boundary.md` | ADR | Separate repository and SocketCAN (`vcan0`) J1939 integration boundary |
| `docs/adr/ADR-0002-ackermann-kinematics-and-pure-core.md` | ADR | Ackermann bicycle model and isolation of pure C++20 `dauernav_core` |
| `docs/adr/ADR-0003-ros2-jazzy-gazebo-harmonic-docker-stack.md` | ADR | ROS 2 Jazzy, Gazebo Harmonic, C++20, and multi-stage Docker stack selection |
| `docs/adr/ADR-0004-software-modularity-solid-and-responsibility-policy.md` | ADR | Software modularity, SOLID/OCP, responsibility budgets, anti-god-file policy, and DRY |
