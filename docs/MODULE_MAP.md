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

      params --> val
      kin --> params
      kin --> geo
      rate --> params
      rate --> val
      integ --> geo
      integ --> val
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
```

## 3. Runtime Control & Data Flow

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
| `src/dauernav_core/test/geometry_tests.cpp` | Test | Unit tests for `normalize_angle` and `validation` primitives |
| `src/dauernav_core/test/ackermann_kinematics_tests.cpp` | Test | Unit tests for parameter validation, turning radius, Ackermann wheel geometry, and twist mapping |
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

### 5.3 CI, Docker, Hooks & Configuration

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
| `tools/install-hooks.sh` | Tooling | Configures `core.hookspath=tools/hooks` in a local Git clone |
| `tools/hooks/pre-commit` | Tooling | Fast commit gate: `layers.py`, `modularity.py`, `duplication.py`, and staged `clang-format` |
| `tools/hooks/pre-push` | Tooling | Pre-push gate executing `./ci/run-local.sh pr` |
| `.clang-format` | Config | Repository-wide LLVM-based C++20 formatting rules |
| `.clang-tidy` | Config | Strict static analysis (`WarningsAsErrors: '*'`), naming, cognitive complexity, and function-size limits |
| `.editorconfig` | Config | Cross-editor indentation, charset, and newline settings |
| `.gitignore` | Config | Excludes build artifacts, caches, rosbags/MCAP recordings, and local IDE scratch state |

### 5.4 Governance, Documentation & Architecture Decision Records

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
