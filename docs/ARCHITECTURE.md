# DauerNav Architecture

## 1. System Overview

**DauerNav** implements an autonomous navigation stack for an **Ackermann-steered** vehicle in a
simulated environment (Gazebo Harmonic), structured as an independent sibling product to
**DauerCollect**.

Core design principle: **the mathematical and control core has zero knowledge of ROS 2 or
Gazebo**. ROS 2 serves strictly as the adaptation layer (nodes, topics, TF2, lifecycle, Nav2
plugins), while `DauerCollect` runs as a separate external process connected exclusively over the
vehicle bus boundary (`SocketCAN / vcan0` using SAE J1939).

```mermaid
flowchart LR
    subgraph Sim["Simulation (Gazebo Harmonic)"]
      Veh["Ackermann Model (URDF/Xacro + ros2_control)"]
      Sens["Noisy Sensors: 2D LiDAR, IMU, Wheel Odometry / GPS"]
    end

    subgraph ROS["Autonomy Stack (ROS 2 Jazzy)"]
      Core["dauernav_core (Pure C++20, Zero ROS)"]
      Vehicle["dauernav_vehicle (Lifecycle / Interface)"]
      EKF["State Estimation (robot_localization + Custom EKF)"]
      SLAM["Mapping / Localization (slam_toolbox / AMCL)"]
      Nav2["Nav2 (Smac Hybrid-A* + Controller + BehaviorTree.CPP)"]
      Bridge["dauernav_can_bridge (ROS 2 -> J1939)"]
    end

    subgraph Edge["Sibling Product (Separate Process)"]
      Collect["DauerCollect (vcan0 -> Journal -> MQTT)"]
    end

    subgraph Obs["Observability"]
      Fox["Foxglove Studio / RViz2 / PlotJuggler"]
    end

    Veh --> Sens
    Sens --> EKF
    Sens --> SLAM
    Core --> Vehicle
    Core --> Nav2
    EKF --> Nav2
    SLAM --> Nav2
    Nav2 --> Vehicle
    Vehicle --> Veh
    Vehicle --> Bridge
    Bridge -- "vcan0 (CAN/J1939)" --> Collect
    ROS -. "MCAP / Foxglove Bridge" .-> Fox
```

## 2. Architectural Layers (CI-Enforced)

Layer separation is not merely a documentation guideline; it is automatically enforced by
`ci/checks/layers.py` on every commit and CI run.

| Layer | Package(s) | Allowed Dependencies | Forbidden Dependencies |
|---|---|---|---|
| **Pure Domain Core** | `dauernav_core` | C++20 standard library only (and Eigen in future milestones) | `rclcpp`, `nav2_*`, `tf2`, `gz`, `sensor_msgs`, Linux sockets/CAN |
| **ROS 2 Adapters** | `dauernav_vehicle`, future `dauernav_control`, `dauernav_estimation` | `dauernav_core`, ROS 2 (`rclcpp`, `nav2_*`, `tf2`) | `DauerCollect` internals, simulator GUI code |
| **Description / Bringup** | `dauernav_description`, `dauernav_bringup` | URDF/Xacro, YAML, launch files, Gazebo worlds, observability layouts | Control or state-estimation logic embedded in launch files |
| **Vehicle Bus Bridge** | Future `dauernav_can_bridge` | `dauernav_core`, ROS 2, SocketCAN (`linux/can.h`) | `DauerCollect` internal headers or classes |

## 3. Software Engineering & Modularity Architecture

To prevent god files, tight coupling, and duplicated logic as the codebase grows from M0 to M5,
DauerNav enforces explicit software engineering standards (formalized in `ADR-0004` and cataloged
file-by-file in [docs/MODULE_MAP.md](MODULE_MAP.md)):

1. **Single Responsibility for Critical Files:**
   Every safety-critical or mathematical module (validation, kinematics, rate limiting, pose
   integration, message conversion, future EKF/controllers) owns **exactly one cohesive
   responsibility**. Files never mix parameter validation, kinematics, integration, and I/O.
2. **Bounded Orchestration (Maximum Two Responsibilities):**
   Orchestrator components (`*_node`, future `*_controller` plugins, `*_bridge`, `ci/run-local.sh`)
   are limited to **at most two coordinating responsibilities** (e.g., ROS 2 lifecycle management
   plus deterministic pipeline wiring). All math and message serialization are delegated to
   single-responsibility modules.
3. **Open/Closed Principle (OCP) & Dependency Inversion (DIP):**
   Behavioral extension points are modeled as abstract interfaces inside `dauernav_core` (starting
   with `PoseIntegrator`, implemented by `EulerPoseIntegrator` and `MidpointPoseIntegrator`).
   Orchestrators such as `KinematicsNode` depend on the abstraction via constructor injection,
   allowing new algorithms (e.g., RK4, exact arc integration, future controllers/filters) to be
   added without modifying existing consumers.
4. **Anti-Duplication (DRY):**
   Shared numeric invariants (`validation.hpp`), domain structures (`geometry.hpp`,
   `ackermann_params.hpp`), compiler warning flags (`CMakeLists.txt`), and CI execution paths
   (`ci/run-local.sh`) have a single authoritative definition.
5. **Intrinsic, Agent-Agnostic Enforcement (`AGENTS.md` + CI Mechanical Gates):**
   These standards are not passive documentation. They are embedded both as a universal
   cross-agent contract (`AGENTS.md`, referenced by `CLAUDE.md`, `.github/copilot-instructions.md`,
   `CONTRIBUTING.md`, and `.github/pull_request_template.md`) and as hard mechanical CI/hook gates
   that reject violations regardless of which tool or developer edits the repository:
   - `ci/checks/layers.py`: enforces layer boundaries and Directed Acyclic Graph (DAG) header
     dependencies (zero circular includes).
   - `ci/checks/modularity.py`: enforces file-size budgets, internal include fan-out caps, and
     bidirectional synchronization with [docs/MODULE_MAP.md](MODULE_MAP.md).
   - `ci/checks/duplication.py`: fails CI on duplicated production C++ code blocks (`>= 8`
     normalized consecutive lines).
   - `.clang-tidy` (`WarningsAsErrors: '*'`): enforces function cognitive complexity (`<= 15`,
     excluding ROS logging macros), function length (`<= 60` lines), and parameter count (`<= 6`).

## 4. Architectural Invariants

1. **SI units and REP-103 / REP-105 conventions everywhere:** meters, seconds, radians, robot
   frame `base_link` (X forward, Y left, Z up), transform tree `map -> odom -> base_link`.
2. **Zero wall-clock dependency in mathematical logic:** every integration or filtering step takes
   an explicit `dt_s` (or deterministic timestamp). Unit tests never call
   `std::chrono::system_clock::now()`.
3. **Explicit physical limits in the domain:** `wheelbase_m`, `track_width_m`,
   `max_steering_angle_rad`, `max_linear_speed_mps`, and `max_steering_rate_rad_per_s` are
   validated at construction time — never silently assumed.
4. **Strict build and analysis by default:** `-Wall -Wextra -Wpedantic -Werror`, `clang-format`,
   `clang-tidy` with `WarningsAsErrors: '*'`, `cppcheck`, `shellcheck`, and sanitizers
   (`ASan` + `UBSan` with `-fno-sanitize-recover=all`) on the pure core.
5. **First-class observability:** every milestone from M1 onward exposes comparable quantitative
   metrics (RMS error against ground truth, cycle latency, fault-scenario success rate) inspectable
   via Foxglove and PlotJuggler.

## 5. Standard Coordinate Frame Tree (REP-105)

```text
map                  (corrected by SLAM / AMCL — may exhibit discrete jumps)
 └── odom            (continuous EKF estimate — smooth, slow drift)
      └── base_footprint (ground projection, z = 0)
           └── base_link (rear-axle center — Ackermann kinematic origin)
                ├── imu_link
                ├── lidar_link
                ├── front_left_steer_link  -> front_left_wheel_link
                ├── front_right_steer_link -> front_right_wheel_link
                ├── rear_left_wheel_link
                └── rear_right_wheel_link
```

Placing `base_link` at the **rear-axle center** yields the canonical Ackermann bicycle equations:

$$
\dot{x} = v \cos(\theta), \quad
\dot{y} = v \sin(\theta), \quad
\dot{\theta} = \frac{v}{L} \tan(\delta)
$$

where $L$ is the wheelbase (`wheelbase_m`), $v$ is the rear-axle longitudinal velocity, and
$\delta$ is the equivalent front-wheel steering angle.

## 6. Boundary with DauerCollect

- `DauerNav` never includes headers or compiles source code from `DauerCollect`.
- In M5, integration occurs exclusively across the Linux kernel `vcan0` interface using
  **29-bit CAN / SAE J1939** frames (vehicle speed, equivalent RPM, steering angle, autonomy/fault
  state).
- This guarantees fault isolation: MQTT broker outages or `SIGKILL` on `DauerCollect` never disrupt
  autonomous vehicle navigation in `DauerNav`.
