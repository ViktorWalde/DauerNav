# DauerNav

Autonomous navigation stack for an **Ackermann-steered** mobile vehicle (agricultural machinery /
light off-road platform) built on **ROS 2 Jazzy + Gazebo Harmonic + Nav2 + C++20**, designed to
run 100% on CPU + RAM (no NVIDIA GPU dependency) and integrate with **DauerCollect** strictly
across the real vehicle bus boundary (**SocketCAN / SAE J1939**).

## Philosophy: The 80 / 20 Rule

- **80% industry-standard stack:** ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`,
  `robot_localization` (EKF), `slam_toolbox`, `Nav2`, `BehaviorTree.CPP`, Foxglove / PlotJuggler,
  and reproducible multi-stage Docker builds.
- **20% deep C++ engineering:** pure mathematical and kinematic domain core with zero ROS
  dependencies (`dauernav_core`), sensor noise/fault injection for systematic evaluation, custom
  C++ Nav2 plugins (controller / recovery), and a ROS 2 -> SocketCAN (J1939) bridge to
  `DauerCollect`.

## Current Status

**M0 (Foundation, Modular Architecture, and Local/Remote CI) — Completed:**
- Architecture, software modularity standards, ADRs (`ADR-0001`..`ADR-0004`), complete module
  catalog with dependency graphs, and roadmap (`M0..M5`) documented under [`docs/`](docs/).
- Multi-stage Docker image (`ci` lean target + `dev` interactive target with Gazebo Harmonic,
  Nav2, SLAM, EKF, Foxglove, and AMD GPU acceleration via `/dev/dri`).
- Pure C++20 package `dauernav_core` decomposed into single-responsibility modules (SE(2) geometry,
  domain validation, Ackermann physical parameters, bicycle kinematics, steering rate limiter,
  Open/Closed `PoseIntegrator` interface, and SE(2) `odometry_metrics` evaluator).
- ROS 2 package `dauernav_vehicle` with a single-responsibility `odometry_converter` adapter and
  a `KinematicsNode` (`rclcpp_lifecycle`) orchestrator using dependency injection.
- Reproducible local and GitHub Actions CI (`ci/run-local.sh` + `.github/workflows/ci.yml`) with
  intrinsic static gates (`layers.py`, `modularity.py`, `duplication.py`, `shellcheck`,
  `clang-format`, `cppcheck`, `clang-tidy` with `WarningsAsErrors` + complexity/size limits), full
  `colcon` build/test, and strict sanitizers (`ASan` + `UBSan`).

**M1 (Ackermann Vehicle in Gazebo Harmonic + Observability) — Completed:**
- Modular `dauernav_description` package (Ackermann URDF/Xacro, `wheelbase = 2.4 m`,
  `track_width = 1.6 m`, calibrated Force-Dependent Slip tires, noisy 100 Hz IMU, noisy 10 Hz 2D
  LiDAR, `gz_ros2_control`, and Gazebo ground-truth odometry).
- `dauernav_bringup` package with 52 m x 36 m Gazebo Harmonic yard/warehouse world
  (`dauernav_yard.sdf`), `ros2_control` (`ackermann_steering_controller`), `ros_gz_bridge`,
  `foxglove_bridge` (`:8765`), and saved Foxglove Studio, PlotJuggler, and RViz2 layouts.
- Reproducible MCAP telemetry workflow (`tools/teleop_m1.sh`, `tools/drive_m1_demo.py`,
  `tools/record_m1_bag.sh`, `tools/eval_odometry_mcap.py`) quantifying raw wheel odometry drift vs.
  ground truth (`32.36 m` maneuver baseline: Position RMSE `0.725 m`, final drift `0.958 m` /
  `2.96%`, Yaw RMSE `8.87 deg`).

## Documentation

| Document | Contents |
|---|---|
| [AGENTS.md](AGENTS.md) | Intrinsic, agent-agnostic engineering contract (single source of truth for humans and AI agents) |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Contributor setup, hook installation, and verification workflow |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | System layers, software engineering standards (SOLID/OCP/DRY), frames, invariants, and CAN boundary |
| [docs/MODULE_MAP.md](docs/MODULE_MAP.md) | Complete repository file catalog, responsibility budgets, and Mermaid dependency/flow graphs |
| [docs/ROADMAP.md](docs/ROADMAP.md) | Incremental milestones M0..M5 with measurable acceptance criteria |
| [docs/adr/ADR-0001-separate-repo-and-can-boundary.md](docs/adr/ADR-0001-separate-repo-and-can-boundary.md) | Independent repository and `vcan0` (J1939) integration boundary |
| [docs/adr/ADR-0002-ackermann-kinematics-and-pure-core.md](docs/adr/ADR-0002-ackermann-kinematics-and-pure-core.md) | Ackermann vehicle model and isolation of `dauernav_core` |
| [docs/adr/ADR-0003-ros2-jazzy-gazebo-harmonic-docker-stack.md](docs/adr/ADR-0003-ros2-jazzy-gazebo-harmonic-docker-stack.md) | Selection of ROS 2 Jazzy, Gazebo Harmonic, C++20, and multi-stage Docker |
| [docs/adr/ADR-0004-software-modularity-solid-and-responsibility-policy.md](docs/adr/ADR-0004-software-modularity-solid-and-responsibility-policy.md) | Software engineering policy: SOLID/OCP, anti-god-file budgets, DRY, and automated CI enforcement |

## Quick Start

### Run Local CI (identical image to GitHub Actions)

```bash
./ci/run-local.sh quick         # static + build-test
./ci/run-local.sh pr            # static + build-test + asan
./ci/run-local.sh static        # layers, modularity, shellcheck, clang-format, cppcheck, clang-tidy
./ci/run-local.sh asan          # pure core tests under AddressSanitizer + UBSan
```

### Launch Interactive Development Environment (Gazebo / RViz2 / Foxglove)

```bash
./docker/dev.sh                 # builds target `dev` on demand and opens an interactive shell
```

Inside the `dev` container:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash

# Launch Gazebo Harmonic yard world + ros2_control + foxglove_bridge (:8765)
ros2 launch dauernav_bringup sim_yard.launch.py
# Or headless server mode:
ros2 launch dauernav_bringup sim_yard.launch.py headless:=true
```

In separate terminals inside the `dev` container:

```bash
./tools/teleop_m1.sh                                   # interactive keyboard teleoperation
./tools/record_m1_bag.sh bags/m1_demo                  # record MCAP bag
./tools/drive_m1_demo.py                               # deterministic calibration maneuver
./tools/eval_odometry_mcap.py bags/m1_demo             # quantify wheel odom vs. ground truth
```

Saved observability layouts live in `src/dauernav_bringup/config/` (`foxglove_m1_layout.json`,
`plotjuggler_m1_layout.xml`, `rviz_m1.rviz`).

## Repository Layout

```text
.
├── AGENTS.md                   Canonical cross-agent engineering contract (plus CLAUDE.md pointer)
├── CONTRIBUTING.md             Contributor workflow and local verification guide
├── .github/                    GitHub Actions CI, Copilot pointer, and PR checklist template
├── ci/                         Local and remote CI entry points and automated static checks
│   ├── checks/                 Automated gates (layers.py, modularity.py, duplication.py)
│   ├── jobs/                   Individual job scripts (static, build-test, asan)
│   └── run-local.sh            Docker-based CI orchestrator
├── docker/
│   ├── Dockerfile              Multi-stage: `ci` (lean) and `dev` (full simulation stack)
│   └── dev.sh                  Interactive dev launcher with GUI and /dev/dri passthrough
├── docs/
│   ├── ARCHITECTURE.md
│   ├── MODULE_MAP.md
│   ├── ROADMAP.md
│   └── adr/
├── src/
│   ├── dauernav_core/          Pure C++20 library (zero ROS 2): Ackermann kinematics, SE(2), metrics
│   ├── dauernav_vehicle/       ROS 2 package (ament_cmake): lifecycle adapter over dauernav_core
│   ├── dauernav_description/   Modular Ackermann URDF/Xacro, inertias, sensors, ros2_control
│   └── dauernav_bringup/       Gazebo Harmonic yard world, controllers, bridge, launch, layouts
└── tools/
    ├── drive_m1_demo.py        Deterministic sim-time Ackermann maneuver driver
    ├── eval_odometry_mcap.py   Offline MCAP ground-truth vs. wheel odometry RMSE evaluator
    ├── record_m1_bag.sh        Reproducible M1 MCAP bag recorder
    ├── teleop_m1.sh            Stamped keyboard teleoperation wrapper (/cmd_vel)
    ├── hooks/                  Versioned Git pre-commit and pre-push hooks
    └── install-hooks.sh        Hook installer for local clones
```
