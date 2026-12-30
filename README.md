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

**M0 (Foundation, Modular Architecture, and Local/Remote CI):**
- Architecture, software modularity standards, ADRs (`ADR-0001`..`ADR-0004`), complete module
  catalog with dependency graphs, and roadmap (`M0..M5`) documented under [`docs/`](docs/).
- Multi-stage Docker image (`ci` lean target + `dev` interactive target with Gazebo Harmonic,
  Nav2, SLAM, EKF, Foxglove, and AMD GPU acceleration via `/dev/dri`).
- Pure C++20 package `dauernav_core` decomposed into single-responsibility modules (SE(2) geometry,
  domain validation, Ackermann physical parameters, bicycle kinematics, steering rate limiter, and
  Open/Closed `PoseIntegrator` interface with Euler and RK2 midpoint implementations).
- ROS 2 package `dauernav_vehicle` with a single-responsibility `odometry_converter` adapter and
  a `KinematicsNode` (`rclcpp_lifecycle`) orchestrator using dependency injection.
- Reproducible local and GitHub Actions CI (`ci/run-local.sh` + `.github/workflows/ci.yml`) with
  intrinsic static gates (layer boundaries & DAG `layers.py`, anti-god-file / fan-out /
  bidirectional map sync `modularity.py`, DRY duplication `duplication.py`, `shellcheck`,
  `clang-format`, `cppcheck`, `clang-tidy` with `WarningsAsErrors` + complexity/size limits), full
  `colcon` build/test, and strict sanitizers (`ASan` + `UBSan`).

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
colcon test --event-handlers console_cohesion+
colcon test-result --verbose
```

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
│   ├── dauernav_core/          Pure C++20 library (zero ROS 2): Ackermann kinematics + SE(2)
│   └── dauernav_vehicle/       ROS 2 package (ament_cmake): lifecycle adapter over dauernav_core
└── tools/
    ├── hooks/                  Versioned Git pre-commit and pre-push hooks
    └── install-hooks.sh        Hook installer for local clones
```
