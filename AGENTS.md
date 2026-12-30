# DauerNav — Intrinsic Engineering & Architecture Contract

This file is the canonical, agent-agnostic engineering contract for **DauerNav**.
Every human contributor and every AI coding agent working on this repository MUST follow these
rules without exception. Most rules below are also mechanically enforced by Git hooks and CI.

## 1. Language Standard
- **Technical English only** across the entire repository: file names, directories, identifiers,
  comments, log messages, exception strings, CMake/package descriptions, scripts, ADRs, and docs.

## 2. Architectural Layer Boundaries (Enforced by `ci/checks/layers.py`)
- `src/dauernav_core/` is a **pure C++20 domain core**: NEVER include ROS 2 (`rclcpp`, `tf2`,
  `*_msgs`, `nav2_*`), Gazebo (`gz/`, `ignition/`), or Linux socket/CAN headers.
- NEVER include headers from `dauercollect/` anywhere in DauerNav. Integration with `DauerCollect`
  happens strictly over the external `vcan0` (SAE J1939) boundary.
- Module `#include` dependencies MUST form a **Directed Acyclic Graph (DAG)** (zero circular
  includes).

## 3. Software Modularity, SOLID & Anti-God-File Rules (Enforced by `ci/checks/modularity.py` & `.clang-tidy`)
- **Critical files** (math, kinematics, validation, rate limiting, integrators, filters,
  controllers, pure message converters): **strictly 1 cohesive responsibility**
  (`<= 100` lines `.hpp`, `<= 150` lines `.cpp`, `<= 4` internal `dauernav_*` includes).
- **Orchestrator files** (`*_node`, `*_controller`, `*_bridge`): **at most 2 coordinating
  responsibilities** (e.g., ROS 2 lifecycle + deterministic pipeline wiring), delegating all math
  and message conversion (`<= 120` lines `.hpp`, `<= 220` lines `.cpp`, `<= 8` internal includes).
- **Entrypoint files** (`main.cpp`): runtime bootstrap only (`<= 60` lines).
- **Test files** (`test/**`): one focused module/concern per file (`<= 250` lines).
- **Function complexity & size** (enforced as errors by `.clang-tidy`):
  - Cognitive complexity `<= 15` (excluding ROS logging macros)
  - Function length `<= 60` lines, parameters `<= 6`
- **Open/Closed Principle (OCP) & Dependency Inversion (DIP):**
  - Model algorithmic variation points as narrow abstract interfaces in `dauernav_core` (e.g.,
    `PoseIntegrator`) and inject them into orchestrators via constructors. Extend behavior by
    adding new implementations, not by inflating existing classes with conditionals.

## 4. Anti-Duplication (DRY) (Enforced by `ci/checks/duplication.py`)
- Never copy-paste validation, math, message mapping, or compiler flag blocks.
- Shared numeric invariants belong in `dauernav_core/validation.hpp`; shared domain types in
  `geometry.hpp` / `ackermann_params.hpp`; ROS message mapping in `odometry_converter.hpp`.
- `ci/checks/duplication.py` fails CI on duplicated production code blocks (`>= 8` normalized
  consecutive lines).

## 5. Living Module Map & Dependency Graphs (Enforced by `ci/checks/modularity.py`)
- Whenever you **add, rename, split, or remove** any file under `src/`, `ci/`, `docker/`, `tools/`,
  `.github/`, or `docs/`, you MUST update `docs/MODULE_MAP.md` (catalog entry + Mermaid dependency
  graph if dependencies change).
- CI enforces bidirectional sync: every tracked code/infra file must be registered, and stale paths
  in `docs/MODULE_MAP.md` fail the build.

## 6. Domain Invariants & Verification Before Completion
- SI units and REP-103 / REP-105 (`base_link` at rear-axle center; `map -> odom -> base_link`).
- Zero wall-clock calls inside mathematical/core logic — pass explicit `dt_s` or deterministic
  timestamps.
- Before committing or concluding any task:
  1. Ensure `tools/install-hooks.sh` has been run on local clones.
  2. Run `./ci/run-local.sh pr` (`static` + `build-test` + `asan`) and verify all gates pass.

## 7. Authoritative References
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — System layers, modularity policy, frames, CAN boundary
- [docs/MODULE_MAP.md](docs/MODULE_MAP.md) — Complete file inventory and Mermaid dependency/flow graphs
- [docs/ROADMAP.md](docs/ROADMAP.md) — Milestones M0..M5 and definitions of done
- [docs/adr/](docs/adr/) — Architecture Decision Records (`ADR-0001`..`ADR-0004`)
