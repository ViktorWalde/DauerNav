# ADR-0004 — Software Modularity, SOLID/OCP, Anti-God-File Policy, and DRY

- **Status:** Accepted
- **Date:** 2026-12-30

## Context

Robotics codebases routinely degrade into monolithic "god nodes" and "god utility files" where
parameter parsing, mathematical models, integrators, rate limiters, message serialization, and
ROS 2 lifecycle management accumulate inside a single translation unit. Such coupling breaks
extensibility, encourages copy-pasted validation/math logic, and makes targeted testing hard.

## Decision

1. **Technical English Standard:** All source files, identifiers, comments, logs, exception
   messages, scripts, ADRs, and architecture docs are written in technical English.
2. **Responsibility Budgets by File Role (Anti-God-File Policy):**
   - **Critical files** (math kernels, validation primitives, kinematics, rate limiters,
     integrators, message converters, future EKF/control laws): **strictly one cohesive
     responsibility** (`<= 100` lines per header, `<= 150` lines per `.cpp`).
   - **Orchestrator files** (`*_node`, future `*_controller` plugins, `*_bridge`): **at most two
     coordinating responsibilities** (e.g., ROS 2 lifecycle management + deterministic pipeline
     wiring), delegating math and message conversion (`<= 120` lines per header, `<= 220` lines per
     `.cpp`).
   - **Entrypoint files** (`main.cpp`): runtime bootstrap only (`<= 60` lines).
   - **Test files** (`test/**`): focused on a single module/concern (`<= 250` lines).
3. **Open/Closed Principle (OCP) and Dependency Inversion (DIP):**
   - Algorithmic variation points are defined behind narrow abstract interfaces in `dauernav_core`
     (starting with `PoseIntegrator` with `EulerPoseIntegrator` and `MidpointPoseIntegrator`).
   - Orchestrators receive dependencies via constructor injection so new algorithms can be added
     without modifying existing orchestrators.
4. **Anti-Duplication (DRY):**
   - Numeric domain invariants live once in `validation.hpp/.cpp`; compiler warning flag sets live
     once per `CMakeLists.txt`; ROS message conversion lives once in `odometry_converter.hpp/.cpp`.
5. **Living Module Map & Automated Enforcement:**
   - Every repository file, responsibility class, and dependency graph is documented in
     `docs/MODULE_MAP.md`.
   - `ci/checks/modularity.py` runs in `pre-commit` and `ci/jobs/static.sh`, failing the build if
     any file under `src/` exceeds its line budget or is missing from `docs/MODULE_MAP.md`.

## Consequences

- **Positive:** Prevents silent accumulation of god files; makes every architectural dependency
  explicit and auditable via graphs; guarantees `docs/MODULE_MAP.md` stays synchronized with code.
- **Trade-offs:** Adding a new source file requires a one-line registration in `docs/MODULE_MAP.md`
  (and graph update when introducing a new module), which is a deliberate, low-friction design
  checkpoint.
