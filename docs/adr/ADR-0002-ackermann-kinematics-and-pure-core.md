# ADR-0002 — Ackermann Kinematics and Isolation of the Pure C++ Core

- **Status:** Accepted
- **Date:** 2026-12-29

## Context

Agricultural vehicles, tractors, and off-road platforms use non-holonomic **Ackermann** steering
with a strict minimum turning radius — unlike differential-drive warehouse robots that rotate in
place. Moreover, mixing mathematical logic directly into `rclcpp` callbacks hinders deterministic
unit testing, sanitizer execution, and code reuse inside Nav2 plugins.

## Decision

1. Model the vehicle with **Ackermann kinematics** using the rear-axle center as the coordinate
   origin (`base_link`, REP-103 convention).
2. Isolate all domain mathematics (SE(2) geometry, domain validation, Ackermann bicycle kinematics,
   inner/outer wheel steering angles, rate limiting, odometry integrators, and future EKF/control
   laws) in the pure C++20 library **`dauernav_core`**, which **must never include any ROS 2 or
   Gazebo header**.
3. Automatically enforce this boundary in CI via `ci/checks/layers.py`.

## Consequences

- **Positive:** The pure core compiles and runs tests in milliseconds, executes cleanly under
  `ASan + UBSan` without third-party middleware noise, and can be shared across vehicle adapter
  nodes and future Nav2 C++ plugins.
- **Trade-offs:** Requires explicit boundary conversion between `dauernav_core` domain structs and
  ROS 2 messages (`geometry_msgs`, `nav_msgs`), which is desirable to keep contracts explicit.
