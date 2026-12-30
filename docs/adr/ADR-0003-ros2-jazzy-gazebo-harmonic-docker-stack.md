# ADR-0003 — ROS 2 Jazzy, Gazebo Harmonic, C++20, and Multi-Stage Docker Stack

- **Status:** Accepted
- **Date:** 2026-12-29

## Context

The primary development host runs CachyOS (Arch Linux derivative), where official ROS 2 binary
packages lack first-class support and rolling upgrades frequently break simulation ABI
compatibility. The workstation has an AMD Ryzen 7 CPU (16 threads), 24 GB RAM, and integrated AMD
Radeon 680M graphics (no NVIDIA/CUDA).

## Decision

1. Standardize on **ROS 2 Jazzy Jalisco** (LTS through 2029) over **Ubuntu 24.04** and **Gazebo
   Harmonic**, packaged in a **multi-stage Docker image** (`docker/Dockerfile`):
   - **Target `ci`:** lean image (`ros:jazzy-ros-base` + build tools, `clang-format`, `clang-tidy`,
     `cppcheck`, `shellcheck`, GTest), shared by local CI (`ci/run-local.sh`) and GitHub Actions.
   - **Target `dev`:** extends `ci` with Gazebo Harmonic, Nav2, `slam_toolbox`,
     `robot_localization`, `ros2_control`, RViz2, Foxglove Bridge, PlotJuggler, and Mesa/Vulkan
     drivers for hardware acceleration via `/dev/dri` on the Radeon 680M.
2. Standardize source code on **C++20** (fully supported by GCC 13 on Ubuntu 24.04 and compatible
   with ROS 2 Jazzy and Nav2 headers without friction).

## Consequences

- **Positive:** Zero host pollution on CachyOS; full parity between local machines and GitHub
  Actions; fast CI builds without pulling Gazebo/RViz2 on every run.
- **Trade-offs:** Requires Docker on the host plus X11/Wayland socket and `/dev/dri` passthrough
  for GUI tools in the `dev` environment (automated in `docker/dev.sh`).
