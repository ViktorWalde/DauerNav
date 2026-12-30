# ADR-0001 — Independent Repository and SocketCAN Integration Boundary

- **Status:** Accepted
- **Date:** 2026-12-29

## Context

The `Dauer-Collect` repository implements an edge telemetry collector in C++23 with zero external
dependencies, its own CI matrix, and an explicit rule keeping `DauerSim/` decoupled and untouched.
The autonomous navigation stack requires ROS 2 Jazzy, Gazebo Harmonic, Nav2, and `colcon`, whose
Docker image, toolchain, and build lifecycle differ radically.

## Decision

1. Organize ecosystem projects under a local umbrella directory (`/home/hugh/Projects/Dauer/`),
   keeping **DauerNav** in an independent Git repository (`/home/hugh/Projects/Dauer/DauerNav`).
2. Keep `Dauer-Collect` (`/home/hugh/Projects/Dauer/Dauer-Collect`) completely untouched, with no
   cross-repository build, header, or CI dependencies.
3. Perform future system integration strictly across real external protocol boundaries in separate
   processes:
   - `DauerNav` -> `Dauer-Collect`: **SocketCAN / `vcan0` using SAE J1939**;
   - `Dauer-Collect` -> future `DauerPlatform`: **MQTT / HTTP** (decoupled external consumer).

## Consequences

- **Positive:** Each repository preserves fast, deterministic CI; the coupling between autonomy and
  edge telemetry faithfully mirrors real agricultural/industrial machinery architectures.
- **Trade-offs:** Shared PGN/SPN definitions must be maintained via explicit documented contracts
  and integration tests rather than shared internal headers.
