# Contributing to DauerNav

All contributors (human and AI) must adhere to the engineering contract in [`AGENTS.md`](AGENTS.md).

## First-Time Local Setup

```bash
./tools/install-hooks.sh        # installs versioned pre-commit and pre-push Git hooks
./ci/run-local.sh pr            # verifies static gates, colcon build/test, and ASan/UBSan
```

## Required Engineering Standards

1. **Technical English** for all files, symbols, comments, logs, docs, and commit messages.
2. **Layer Isolation:** keep `dauernav_core` 100% free of ROS 2, Gazebo, and Linux socket/CAN headers.
3. **Anti-God-File & SOLID/OCP:** critical files own strictly one responsibility; orchestrators own
   at most two; algorithmic variation points use abstract interfaces and dependency injection.
4. **DRY:** factor shared invariants, helpers, and CMake warning lists once — never duplicate logic.
5. **Living Module Map:** update [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) (catalog + Mermaid
   graphs) whenever adding, splitting, renaming, or removing files.

## Verification Gates

All checks run automatically in GitHub Actions (`.github/workflows/ci.yml`) via the exact same
entry point as local development:

```bash
./ci/run-local.sh static        # layers, modularity, duplication, shellcheck, clang-format, cppcheck, clang-tidy
./ci/run-local.sh build-test    # colcon build (-Werror) + colcon test
./ci/run-local.sh asan          # dauernav_core under Clang ASan + UBSan + LSan
```
