#!/usr/bin/env bash
# Full colcon build (-Werror) and execution of all unit/integration test suites.

set -euo pipefail

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

printf '==> [build-test] colcon build\n'
colcon build \
  --base-paths src \
  --build-base build-ci \
  --install-base install-ci \
  --event-handlers console_cohesion+ \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Debug \
    -DBUILD_TESTING=ON

printf '==> [build-test] colcon test\n'
colcon test \
  --base-paths src \
  --build-base build-ci \
  --install-base install-ci \
  --event-handlers console_cohesion+ \
  --return-code-on-test-failure

printf '==> [build-test] test summary\n'
colcon test-result --test-result-base build-ci --verbose

printf '==> [build-test] OK\n'
