#!/usr/bin/env bash
# Static gates: layers/DAG, modularity/MODULE_MAP, DRY duplication, shellcheck, clang-format, cppcheck, clang-tidy.

set -euo pipefail

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

printf '==> [static] Architectural layer boundaries & dependency DAG\n'
python3 -I ci/checks/layers.py

printf '==> [static] Modularity guardrails, fan-out & MODULE_MAP sync\n'
python3 -I ci/checks/modularity.py

printf '==> [static] DRY code duplication check\n'
python3 -I ci/checks/duplication.py

printf '==> [static] ShellCheck\n'
shellcheck -x docker/dev.sh ci/run-local.sh ci/jobs/*.sh tools/install-hooks.sh tools/hooks/*

printf '==> [static] clang-format\n'
mapfile -t cpp_files < <(find src -type f \( -name '*.hpp' -o -name '*.cpp' \) | sort)
if ((${#cpp_files[@]} > 0)); then
  clang-format --dry-run --Werror "${cpp_files[@]}"
fi

printf '==> [static] cppcheck (dauernav_core)\n'
cppcheck \
  --enable=warning,style,performance,portability \
  --inline-suppr \
  --suppress=missingIncludeSystem \
  --std=c++20 \
  --error-exitcode=1 \
  -I src/dauernav_core/include \
  src/dauernav_core/src

printf '==> [static] Generating compile_commands.json via colcon\n'
colcon build \
  --base-paths src \
  --build-base build-static \
  --install-base install-static \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Debug \
    -DBUILD_TESTING=ON \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

printf '==> [static] clang-tidy (dauernav_core)\n'
mapfile -t core_sources < <(find src/dauernav_core/src -type f -name '*.cpp' | sort)
clang-tidy -p build-static/dauernav_core "${core_sources[@]}"

printf '==> [static] clang-tidy (dauernav_vehicle)\n'
mapfile -t vehicle_sources < <(find src/dauernav_vehicle/src -type f -name '*.cpp' | sort)
clang-tidy -p build-static/dauernav_vehicle "${vehicle_sources[@]}"

printf '==> [static] OK\n'
