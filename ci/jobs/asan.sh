#!/usr/bin/env bash
# Builds and tests the pure dauernav_core library with clang + strict ASan/UBSan.

set -euo pipefail

printf '==> [asan] Configuring dauernav_core with clang + ASan/UBSan\n'
cmake -S src/dauernav_core -B build-asan -G Ninja \
  -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_BUILD_TYPE=Debug \
  -DBUILD_TESTING=ON \
  -DDAUERNAV_ENABLE_SANITIZERS=ON

printf '==> [asan] Building dauernav_core\n'
cmake --build build-asan

printf '==> [asan] Running CTest under sanitizers\n'
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 \
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
  ctest --test-dir build-asan --output-on-failure

printf '==> [asan] OK\n'
