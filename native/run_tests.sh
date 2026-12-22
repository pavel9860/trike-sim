#!/bin/bash
# Host build and all native tests (one executable per module). Needs CMake, Ninja, a C++17 compiler and Mesa EGL.
set -euo pipefail
N="$(cd "$(dirname "$0")" && pwd)"
cmake -S "$N" -B "$N/build" -G Ninja > /dev/null
cmake --build "$N/build"
ctest --test-dir "$N/build" --output-on-failure "$@"   # sequential: some tests measure time
