#!/usr/bin/env bash
# Compile/run the ROS-free planner tests and validate package files.
set -euo pipefail
PACKAGE_DIR="$(cd "$(dirname "$0")/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

g++ -std=c++14 -Wall -Wextra -Wpedantic -Werror \
  -I"${PACKAGE_DIR}/include" \
  "${PACKAGE_DIR}/src/task_planner.cpp" \
  "${PACKAGE_DIR}/tests/planner_smoke_test.cpp" \
  -o "${TMP_DIR}/planner_smoke_test"

"${TMP_DIR}/planner_smoke_test"
python3 "${PACKAGE_DIR}/scripts/validate_package.py"
