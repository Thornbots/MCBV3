#!/usr/bin/env bash
# Build the closed-loop control sim from the shipped controllers. With no arguments
# or gtest flags run its limits; `report` and `fit` run the tool (README.md#control-sim).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../MCB-project"
mkdir -p build/unit-tests
flags=(-O2 -ffp-contract=off -std=c++20 -Wall -Wextra -Werror -DSENTRY -I. -Isrc)
sources=(src/subsystems/gimbal/controllers/YawController.cpp
    src/subsystems/gimbal/controllers/PitchController.cpp)
case "${1:-}" in
report | fit)
    "${CXX:-g++}" "${flags[@]}" ../tools/control_sim.cpp "${sources[@]}" -pthread -o build/unit-tests/control-sim
    exec build/unit-tests/control-sim "$@"
    ;;
esac
"${CXX:-g++}" "${flags[@]}" test/ControlSimTest.cpp "${sources[@]}" \
    -lgtest_main -lgtest -pthread -o build/unit-tests/control-sim-tests
build/unit-tests/control-sim-tests "$@"
