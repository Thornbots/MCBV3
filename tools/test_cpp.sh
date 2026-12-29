#!/usr/bin/env bash
# Exercise package-owned geometry and chassis code without vendor test suites.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../MCB-project"
python3 ../tools/test_mapping_hook.py
python3 ../tools/test_decode_can_health.py
python3 ../tools/test_sysid_modes.py
mkdir -p build/unit-tests
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -DSENTRY -Isrc \
    test/CanBusHealthTest.cpp test/PoseTest.cpp test/ChassisControllerTest.cpp test/NewlibSyscallsTest.cpp test/YawControllerTest.cpp test/HitTrackerTest.cpp test/MappingMachineTest.cpp test/AimPlannerTest.cpp test/BaseTiltTest.cpp test/MuzzleSpeedTrimTest.cpp \
    test/EngineerArmCadTravelTest.cpp \
    src/platform/newlib_syscalls.cpp src/subsystems/drivetrain/ChassisController.cpp \
    src/subsystems/gimbal/controllers/YawController.cpp src/subsystems/jetson/AimPlanner.cpp \
    -lgtest_main -lgtest -pthread -o build/unit-tests/mcb-tests
build/unit-tests/mcb-tests "$@"
