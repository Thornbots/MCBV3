#!/usr/bin/env bash
# Test UART timing/bounds and vendored compatibility fixes against hosted libraries.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../MCB-project"
mkdir -p build/unit-tests
shopt -s globstar nullglob
objects=()
can_health_flags=()
if [[ "${MCB_CAN_BUS_HEALTH:-0}" == 1 ]]; then
    can_health_flags+=(-DMCB_CAN_BUS_HEALTH)
fi
for object in build/sim/scons-release/src/**/*.o; do
    case "$object" in
        */src/tap/*|*/src/hosted/main.o) continue ;;
    esac
    objects+=("$object")
done
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -funsigned-char -funsigned-bitfields \
    -DSENTRY -DPLATFORM_HOSTED -DMCB_HOSTED "${can_health_flags[@]}" \
    -I. -Isrc -Itaproot/src -Itaproot/sim-modm/hosted-linux/modm/src \
    -Itaproot/modm/src \
    -Itaproot/modm/ext/cmsis/dsp -Itaproot/modm/ext/cmsis/core \
    test/DebugTelemetryTest.cpp test/LocalizationPicoTest.cpp test/FirmwareRegressionTest.cpp test/DrivetrainStopCommandTest.cpp test/DrivetrainPowerLimitTest.cpp test/RefWrapperTest.cpp \
    test/AutoDriveCommandTest.cpp test/MappingControlTest.cpp test/GimbalChickenModeTest.cpp test/GimbalLoopWiringTest.cpp test/LoopTimingTest.cpp test/HitRingTest.cpp "${objects[@]}" \
    build/sim/scons-release/libtaproot.a build/sim/scons-release/modm/libmodm.a \
    -Wl,--wrap=_ZN3tap4gpio4Leds3setENS1_6LedPinEb \
    -Wl,--wrap=_ZN3tap6buzzer8playNoteEPNS_4gpio3PwmEj \
    -Wl,--wrap=_ZN3tap6buzzer13silenceBuzzerEPNS_4gpio3PwmE \
    -lgtest_main -lgtest -pthread -o build/unit-tests/firmware-regression-tests
build/unit-tests/firmware-regression-tests "$@"

# sysid=odo changes only these sources, so the sentry's other objects are reused.
sysid_objects=()
for object in "${objects[@]}"; do
    [[ "$object" == */DrivetrainSubsystem.o ]] || sysid_objects+=("$object")
done
"${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -funsigned-char -funsigned-bitfields \
    -DSENTRY -Dodo_sysid -DPLATFORM_HOSTED -DMCB_HOSTED "${can_health_flags[@]}" \
    -I. -Isrc -Itaproot/src -Itaproot/sim-modm/hosted-linux/modm/src -Itaproot/modm/src \
    -Itaproot/modm/ext/cmsis/dsp -Itaproot/modm/ext/cmsis/core \
    test/SysidOdoTest.cpp src/subsystems/drivetrain/DrivetrainSubsystem.cpp "${sysid_objects[@]}" \
    build/sim/scons-release/libtaproot.a build/sim/scons-release/modm/libmodm.a \
    -lgtest_main -lgtest -pthread -o build/unit-tests/sysid-odo-tests
build/unit-tests/sysid-odo-tests

# The hosted firmware is sentry-only (src/hosted/main.cpp), so build each robot's
# controls from source to check what they restore after an IMU recalibration and
# where hero and standard keep yaw zero.
sources=()
for source in src/**/*.cpp; do
    case "$source" in
        src/main.cpp|src/hosted/main.cpp|src/platform/*) continue ;;
    esac
    sources+=("$source")
done
for robot in SENTRY HERO INFANTRY; do
    robot_flags=("-D$robot")
    if [[ "$robot" == HERO ]]; then robot_flags+=(-include test/HostedHeroBeamPin.hpp); fi
    objdir="build/unit-tests/recal-$robot"
    rm -rf "$objdir"
    mkdir -p "$objdir"
    robot_sources=()
    for source in "${sources[@]}"; do
        if [[ "$source" == */HeroIndexerSubsystem.cpp && "$robot" != HERO ]]; then continue; fi
        robot_sources+=("$source")
    done
    printf '%s\n' "${robot_sources[@]}" test/ImuRecalResumeTest.cpp test/YawZeroTest.cpp | xargs -P "${JOBS:-2}" -I{} bash -c '
        source=$1; objdir=$2; shift 2
        "$@" -c "$source" -o "$objdir/${source//\//_}.o"' _ {} "$objdir" \
        "${CXX:-g++}" -std=c++20 -Wall -Wextra -Werror -funsigned-char -funsigned-bitfields \
        "${robot_flags[@]}" -DPLATFORM_HOSTED -DMCB_HOSTED "${can_health_flags[@]}" \
        -I. -Isrc -Itaproot/src -Itaproot/sim-modm/hosted-linux/modm/src -Itaproot/modm/src \
        -Itaproot/modm/ext/cmsis/dsp -Itaproot/modm/ext/cmsis/core
    "${CXX:-g++}" "$objdir"/*.o build/sim/scons-release/libtaproot.a \
        build/sim/scons-release/modm/libmodm.a -lgtest_main -lgtest -pthread -o "$objdir/tests"
    echo "Per-robot controls: $robot"
    "$objdir/tests"
done

python3 ../tools/test_hosted_handshake.py
