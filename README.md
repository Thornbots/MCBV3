# MCBV3

ThornBots firmware for the RoboMaster Type C board (STM32F407): command-based C++ on Taproot, for
`sentry`, `infantry` (standard), `hero` and `engineer`.

## Writing and Flashing Code

Install Taproot first (links page of the [software portal](https://thornbots-software.web.app)).

```
git clone --recursive git@github.com:Thornbots/MCBV3.git   # in the container: git submodule update --init --recursive
pip3 install pipenv
cd MCBV3/MCB-project/ && pipenv install
pipenv shell                                  # in every new terminal
scons run robot=<ROBOT_TYPE> sysid=<SYSID_TYPE>
```

`scons run` builds and flashes with `openocd`; `scons build` only builds. **Always pass `robot=`:**
the default is the uncalibrated `engineer`. Without build tools, use [isolated-deploy](isolated-deploy/README.md).

### System identification

`sysid` drives one motor group with a test signal; record voltage and velocity over SWD.
**Never use these builds in a match.**

| `sysid=` | Shaken |
| --- | --- |
| `none` | nothing: normal firmware |
| `dt` | wheels, slow current ramp |
| `yaw` | yaw motor, random, while a look command runs |
| `odo` | sentry pod motor, random, once the right switch selects a drive mode; wheels get no current, positions are wrong |

`tools/test_sysid_modes.py` checks this table against the build.

### VS Code dev container

Linux only, from the workspace's `firmware/MCBV3`. `Ctrl+Shift+B` flashes the robot chosen as C/C++
configuration. Install the probe's udev rule once, or OpenOCD reports `unable to open CMSIS-DAP device`:

```bash
sudo install -m 644 .devcontainer/60-cmsis-dap.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```

## Operating a robot

- **Power-on:** the board waits 3 s, then until the remote is off (red LED), before starting the
  motors' CAN bus. Blue LED: IMU calibrating; keep the robot still.
- **Stopping:** remote off stops every motor. During a game only that stops the flywheels; otherwise
  unjamming (dial or `Z`) also does. The drivetrain stop holds no position: the robot can be pushed.
- <a id="nav_goal-timeout"></a>**Lost Jetson:** `AutoDriveCommand` keeps driving to its last goal.
  `NAV_GOAL_TIMEOUT_MS` (0, off; 1000 suggested, untested on a robot) makes it hold instead.
- <a id="chassis-power-limit"></a>**Power:** `DrivetrainSubsystem` follows the referee's live chassis
  limit. The sentry caps it at 80 W in 3v3 initialization and countdown, when it is 0 W or missing, and
  after 1 s without robot status; nothing selects the Sentry Tournament's 120 W. Boost adds 20 W above
  30 J of buffer; 10 W comes off at 15 J or less (10 J in auto drive).
- **Unused mapping mode (sentry):** left switch down with the right stick held up for 5 s enters it: drive stops or
  slows, firing is off, and only an MCB restart leaves it. Don't hold that input.

### Yaw zero on hero and standard

Yaw zero is where the head points when yaw motor and remote are first both online after boot: **point
the head straight before turning the remote on.** Driving, UI and the Jetson hit bearing use it. Only
an MCB restart resets it. Turning the unpowered head can shift it by whole rotor turns (8.3°).

### IMU recalibration from the controller

Hero, standard and sentry. **Stay clear: the robot may move when it resumes.**

- **Controller:** left switch down (offset look), hold the right stick down past
  `PITCH_RECAL_THRESHOLD` for `RECAL_HOLD_TIME` (3 s). The robot stops for 6 s, recalibrates, then
  resumes the previous look and drive (a controller drive as `drivetrainFollowJoystick`). Leaving
  offset look cancels an unfinished hold; one hold recalibrates once.
- **Keyboard:** in prematch, `Ctrl+R` schedules one for under 15 s left in setup or initialization;
  `R` cancels. `Ctrl+Shift+R` starts one now. The operator screen shows the state.
- **Automatic:** every 3 minutes the remote stays off.

## Calibration and tuning

- **Pitch zero:** hold the head flat, read `SetPitchOffsettoEXACTLYthisNumberWhenTheHeadisHeldFlat`
  (`GimbalSubsystem`, SWD, rad) and set the robot's `PITCH_OFFSET` to it.
- <a id="muzzle-speed-trim"></a>**Muzzle speed:** `MuzzleSpeedTrim` scales flywheel RPM from referee
  shot speeds toward `initialShotVelocity`, 70–105% of `FLYWHEEL_MOTOR_MAX_RPM`, reset each boot.
  **The first shot is untrimmed; the ARCC limit is 25 m/s.** Set `FLYWHEEL_MOTOR_MAX_RPM` to give
  about `initialShotVelocity` untrimmed.
- **Shot pitch bias:** fix range-dependent misses with `SHOT_PITCH_DOWN_BIAS`, never the CAD pivot or
  barrel offsets. Landing high by `h1`, `h2` at ranges `r1 < r2`: lower it by `(h2 - h1) / (r2 - r1)`.
  Refit after pitch gain changes.
- **Engineer:** indexer homing offset and power-limiter torque scaling are unmeasured. `ArmCadTravel.hpp`
  holds CAD limits, not actuator limits: calibrate mapping, homing and soft limits before moving the arm.

## Continuous integration

CI builds `infantry`, `hero` and `sentry` in every [sysid mode](#system-identification) on `main`
pushes and PRs and runs these tests, plus a UART test against a pinned `Thornbots/sim` fixture (bump it
in `.github/workflows/firmware.yml` when the protocol changes). For `nightly`, run them yourself
([policy](../../docs/CI.md#local-checks-for-prs-into-nightly)) with GCC 14 and GoogleTest:

```bash
CXX=g++-14 tools/test_cpp.sh
CXX=g++-14 tools/test_control_sim.sh   # control sim: gain limits in MCB-project/test/ControlSimTest.cpp
(cd MCB-project && scons build-sim robot=sentry profile=release compiler-suffix=-14 -j4)
CXX=g++-14 tools/test_hosted_cpp.sh    # links the objects build-sim made
```

<a id="control-sim"></a>Not `scons run-tests`: it needs GoogleMock. Warnings are errors.

## Features

- <a id="aim-and-navigation-odometry"></a>**Odometry:** aim position (`getAimX/Y`) never jumps;
  navigation (`getX/Y`) adds the RELOCALIZE offset ([frames](../../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types)).
- <a id="base-tilt"></a>**Base tilt:** sentry pitch travel is 5° up, 20° down; compensation is limited to 5°.
  `PITCH_HOLDS_WORLD=false` stops the compensation, not the tilt used by POSE and the fire gate. The IMU axes
  are unverified on the robot.
- <a id="mcbv3-aiming-planner"></a><a id="target-handoff-redesign"></a><a id="chase-jump-hold"></a>**Aiming:**
  the fire gate predicts impact from measured head motion, so a head at its travel limit can still fire. The
  sentry holds fire 60 ms after a same-track, non-spinning aim jump over 10 mm. **Missing referee data doesn't
  stop automatic fire:** waiting for IN_GAME applies only with live RMUL 3v3 data.
- <a id="sentry-sawtooth-spin"></a>**Sawtooth spin:** `SAWTOOTH_SPIN`, off.
- <a id="infantry-drivetrain-odometry-experimental"></a>**Infantry drivetrain odometry:** wrong, unused.
- <a id="optional-can-bus-health-layout-v1"></a>**CAN health:** `can-bus-health=true`; decode with
  `tools/decode_can_health.py`. Reflash a normal build before a match.

## Constraints

- **Firmware and Jetson packages:** deploy matching versions; a mismatch is not detected.
- **`main.cpp` power-on guard:** keep it, or a live controller can move the robot.
- **`I2cTimeouts.hpp`:** sentry Pico and encoder deadlines above 280 ms, or Pico reads abort.
- **`POD_STALE_MS`:** not toward 50 ms; Pico values arrive about every 260 ms.
- **`terminalSerial`:** never initialize it; it uses the Jetson's UART.
- **Sentry pitch:** don't raise `KPV` or add `KIV`; some fitted models lose stability margin.
- **`PITCH_OFFSET`:** travel must stay within ±π / `PITCH_RATIO` of zero, or the head boots a turn off.
- **`FIRING_LATENCY_TIME`:** controller subtracts it, fire gate adds it; removing either misaims.
- **Planned pitch:** clamp only the motor command, never the plan.
- <a id="opaque-debug-blobs"></a>**`sendDebug`:** main loop only, never an ISR.
- **sysid generators:** build `std::mt19937` in place; a temporary overflows the 3 KiB startup stack.
- **`platform/newlib_syscalls.cpp`:** keep the hooks; fallback warnings fail the build.
- **Generated Taproot/modm copies:** reapply local fixes after regenerating (iterator traits,
  `delay_us`, guarded clock writes, null command mappings, shared DJI UART baud).
