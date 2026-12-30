# MCBV3

Rose-Hulman Robomasters' (ThornBots) firmware for the robot main control board (RoboMaster
Type C, STM32F407). It is command-based C++ on Taproot. One source tree builds the `sentry`,
`infantry` (standard), `hero` and `engineer`.

## Getting Started

First, **make sure Taproot is properly installed**. The links page of our
[software portal](https://thornbots-software.web.app) shows how.

Clone the repository:

```
git clone --recursive git@github.com:Thornbots/MCBV3.git
```

If you use the Docker container, or have already cloned it, run this instead:

```
git submodule update --init --recursive
```

Then install `pipenv` and the build tools:

```
pip3 install pipenv
cd MCBV3/MCB-project/
pipenv install
```

## Writing and Flashing Code

Our code is in `MCB-project/src/`. Build and flash from `MCBV3/MCB-project`, inside the pipenv
shell (start it again in every new terminal):

```
cd MCBV3/MCB-project/
pipenv shell
scons run robot=<ROBOT_TYPE> sysid=<SYSID_TYPE>
```

`scons run` builds, then flashes with `openocd`. `scons build` takes the same arguments and only
builds. **Always pass `robot=`:** without it the build warns and makes `engineer`, which is not
calibrated. To flash an ELF without the build tools, see
[isolated-deploy](isolated-deploy/README.md).

### System identification

`sysid` builds firmware that drives one motor group with a test signal, so its voltage and
velocity can be recorded over SWD (for example in Ozone) and fitted. **Never use these builds
in a match.** Any other mode, or a mode the robot has no motor for, stops the build.

| `sysid=` | Robots | Shaken | Held at zero | Read over SWD |
| --- | --- | --- | --- | --- |
| `none` (default) | all | nothing: normal firmware | | |
| `dt` | all | wheels, a slow current ramp, in manual drive | yaw, pitch, odometry motor | `current`, `motor1Vel` to `motor4Vel` |
| `yaw` | all | yaw motor, random every 1 ms, while a look command runs | wheels in manual drive | `voltage`, `velocity` |
| `odo` | sentry | odometry pod motor, random every 1 ms, once the right switch selects a drive mode | wheels | `voltageOdo`, `velocityOdo` |

In `odo` the pods turn at random, so POSE and the navigation position are wrong; the wheels
get no current in any drive mode. `voltageOdo` is the raw motor command, at most ±18000, and
`velocityOdo` the pod mount's world yaw rate in rad/s. A new mode needs a row here:
`tools/test_sysid_modes.py` checks this table.

### VS Code dev container

Linux hosts only. Open it from the Isaac ROS workspace's `firmware/MCBV3` submodule; standalone
clones are not supported. `Ctrl+Shift+B` runs `scons run` for the robot selected as the C/C++
configuration in the status bar. Plug the debug probe in before flashing.

Install the probe's udev rule on the host once, or OpenOCD reports
`unable to open CMSIS-DAP device`:

```bash
sudo install -m 644 .devcontainer/60-cmsis-dap.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```

## Operating a robot

**Power-on.** The board waits 3 s, then until the remote is off, before it starts the motors'
CAN bus. This stops a live controller from moving the robot at power-on. The red LED means it is
waiting for the remote to be off. The blue LED then means the IMU is calibrating: keep the robot still
until it goes out.

**Flywheels.** While a game is running, only turning the remote off stops them. Otherwise unjamming (dial
or `Z`) also stops them.

### Yaw zero on hero and standard

Only the sentry can measure its head angle. Hero and standard count yaw motor turns from
wherever the head points when the yaw motor and remote are first both online after the MCB
boots, so **point the head straight ahead before turning the remote on**. Drive directions, the
follow and peek headings, the chassis indicator, the peeking lines, the hit ring and the hit
bearing sent to the Jetson all use that zero.

The count is kept through remote and yaw motor dropouts. To set a new zero, restart the MCB with
the head straight; turning the remote off and on does not. If the head turns while the yaw motor
has no power, the angle is right for up to half a rotor turn (4.2°) and otherwise off by whole
rotor turns (8.3° each). The head itself is held on the IMU, so this angle never moves it.

### IMU recalibration from the controller

On the hero, standard and sentry, put the left switch down (offset joystick look) and hold the
right stick down past `PITCH_RECAL_THRESHOLD` for `RECAL_HOLD_TIME` (both in
`GimbalSubsystemConstants.hpp`; 3 s). The robot stops for 6 s, recalibrates, then resumes the look
and the controller or keyboard drive in use before; a controller drive resumes as
`drivetrainFollowJoystick`. Leaving offset look cancels an unfinished hold, and one hold
recalibrates once.

From the keyboard:

- `Ctrl+R`, in the referee's prematch or setup stage, schedules one for when less than 15 s remain in
  setup or initialization. `R` alone cancels it. The operator screen shows the state.
- `Ctrl+Shift+R` starts one now.

Leaving the remote off for 3 minutes also starts one. Stay clear: the robot may move when it
resumes.

### MCB Mapping Machine (sentry)

MMM drives the robot slowly to map a field. The operator's steps are in the
[Notion mapping doc](https://app.notion.com/p/fff357611caa4131b216742bb7c6e048), the Jetson side in
[thornbots_pkg](../../thornbots_pkg/README.md#mcb-mapping-machine), and the handshake and state
changes in the [PING contract](../../ros2_dji_serial_bridge/UART_PROTOCOL.md#ping-id5--mcb-mapping-machine-and-link-check).

- **Start:** left switch down, hold the right stick up past `PITCH_MAPPING_THRESHOLD` for
  `MAPPING_HOLD_TIME` (5 s).
- **Save:** release, then the same hold. One save per hold, and only in Ready or Mapping.
- **Leave:** only by restarting the firmware. No input leaves MMM.

| State | Drive | Signal |
| --- | --- | --- |
| Setup | stopped | |
| Ready (at the start pose) | manual | steady green, one 100 ms, 1000 Hz beep per second |
| Mapping | manual | |
| Done | stopped | |
| OdomFault | stopped | steady red |

Manual drive is chassis-relative: left stick translates, right stick turns. It is capped at 0.4 m/s
and 0.5 rad/s (`MappingDrive.hpp`), with no boost. In every state the flywheels and indexer are
off, including homing, pitch is level, the head faces the chassis front and the pods point forward.
Turning the remote off still stops every motor.

A save in Ready goes to Done, but Done does not prove the map is stored: the Jetson saves in the
background and returns the robot to Mapping if that fails. Pod reads older than 500 ms put any
state into OdomFault until restart, even if the reads recover.

### Automatic indexer recovery

Automatic aiming idles its indexer while the referee allows shooting and stops it while shooting
is forbidden. This clears the stop left by calibration or pre-game setup; without it the firmware
counts shots while the indexer stays still. Heat, power, projectile-presence and shot-spacing
checks still decide each shot. Manual aiming does not take the indexer over.

The sentry's indexer homes by turning backwards onto a stop, once the remote is on. It finishes after
100 consecutive ticks of high torque, or gives up after `HOMING_TIMEOUT` (8 s), probably because the
hopper is empty. It homes again when the indexer regains power. Infantry has homing turned off, by the
last argument of `SingleIndexerSubsystem` in its control class.

## Calibration and tuning

### Pitch zero

Hold the head flat, read `SetPitchOffsettoEXACTLYthisNumberWhenTheHeadisHeldFlat` in
`GimbalSubsystem` over SWD (rad), and set the robot's `PITCH_OFFSET` in
`GimbalSubsystemConstants.hpp` to it.

### Muzzle speed trim

The referee reports each shot's speed. `MuzzleSpeedTrim` averages it and scales the flywheel RPM so
the next shot leaves at `initialShotVelocity`. It can lower the RPM to 70% but raise it only 5%
above `FLYWHEEL_MOTOR_MAX_RPM`, ignores shots outside 0.5–1.6 times the target, and restarts at
each boot.

**The first shot is not trimmed, and the ARCC limit is 25 m/s.** Set `FLYWHEEL_MOTOR_MAX_RPM` to
give about `initialShotVelocity` untrimmed.

### Shot pitch bias

Correct a miss that changes with range through `SHOT_PITCH_DOWN_BIAS`
(`subsystems/ui/Projections.hpp`), never by moving the pivot or barrel offsets, which come from
CAD. Shoot at two ranges `r1 < r2`. If shots land high by `h1` and `h2`, lower the bias by
`(h2 - h1) / (r2 - r1)`; low shots need it raised.

The bias also absorbs any steady gap between the pitch setpoint and the head, so refit it after
changing pitch gains. The sentry's value was calculated for its present gains, not shot.
`ControlSimTest` fails if a gain change brings back head sag.

### Control sim

`tools/test_control_sim.sh` closes the sentry's gimbal loop on a computer: the shipped
`YawController`, `PitchController` and `BaseTilt` drive a model of the head at 1 kHz. CI fails if a
gain change breaks a limit in [`ControlSimTest.cpp`](MCB-project/test/ControlSimTest.cpp). Gains
that shook the real robot must also fail, which shows the check works. It does not model aiming,
driving, the hopper or the projectile.

```bash
tools/test_control_sim.sh                        # the limits (needs GoogleTest)
tools/test_control_sim.sh report                 # every number, for each tuning
tools/test_control_sim.sh fit 11 400000 1500000  # search for plants again (minutes)
```

`CONTROL_SIM_THREADS` sets the threads for `report` and `fit` (default 2). To compare gains, add a
`LoopConfig` to [`Configs.hpp`](MCB-project/test/control/Configs.hpp).

Nobody has measured the gear play, friction or inertias. So the limits use the worst of 24 models
([`FittedPlants.hpp`](MCB-project/test/control/FittedPlants.hpp)) that all reproduce the robot's
recordings ([`RobotData.hpp`](MCB-project/test/control/RobotData.hpp)), each with a full and a light
hopper. Measuring the yaw play would narrow them most. A better CAD export replaces
[`SentryParameters.hpp`](MCB-project/test/control/SentryParameters.hpp).

Why the sentry gains are what they are:

- The gyro sits on the head, past the gear play, so gyro feedback alone shakes the head. `TWIST_*`
  feeds back part of the motor's own rate; `TWIST_MAX` caps what a sawtooth spin reset leaks in.
- Friction can park the head off target; yaw `KIV` corrects it.
- Pitch `KF` is the current that carries the nose-heavy head.

### Engineer

`robot=engineer` is not calibrated: the indexer homing offset and power-limiter torque scaling are
missing. Measure them before using it or adding it to CI. It runs `InfantryControl` on
`InfantryHardware`; `EngineerHardware.hpp` only lists legacy assignments. `ArmCadTravel.hpp` holds
CAD joint limits, not actuator limits: calibrate motor mapping, homing and soft limits before
using it to move the arm.

## Continuous integration

GitHub Actions runs on pushes to `main` and pull requests into it, not on `nightly`. It compiles
`infantry`, `hero` and `sentry` in every [sysid mode](#system-identification), uploads the ELFs, and
runs the tests below plus a UART test against a pinned `Thornbots/sim` fixture. It never flashes a
board. For `nightly`, run these first
([workspace policy](../../docs/CI.md#local-checks-for-prs-into-nightly)), with GCC 14 and GoogleTest:

```bash
CXX=g++-14 tools/test_cpp.sh
CXX=g++-14 tools/test_control_sim.sh
(cd MCB-project && scons build-sim robot=sentry profile=release compiler-suffix=-14 -j4)
CXX=g++-14 tools/test_hosted_cpp.sh   # links the objects build-sim made
```

When the wire protocol changes, update the fixture revision in `.github/workflows/firmware.yml`.
Don't use `scons run-tests`: it also builds Taproot's own tests, which need GoogleMock.

To time the planner on a computer (not a prediction of Type C time):

```bash
g++-14 -O3 -std=c++17 -Wall -Wextra -Werror -IMCB-project/src tools/bench_aim.cpp \
  MCB-project/src/subsystems/jetson/AimPlanner.cpp -o <out>
```

## Driving and aiming

### Aim and navigation odometry

The firmware keeps two positions:

- **Aim** (`getAimX/getAimY`): raw pod odometry, field-aligned, starting at `(0, 0)`. POSE and aiming
  use it. It never jumps.
- **Navigation** (`getX/getY`): aim plus an offset that each RELOCALIZE replaces. Autonomous driving
  uses it.

Both teams boot facing `π/2`; team selection changes neither position. POSE adds this heading to the
IMU yaw, advanced by the 8 ms IMU latency to match the frame's stamp. Aiming and driving remove it
when they turn field targets into local commands. The
[UART protocol](../../ros2_dji_serial_bridge/UART_PROTOCOL.md#message-types) owns frames and payloads.

With the right switch up, `AutoDriveCommand` follows the NAV_GOALs from
[nav_pkg](../../nav_pkg/README.md). It does not move until the first valid RELOCALIZE, and needs a
goal received after it. It translates only with the chassis squared to a field quarter turn, because
the 0.84 m spin sweep nearly fills the
[Starting Zone doorway](../../docs/rules/season2-geometry.md), and spins only on the goal. It cuts
corners by following a point ahead on the new leg. In the 3v3 countdown it spins in place.

Sentry POSE `odom_status` is 2 (`ODOM_I2C_DEAD`) until the first good Pico read and whenever the last
one is 500 ms old or more, otherwise 0. It cannot see a Pico that answers with frozen values. To
check a board, halt it twice over SWD, a second apart, and compare
`drivers.i2c.odom.lastSuccessMs`: it advances while reads complete. The buzzer's stale-pod alarm is
off by default until this is confirmed on the robot
([#166](https://github.com/Thornbots/MCBV3/issues/166)); `setFaultAlarm(true)` turns it on.

### NAV_GOAL timeout

Once it has a goal, `AutoDriveCommand` keeps driving to it even if NAV_GOALs stop, for example
because the Jetson died. `NAV_GOAL_TIMEOUT_MS` in
[`AutoDriveCommand.hpp`](MCB-project/src/subsystems/jetson/AutoDriveCommand.hpp) makes it hold
position once no goal has arrived for that long, and drive on at the next one. It still squares up,
and a robot spinning at its goal keeps spinning. The default, 0, is off until it has run on a robot.

1000 ms is the suggested value: ten lost goals in a row, but no longer than a bridge port
reopening (at least 1 s) or a `waypoint_nav` restart (2 s). With it on, a robot shoved off its route during such
a restart stays put, while [restarting mid-game](../../nav_pkg/README.md#restarting-mid-game) relies
on it finishing the leg.

### Infantry drivetrain odometry (experimental)

[`DrivetrainOdometry.hpp`](MCB-project/src/subsystems/odometry/DrivetrainOdometry.hpp) integrates
infantry wheel speeds, but it is wrong: it reads 0 when the robot translates, counts spin as travel,
and ignores the gear ratio, and its wheel radius is a 1 m placeholder. POSE, aim and driving do not
use it, and infantry `odom_status` stays 2. Its UI panel, `OdometryDebugging`, never registers its
graphics, so nothing is drawn.

### Sentry sawtooth spin

`SAWTOOTH_SPIN` in [`SentryControl.hpp`](MCB-project/src/robots/sentry/SentryControl.hpp) makes every
sentry spin (manual, countdown and at a waypoint) ramp from `minSpeedRadS` to `maxSpeedRadS` over each
`cycleTimeMs`, then drop back. Set `enabled` to `true` and reflash. Equal speeds give a constant rate;
the build rejects values above the manual spin speed.

### Chassis power limit

`DrivetrainSubsystem` follows the referee's live chassis limit. Sentry limits are from the
[Season 2 Events Manual V1.0](https://files.arc-robotics.org/rules/2027/v1.0/2027_ARCC_Events_Manual.pdf):

| Situation | Sentry limit |
| --- | --- |
| 3v3, referee initialization and countdown | Live limit, at most 80 W (Table 3-4) |
| 3v3, any other stage | Live limit |
| Sentry Tournament or any other game type | Live limit at every stage; 120 W expected (Table 5-2) |
| Live limit is 0 W, or never received | 80 W |
| No robot status for 1 s | Last limit, at most 80 W |

ARC has not published which game type the Sentry Tournament sends, so no code selects 120 W. If the
referee reports it as 3v3, the sentry is held to 80 W until the game starts.

The manual drive boost adds 20 W only while the 60 J buffer is above 30 J, and 10 W comes off at 15 J
or less. `AutoDriveCommand` never boosts and drops 10 W at 10 J or less.

### Base tilt

The sentry's yaw link pitches with the chassis on its suspension, by degrees when it brakes. The
pitch encoder cannot see that. `BaseTilt` measures it with the yaw-link gyro, and `getAimPitch()` adds
it, as hero and infantry add IMU roll. The fire gate and POSE `head_pitch` use this pitch, which is
relative to the level `root` frame. The estimate leaks to zero over 2 s, so gyro drift fades out.

`BaseTilt` also learns how much of a head turn leaks into the tilt axes. The first brisk 90° turn after
boot teaches it most of that; before then a turn can look like a few degrees of tilt.

**Chicken mode** (`PITCH_HOLDS_WORLD`, on for every robot): pitch setpoints are world pitch, and the
gimbal moves against the tilt to hold them. To turn it off on the sentry, set `PITCH_HOLDS_WORLD` to
`false` in the `SENTRY` block of
[`GimbalSubsystemConstants.hpp`](MCB-project/src/subsystems/gimbal/GimbalSubsystemConstants.hpp) and
reflash. The barrel then follows the chassis, while POSE and the fire gate still include the tilt. The
pitch gains suit both settings, and CI checks both.

On the sentry the held tilt also passes a 30 Hz low-pass and is limited:

| Case | What the head does |
| --- | --- |
| Gyro reading missing (not finite) | Counts as no motion; the held tilt fades over 2 s |
| Gyro stuck on one value | The same, after 50 ms |
| Tilt estimate too large | Corrects at most 5° |
| IMU axes 90° off | About the same as chicken mode off |
| IMU sign reversed | Doubles the braking error, up to about 10° in the control sim, without shaking |
| Joint limit | Setpoint and joint both stay within 5° up and 20° down, so aiming up while the chassis dips nose-down can run out of travel |

A dead IMU also takes away yaw feedback. The robot board's IMU axes are not verified
([ROBOT_TESTS](../../docs/ROBOT_TESTS.md#consolidated-hardware-checks)).

### MCBV3 aiming planner

<a id="target-handoff-redesign"></a>
The Jetson chooses the target and sends its motion model; the
[TARGET_STATE contract](../../ros2_dji_serial_bridge/UART_PROTOCOL.md#target_state-id7--tracked-enemy-armor-model)
owns assignment, clearing and expiry. `AutoAimAndFireCommand` owns aim, panel choice and shot timing:

| State | Gimbal | Firing |
| --- | --- | --- |
| Waiting for target | Idle CV_TARGET looks, permitted hit turns, then patrol | Never |
| Tracking and shooting | Replans every 5 ms, advancing the setpoint at the planned rates each 1 ms tick | When the shot window is open **and** the predicted impact is on the panel |

A clear, link expiry or track change cancels an unissued shot. A shot already at the indexer cannot be
recalled. A new track id also resets panel choice and spin state; a refresh of the same track keeps
them.

**Aim.** Below `SHOT_GATING_RAD_S` the barrel follows the facing panel. Above it, the barrel holds the
line where panels cross the front and fires at a predicted crossing. The plan solves the drag
trajectory and the moving panel together. If either solve fails, there is no shot.

**Fire gate.** Every tick it extrapolates the *measured* yaw and pitch by the firing latency, flies the
shot, and intersects it with the moving panel's plane. The shot must land inside the full 135 × 125 mm
plate, measured along its surface with its 15° tilt. The lit strip does not matter, there is no inset,
and a travel-limited head may still fire if the shot would hit. Heat, referee, indexer and remote
interlocks always apply.

<a id="chase-jump-hold"></a>
**Chase-mode jump hold (sentry).** When a same-track update moves a non-spinning plan's aim point more
than `jump_hold_m` (10 mm), no shot is requested for `jump_hold_s` (60 ms): the head is still moving to
the new plan, and shots then mostly miss. It costs fire rate while driving. Infantry and hero keep it
off (0). The window should be the robot's own gimbal settling time, which is not measured yet
([B-jump-hold](../../docs/ROBOT_TESTS.md#moving-aim)).

**Time budget on the board (not yet measured).** A replan may take 0.3 ms (50400 cycles at 168 MHz), a
panel handoff 0.5 ms (84000) and a gate check 0.15 ms (25200), with no missed 1 ms control tick. Build
with `aim-timing=true` and read `aim::aim_timing` over SWD: it keeps calls, maximum cycles and counts
over 1 ms. Hosted and Renode timing cannot answer this.

<a id="controller-integration"></a>
**Barrel offset.** Aiming turns the barrel's line, not the yaw axis, through the target.
`OFFSET_X_PITCH_PIVOT_TO_BARREL` is that sideways offset.

### UART receive mailboxes

`JetsonSubsystem::receiveMessage` keeps one newest-value mailbox each for NAV_GOAL, CV_TARGET and
RELOCALIZE, so a frame only replaces an unread frame of its own type. Wrong-size payloads are dropped.
An unread NAV_GOAL is dropped after 500 ms and a CV_TARGET after 200 ms, so a command scheduled later
never acts on an old one. RELOCALIZE has no age limit. TARGET_STATE has separate mailboxes for clears
and assignments, so a clear is never lost to the assignment after it.

## Debugging over UART

### Opaque debug blobs

`JetsonSubsystem::sendDebug(data, length)` sends 0–128 raw bytes to the Jetson, which records them
undecoded. It copies the data and returns at once. It returns false for oversize input, a null pointer
with nonzero length, or while the single pending slot is full. Call it from the main loop only, never
from an ISR. Delivery is not guaranteed. The
[wire contract](../../ros2_dji_serial_bridge/UART_PROTOCOL.md#debug-id6--opaque-firmware-debug) owns
latency and scheduling.

In the hosted build, `MCB_DEBUG_TEST_FLOOD=1` sends 128 known bytes every simulated 1 ms step
(`00 a5 ff 25`, then `04` to `7f`).

### Optional CAN bus health (layout v1)

A diagnostic build that reports CAN load about once a second as a 103-byte DEBUG payload:

```bash
scons run robot=sentry can-bus-health=true    # also infantry, hero and build-sim
```

Reflash a normal build before a match. To test a hosted build made with it, run
`MCB_CAN_BUS_HEALTH=1 CXX=g++-14 tools/test_hosted_cpp.sh`.

Decode a bag in a ROS terminal with the bridge messages installed, or hex with plain Python:

```bash
python3 tools/decode_can_health.py --bag /path/to/bag    # --topic, default /dji_serial_bridge/debug
python3 tools/decode_can_health.py --hex '01 ...'
```

`--command-frames CAN1,CAN2` (command frames each bus sends per 1 ms cycle, e.g. `2,1`; one frame
commands up to four motors) adds an estimated load range at 1 Mbit/s. It is a lower bound: other
nodes, errors, retransmissions and feedback IDs above 8 are not counted. A SocketCAN `canbusload` tap
measures the real load.

Reading it:

- Each configured motor should send 1000 feedback frames/s. Zero can also mean an ID the robot does
  not use.
- **Saturation:** not-ready cycles rise and the highest IDs starve first, with a clean ESR. The sentry's
  yaw motor (CAN1, ID 7) has the lowest priority on its bus.
- **Electrical fault:** TEC or REC rises, or LEC is nonzero. LEC is the last error code, not a count.
- Not-ready means a mailbox was full just before sending. It is not an exact count of skipped commands.

All integers are unsigned little-endian, with no padding:

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0 | 1 | Layout version, 1 |
| 1 | 4 | Window sequence from 0; also advances for dropped windows |
| 5 | 4 | Actual window length, ms |
| 9 | 4 | Number of sampled 1 ms command cycles |
| 13 | 45 | CAN1 record |
| 58 | 45 | CAN2 record |

Each bus record, from its start:

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0 | 4 | Cycles with `isReadyToSend(bus) == false` |
| 4 | 4 | `sendMessage` failures; always 0, since Taproot does not expose them |
| 8 | 32 | Eight uint32 feedback counts, motor IDs 1–8 (0x201–0x208) |
| 40 | 4 | bxCAN ESR at window close |
| 44 | 1 | Validity: bit 0 ESR (clear on hosted), bit 1 send failures (always clear) |

ESR: EWGF bit 0, EPVF bit 1, BOFF bit 2, LEC bits 4–6, TEC bits 16–23, REC bits 24–31
([RM0090](https://www.st.com/resource/en/reference_manual/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)).

## GCC compatibility

Board builds use ARM GCC 13 (Ubuntu 24.04), hosted builds GCC 14. Warnings are errors. A hosted build
uses the system GCC unless you pass `compiler-suffix=-14`.

### Hosted hardware fixture

`build-sim` runs the sentry's real controls on a computer against fake hardware, for tests and the
[sim MCB emulator](../../sim/README.md#mcb-emulator). It reads sensors and writes motor commands over
stdin/stdout in 1 ms steps, and speaks the normal UART format on a pseudo-terminal (`MCB_UART_FD`).
`src/hosted/` is never compiled into board firmware.

It skips board boot and calibration and says nothing about STM32 timing. Sim's
[Type C backend](../../sim/README.md#type-c-board-execution-with-renode) runs the board ELF instead.

`MCB_MMM_CONTROL_FD` opens a private test channel (`src/hosted/mapping_control.hpp`) that starts and
saves MMM, moves the joysticks, and returns state, timing and navigation position. It needs a matching
sim checkout.

## Constraints

- **Firmware and Jetson packages:** flash and deploy matching versions together. Payload sizes don't
  change with meaning, so a mismatch is not detected.
- **`I2cTimeouts.hpp`:** keep the sentry's Pico and encoder deadlines above 280 ms. They share I2C2, a
  missed deadline resets the bus, and 10 ms aborts every Pico read, leaving `odom_status` at 2.
- **`POD_STALE_MS`:** don't lower it toward 50 ms. Pico values arrive about every 260 ms, so healthy
  pods would read as stale.
- **`main.cpp` power-on guard:** keep the wait for the remote to be off. A live controller can otherwise
  move the robot at power-on.
- **`terminalSerial`:** never initialize it. It uses the Jetson's UART.
- **Sentry pitch `KPV` and `KIV`:** don't raise `KPV` or add `KIV`. Some fitted models lose too much
  stability margin.
- **`PITCH_OFFSET` and pitch travel:** the encoder reads one motor turn, so pitch is known only modulo
  `2π / PITCH_RATIO`. Physical travel must stay within half of that around zero, or the head can boot a
  whole turn off. Hero's `MAX_PITCH_UP` is 55°, but its head stops mechanically at 45°, its half turn.
- **`FIRING_LATENCY_TIME`:** the plan describes muzzle exit, so the controller subtracts the latency from
  the setpoint and the gate adds it to the measurement. Removing either one aims early or late.
- **Planned pitch:** keep it unclamped and clamp only the motor command. The fire gate predicts the impact
  from measured motion, not from the commanded angle.
- **Drivetrain stop:** the stop command cuts wheel current, and centred sticks hold zero wheel velocity.
  Neither holds a position, so the robot can be pushed.
- **sysid random generators:** build them in place with `std::mt19937::default_seed`. Assigning a
  temporary in a global constructor overflows the 3 KiB startup stack, and the board has no entropy
  source.
- **`platform/newlib_syscalls.cpp`:** keep the hooks. Without them newlib links fallbacks whose warnings
  fail the build.
- **Generated Taproot/modm copies:** they carry local fixes that regenerating would lose: iterator traits
  instead of `std::iterator`, `delay_us`, guarded peripheral clock writes, erase/remove for null command
  mappings, and the shared DJI UART baud constant. Reapply them. Hosted tests cover only some.
