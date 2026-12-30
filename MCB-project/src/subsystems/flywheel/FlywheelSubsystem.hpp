#pragma once
#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/motor/servo.hpp"
#include "tap/control/subsystem.hpp"

#include "FlywheelSubsystemConstants.hpp"
#include "subsystems/jetson/JetsonSubsystemConstants.hpp"
#include "util/MuzzleSpeedTrim.hpp"
#include "drivers.hpp"

namespace subsystems
{

static tap::arch::PeriodicMilliTimer shooterControllerTimer(2);
static tap::arch::PeriodicMilliTimer secondTimer(100);
class FlywheelSubsystem : public tap::control::Subsystem
{
public:

private:
src::Drivers* drivers;

tap::motor::DjiMotor* motorFlywheel1;
tap::motor::DjiMotor* motorFlywheel2;

tap::algorithms::SmoothPid flywheelPIDController1{PID_CONF_FLYWHEEL};
tap::algorithms::SmoothPid flywheelPIDController2{PID_CONF_FLYWHEEL};

int32_t flyWheel1Voltage = 0;
int32_t flyWheel2Voltage = 0;

int targetMotorRPM;
src::MuzzleSpeedTrim muzzleTrim{{initialShotVelocity, MUZZLE_TRIM_MIN_SCALE, MUZZLE_TRIM_MAX_SCALE,
                                  MUZZLE_TRIM_ALPHA, 0.5f * initialShotVelocity, 1.6f * initialShotVelocity}};
int startupCounter; // holds the flywheels off just after the remote connects, against a random spin-up

bool robotDisabled = false;

public:
    FlywheelSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* flywheel1, tap::motor::DjiMotor* flywheel2);

    ~FlywheelSubsystem() {}

    void initialize();

    void refresh() override;

    void setTargetVelocity(int targetMotorRPM);
    void setShotVelocity();
    int getShotRpm() const;
    // m/s; initialShotVelocity until the referee reports a shot
    float getPredictedMuzzleSpeed() const { return muzzleTrim.predictedMps(); }
    const src::MuzzleSpeedTrim& getMuzzleTrim() const { return muzzleTrim; }
    void stopMotors();

    float getShootingVelocity();

    private:
    };
}  // namespace subsystems
