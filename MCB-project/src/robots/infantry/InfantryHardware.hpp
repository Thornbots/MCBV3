#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "util/TelemetryDjiMotor.hpp"
#include "tap/motor/servo.hpp"

#include "drivers.hpp"


#include "tap/algorithms/transforms/transform.hpp"

using namespace tap::motor;
using namespace tap::can;

namespace robots
{
class InfantryHardware
{
public:
    InfantryHardware(src::Drivers* drivers) : drivers(drivers) {
        drivers->i2c.encoder.setAngleInvertedTrue();
    }

    src::Drivers* drivers;
    Servo servo{drivers, tap::gpio::Pwm::C1,
        0.3f, // open; larger is counterclockwise
        0.193f, // closed
        0.01f};

    src::TelemetryDjiMotor flywheelMotor1{drivers, MotorId::MOTOR3, CanBus::CAN_BUS2, false, "Top Flywheel"};
    src::TelemetryDjiMotor flywheelMotor2{drivers, MotorId::MOTOR2, CanBus::CAN_BUS2, true, "Bottom Flywheel"};

    src::TelemetryDjiMotor yawMotor{drivers, MotorId::MOTOR7, CanBus::CAN_BUS1, false, "Yaw"};
    src::TelemetryDjiMotor pitchMotor{drivers, MotorId::MOTOR6, CanBus::CAN_BUS2, true, "Pitch"};

    src::TelemetryDjiMotor indexMotor{drivers, MotorId::MOTOR7, CanBus::CAN_BUS2, true, "Indexer"};

    src::TelemetryDjiMotor driveMotor1{drivers, MotorId::MOTOR1, CanBus::CAN_BUS1, false, "Motor 1"};
    src::TelemetryDjiMotor driveMotor2{drivers, MotorId::MOTOR2, CanBus::CAN_BUS1, false, "Motor 2"};
    src::TelemetryDjiMotor driveMotor3{drivers, MotorId::MOTOR3, CanBus::CAN_BUS1, false, "Motor 3"};
    src::TelemetryDjiMotor driveMotor4{drivers, MotorId::MOTOR4, CanBus::CAN_BUS1, false, "Motor 4"};


};

}  // namespace robots
