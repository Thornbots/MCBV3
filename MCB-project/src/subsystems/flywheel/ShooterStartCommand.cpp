#include "ShooterStartCommand.hpp"
#include "subsystems/flywheel/FlywheelSubsystemConstants.hpp"

namespace commands
{

void ShooterStartCommand::initialize() {  }
void ShooterStartCommand::execute()
{
    flywheel->setShotVelocity();
}

void ShooterStartCommand::end(bool) {}

bool ShooterStartCommand::isFinished(void) const { return !drivers->remote.isConnected(); }
}  // namespace commands