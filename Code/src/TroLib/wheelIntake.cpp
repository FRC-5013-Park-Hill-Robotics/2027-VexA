#include "wheelIntake.h"

#include "constants.h"

using namespace TroLib;

wheelIntake::wheelIntake(std::uint8_t port)
: wheelIntakeMotor(port, wheel_intake_const::gearset, wheel_intake_const::units)
{

}

void wheelIntake::intake(double speed)
{
    std::clamp(speed, -1.0, 1.0);
    wheelIntakeMotor.move_velocity(speed * wheel_intake_const::speed);
}

void wheelIntake::stop()
{
    wheelIntakeMotor.move_velocity(0);
}