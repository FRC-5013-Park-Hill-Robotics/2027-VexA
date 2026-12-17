#include "api.h"

#ifndef WHEEL_INTAKE_H
#define WHEEL_INTAKE_H

namespace TroLib{
class wheelIntake {
public:
    wheelIntake(std::uint8_t left_port);
    void intake(double speed);
    void stop();

private:
    pros::Motor wheelIntakeMotor;
};
}

#endif