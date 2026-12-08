#include "api.h"

#ifndef CONVEYOR_H
#define CONVEYOR_H

namespace TroLib{
    class conveyor{
    public:
        conveyor(std::uint8_t port);
        void run(int direction);
        int getRunning();
        void slow(bool pSlow);
        void movePositionRelative(float position, int velocity);
    private:
        pros::Motor conveyorMotor;
        int running;
        bool mSlow;
    };
}

#endif