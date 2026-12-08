#include "api.h"

#ifndef TOGGLE_H
#define TOGGLE_H

namespace TroLib{
    class toggle{
    public:
        enum Color{
            Red,
            Blue
        };
        toggle(std::uint8_t port);
        void run(int direction);
        int getRunning();
        void slow(bool pSlow);
        void movePositionRelative(float position, int velocity);
        void toggleToColor(Color color);
    private:
        pros::Motor toggleMotor;
        int running;
        bool mSlow;
    };
}

#endif