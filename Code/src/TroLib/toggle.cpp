#include "toggle.h"
#include "constants.h"
#include "api.h"

using namespace TroLib;

toggle::toggle(std::uint8_t port)
: toggleMotor(port, toggle_const::gearset, toggle_const::units)
, mSlow(false)
{
    running = 0;
}

void toggle::run(int direction)
{
    this->running = direction;
    if(direction == 0){
        toggleMotor.move_velocity(0);
    }
    else if(direction == 1){
        //toggleMotor.move_velocity(-500);
        if(mSlow){
            toggleMotor.move_velocity(-toggle_const::slow_speed);
        } else{
            toggleMotor.move_velocity(-toggle_const::speed); //Spit out
        }
    }
    else if(direction == -1){
        
        if(mSlow){
            toggleMotor.move_velocity(toggle_const::slow_speed);
        } else{
            toggleMotor.move_velocity(toggle_const::speed); //Spit out
        }
    }
}

int toggle::getRunning()
{
    return running;
}

void toggle::slow(bool pSlow)
{
    mSlow = pSlow;
}

void toggle::movePositionRelative(float position, int velocity)
{
    toggleMotor.move_relative(position, velocity);
}

void toggle::toggleToColor(Color color)
{
    // Implementation for toggling to a specific color
}