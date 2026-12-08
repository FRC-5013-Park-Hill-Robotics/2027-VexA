#include "api.h"

#include "MiniPID.h"
#include "averageOverTime.h"

#ifndef ELEVATOR_H
#define ELEVATOR_H

namespace TroLib{
    class elevator{
    public:
        enum mode{
            manual,
            automatic
        };

        elevator(std::uint8_t left_port, std::uint8_t right_port, std::uint8_t third_port);
        void update();

        void run(float power);
        void toggle();
        void toggleTwice();

        int getRunning();

        void goToPosition(float position);
        void goToSetpoint(int setpoint_index);
        void incrementSetpoint(int setpoint_index_increment);
        void zeroPosition();

        float getCurrentPosition();
        float getTargetPosition();
        int getCurrentSetpointIndex();  

        bool isAtPosition();
        mode getMode();

    private:
        pros::Motor elevatorMotorLeft;
        pros::Motor elevatorMotorRight;
        pros::Motor elevatorMotorThird;
        
        TroLib::averageOverTime mManualSlewRateLimiter;

        MiniPID mPID;

        float mManualTargetSpeed; //0-1

        float mCurrentPosition;
        float mTargetPosition;
        int mCurrentSetpointIndex;

        mode mMode;
    };
}

#endif