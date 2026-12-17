#ifndef CONSTANTS_H
#define CONSTANTS_H

#include <string>

namespace ports_const{
    //left drive: 
    //right drive: 
    const unsigned int imu = 20;

    const unsigned int right_elevator = 6;
    const unsigned int left_elevator = 5;
    //const unsigned int third_elevator = 4;
    
    const unsigned int toggle = 7;
    const unsigned int color_sensor = 1;

    const unsigned int wheel_intake = 10;

    //const unsigned int distance_sensor = 20;
};

namespace drive_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
}

namespace elevator_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
    const pros::MotorEncoderUnits units = pros::MotorEncoderUnits::degrees; //Setpoints in degrees
    const int speed = 600;
    const int slow_speed = 300;
    const float PIDF[4] = {0.001, 0, 0, 0};

    const float max_position = 1200; // Maximum position in degrees
    const float min_position = 0; // Minimum position in degrees
    const float position_tolerance = 10; // abs error when it stops moving

    const float manual_slew_rate = 150; // How long it takes to go from 0 to 100% power in seconds

    const float setpoints[7] ={
        0, 
        350, //1
        450, //1M
        650, //2
        640, //2M
        1025, //3
        1015 //3M
    };
    enum setpointEnum{
        grab,
        one,
        oneM,
        two,
        twoM,
        three,
        threeM
    };
};

namespace conveyor_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
    const pros::MotorEncoderUnits units = pros::MotorEncoderUnits::degrees; //Setpoints in degrees
    const int speed = 600;
    const int slow_speed = 350;
};

namespace toggle_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
    const pros::MotorEncoderUnits units = pros::MotorEncoderUnits::degrees; //Setpoints in degrees
    const int speed = 600;
    const int slow_speed = 350;
};

namespace feedout_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
    const pros::MotorEncoderUnits units = pros::MotorEncoderUnits::degrees; //Setpoints in degrees
    const int speed = 600;
};

namespace claw_const{
    const float tolerance = 40; //Distance in mm
    const float interpolation_window = 15; //in miliseconds
    const float averaging_window = 16; //in miliseconds
};

namespace wheel_intake_const{
    const pros::MotorGears gearset = pros::MotorGears::blue;
    const pros::MotorEncoderUnits units = pros::MotorEncoderUnits::degrees; //Setpoints in degrees
    const int speed = 600;
    const float idle_power = 0.005f; //Power to hold balls in place
};

namespace color_const{
    const int red_hue = 26;
    const int blue_hue = 120;
    const int red_tolerance = 10;
    const int blue_tolerance = 65;
};

namespace other_const{
    const std::string quotes[] = {
        "I never feel more alone than when \nI'm trying to put sunscreen on my back. -Jimmy Kimmel",
        "Whoever established the high road and \nhow high it should be should be fired. -Sandra Bullock",
        "I refuse to join any club that would \nhave me as a member. -Groucho Marx",
        "If you can't be kind, at least be vague.\n -Judith Martin",
        "I admit that my level of weirdness is \nabove the national average, but I'm comfortable with that. -@Rebel Circus",
        "\"Hey, what kind of belt do you have?\" \n\"Canvas. You Like? J.C. Penny. $3.98.\" -Karate Kid"
    };
};

#endif
