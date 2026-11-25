#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

// claw components
namespace sub{
    /**
     * Claw class for Otto
     */
class Claw{
    /**
     * Claw constructor (for Otto)
     * Assumes the 2 piston + 2 motor claw
     */
    Claw();
    private:
        ez::Piston leftClawPiston{'A'};
        ez::Piston rightClawPiston{'B'};
        pros::MotorGroup clawMotors{3, -4}; // one needs to b reversed

};
}

