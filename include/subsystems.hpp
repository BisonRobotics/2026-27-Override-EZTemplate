#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include <thread>
#include <chrono>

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
    public:
    /**
     * Claw constructor (for Otto)
     * Assumes the 2 piston + 2 motor claw
     */
        Claw(){};
        // pistons begin in the actuated position (claw closed) bc we need to be holding a pin at the beginning of the round
        ez::Piston clawPiston{'A', true};
        pros::MotorGroup clawMotors{3, -4}; // one needs to b reversed

    /**
     * Open claw, no spinning.
     */
    void holdOpen(){
        clawMotors.move(0);
        if (clawPiston.get() == true) //
            clawPiston.set(false); //
    }

    /**
     * Close claw, no spinning.
     */
    void holdClosed(){
        clawMotors.move(0);
        if (clawPiston.get() == false)
            clawPiston.set(true);
    }

    /**
     * Open claw, spin motors ad infinitum.
     * Should almost always be followed by grabClosed()
     */
    void grabOpen(){
        holdOpen();
        clawMotors.move(50);
    }

    /**
     * Close claw, spin motors temporarily.
     * Should almost always be preceded by grabOpen()
     */
    void grabClosed(){
        holdClosed();
        clawMotors.move(50);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        clawMotors.move(0);
    }


};

class Lift{
    // constructor
    Lift(){};
    public:
        pros::MotorGroup liftMotors{5, 6};

    // would be dank to have levels for the lift for autonomous stuff
    // maybe like lift at a given speed for a given amt of time for lvls?
        //maybe have like 1 method that takes a param for desired height
        // method calculates the ascension?
};
}

extern sub::Claw claw; // claw is down here bc of the order thing that cpp has for some reason

