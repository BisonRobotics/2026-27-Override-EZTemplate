#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches NORMly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches NORMly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);


}
// . . .
// Make your own autonomous functions here!
// . . .

///
// see MSpaint file for AutonRoute1
///
void autonRoute1() {
  // -- example
  //chassis.pid_odom_set(34.85_in, 40, false);
  //chassis.pid_wait();

  //chassis.pid_turn_set(132.64_deg, 40);
  //chassis.pid_wait();
  // -- end example

  // grabber is active(ly holding a pin)
  // approach pin holder
  chassis.pid_odom_set(5.71_in, 40, false);
  chassis.pid_wait();

  // raise up pin (while moving)
  // lower pin to empty holder height
  // release grabber
  // turn around to grab pin
  chassis.pid_turn_set(-106.00_deg, 40);
  chassis.pid_wait();

  // approach pin
  // grab pin + turn around
  chassis.pid_turn_set(106.00_deg, 40);
  chassis.pid_wait();

  // turn toward loader
  chassis.pid_turn_set(104.88_deg, 40);
  chassis.pid_wait();

  // RUN 
  chassis.pid_odom_set(226.50_in, 40, false);
  chassis.pid_wait();

}
/// 
// please see OneNote for drawing of route
// robot begins to the left of the pin loader on the right (when facing the field)
// the inside drivetrain structural piece is aligned with the red line
// -- please edit robot speed :)
///
void autonRouteCyan(){
  const int NORM = 40;
  const int norm = 70;

  chassis.pid_turn_set(-45_deg, TURN_SPEED, false);

  // 1)
    // robot is holding pin, grabber active
    // lift pin to height of holder (empty)
    chassis.pid_odom_set(15_in, norm, false);
    chassis.pid_wait();
    // deactivate grabber - release pin
  // 2) -- do not hit that pin !!
    /*chassis.pid_odom_set(-5_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(135_deg, TURN_SPEED, ez::shortest);
    chassis.pid_wait();
    chassis.pid_odom_set(2_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(90_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(19_in, norm, false); 
    // lower lift to pickup height
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(4_in, NORM, false);
    chassis.pid_wait();*/
    // activate grabber - grab pin from loader

    // test new thing
    // --beware of location of other robot, backward swing knocks over its pin
          //chassis.pid_swing_set(RIGHT_SWING, 135_deg, 10, -TURN_SPEED, false); // this interesting line causes the robot to reverse swing with the left drivetrain.
    chassis.pid_swing_set(LEFT_SWING, 80_deg, 10, -NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(12_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(8_in, NORM, false);
    chassis.pid_wait();
  // 3)
    chassis.pid_odom_set(-5_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    // raise lift to height of holder + pin
    chassis.pid_odom_set(20_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(315_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(4_in, NORM, false);
    chassis.pid_wait();
  // 4) 
    chassis.pid_odom_set(-4_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(0_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(20_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(315_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(6_in, NORM, false);
    chassis.pid_wait();
    // lower lift to height of pin on ground
    // grab pin from ground
  // 5)
    chassis.pid_odom_set(-6_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(12_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(2_in, NORM, false);
    chassis.pid_wait();
  // 6)
    chassis.pid_odom_set(-2_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(120_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(23_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(2_in, NORM, false);
    chassis.pid_wait();
  // 7) -- this would be a good spot for a sensor realignment if need be
    chassis.pid_odom_set(-2_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(10_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(240_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(4_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    // he needs to approach the holder from the right side, not from the wall side
    chassis.pid_odom_set(50_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(0_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(11_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(7_in, norm, false);
    chassis.pid_wait();
  // 8) funkified
    chassis.pid_odom_set(-5_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(225_deg, TURN_SPEED, false);
    chassis.pid_wait();
    // claw should be closed atp
    chassis.pid_odom_set(15_in, 30, false);
    chassis.pid_wait();
    // open claw and grab pin + cup
  // 9)
    chassis.pid_odom_set(-17_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(5_in, norm, false);
    chassis.pid_wait();
    // set pin in holder and release claw
  // 10)
    chassis.pid_odom_set(-5_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(100_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(17_in, norm, false);
    chassis.pid_wait();
    chassis.pid_turn_set(135_deg, TURN_SPEED, false);
    chassis.pid_wait();
    // NORMly approach pin + cup with claw closed
    chassis.pid_odom_set(13_in, 30, false); 
    chassis.pid_wait();
    // grab pin + cup
  // 11)
    chassis.pid_odom_set(-13_in, 30, false); 
    chassis.pid_wait();
    chassis.pid_turn_set(90_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(3_in, 30, false); 
    chassis.pid_wait();
  // 12) R U N
    chassis.pid_odom_set(-3_in, 30, false); 
    chassis.pid_wait();
    chassis.pid_turn_set(350_deg, TURN_SPEED, false);
    chassis.pid_wait();
    chassis.pid_odom_set(40_in, 127, false); //sprint
    chassis.pid_wait();
}

/// begin in same starting position as Cyan
// memes
void autonRouteOrange(){
  const int NORM = 80;

  // turn to face holder
  chassis.pid_turn_set(315_deg, TURN_SPEED, false);

  // 1)
    // robot is holding pin
    // lift pin to height of holder (empty)
    chassis.pid_odom_set(15_in, TURN_SPEED, false);
    chassis.pid_wait();
  // 2)
    chassis.pid_odom_set(-2_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_swing_set(LEFT_SWING, 45_deg, 5, -NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(7_in, DRIVE_SPEED, false);
    chassis.pid_wait();
    // lower lift to ground pickup height
  // 3)
    chassis.pid_swing_set(RIGHT_SWING, 315_deg, 5, -NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(9_in, NORM, false);
    chassis.pid_wait();
    // raise lift to height of holder + pin
  // 4)
    chassis.pid_odom_set(-5_in, NORM, false);
    chassis.pid_wait();
    // lower lift to ground pickup height
    chassis.pid_turn_set(70_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(24_in, NORM, false);
    chassis.pid_wait(); 
    chassis.pid_turn_set(180_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(8_in, NORM, false);
    chassis.pid_wait(); 
  // 5)
    chassis.pid_odom_set(-2_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(10_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(240_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(4_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    // he needs to approach the holder from the right side, not from the wall side
    chassis.pid_odom_set(50_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(0_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(11_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(10_in, NORM, false);
    chassis.pid_wait();
  // 6)
    chassis.pid_odom_set(-10_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(225_deg, NORM, false);
    chassis.pid_wait();
    // claw should be closed atp
    chassis.pid_odom_set(19_in, 30, false);
    chassis.pid_wait();
    // open claw and grab pin + cup
  // 7)
    chassis.pid_odom_set(-19_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(7_in, NORM, false);
    chassis.pid_wait();
    // set pin in holder and release claw
  // 8)
    chassis.pid_turn_set(180_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(14_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(90_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(50_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(60_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(20_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(180_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(12_in, NORM, false);
    chassis.pid_wait();
  // 9)
    chassis.pid_odom_set(-12_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(22_in, NORM, false);
    chassis.pid_wait();
  // 10)
    chassis.pid_odom_set(-5_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(225_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(17_in, NORM, false);
    chassis.pid_wait();
  // 11)
    chassis.pid_odom_set(-17_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(5_in, NORM, false);
    chassis.pid_wait();
  // 12) - R U N !
    chassis.pid_odom_set(-5_in, NORM, false);
    chassis.pid_wait();
    chassis.pid_turn_set(315_deg, NORM, false);
    chassis.pid_wait();
    chassis.pid_odom_set(50_in, NORM, false);
    chassis.pid_wait();

}