/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       yala9                                                     */
/*    Created:      11/18/2026, 5:13:20 PM                                    */
/*    Description:  V5 project - Override                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "robotic_config.h"
#include "autonomous.h"

using namespace vex;

// A global instance of competition
competition Competition;

// Joystick values smaller than this are ignored so the robot doesn't creep
static const int DEADBAND = 5;

static int applyDeadband(int value) {
  return (abs(value) < DEADBAND) ? 0 : value;
}

// Drive helpers (percent, -100 to 100)
static void driveSides(double left, double right) {
  leftFront.spin(forward, left, percent);
  leftBack.spin(forward, left, percent);
  rightFront.spin(forward, right, percent);
  rightBack.spin(forward, right, percent);
}

static void stopDrive() {
  leftFront.stop();
  leftBack.stop();
  rightFront.stop();
  rightBack.stop();
}

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*---------------------------------------------------------------------------*/

void pre_auton(void) {
  vexcodeInit();
  initAutoSelector();
}

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*---------------------------------------------------------------------------*/

void autonomous(void) {
  runSelectedAuto();
}

/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
  while (1) {
    // Arcade drive: left stick up/down = forward, right stick left/right = turn
    int fwd  = applyDeadband(Controller1.Axis3.position());
    int turn = applyDeadband(Controller1.Axis1.position());

    driveSides(fwd + turn, fwd - turn);

    wait(20, msec);
  }
}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  while (true) {
    wait(100, msec);
  }
}
