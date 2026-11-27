#pragma region VEXcode Generated Robot Configuration

#include "vex.h"
#include "robotic_config.h"

using namespace vex;

brain Brain;
controller Controller1 = controller(primary);

// ---------------------------------------------------------------------------
// ALL PORTS BELOW ARE PLACEHOLDERS - CHANGE THEM TO MATCH YOUR ROBOT
// ratio18_1 = green cartridge, ratio6_1 = blue, ratio36_1 = red
// Last argument: true = reversed
// ---------------------------------------------------------------------------
motor leftFront  = motor(PORT1,  ratio18_1, false);
motor leftBack   = motor(PORT2,  ratio18_1, false);
motor rightFront = motor(PORT11, ratio18_1, true);
motor rightBack  = motor(PORT12, ratio18_1, true);

motor intake = motor(PORT5, ratio18_1, false);
digital_out clampPiston = digital_out(Brain.ThreeWirePort.A);
inertial Inertial = inertial(PORT10);

void vexcodeInit(void) {
  leftFront.setStopping(brake);
  leftBack.setStopping(brake);
  rightFront.setStopping(brake);
  rightBack.setStopping(brake);
  intake.setStopping(coast);

  // Calibrate the inertial sensor. Keep the robot STILL while this runs.
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(10, 30, "Calibrating inertial...");
  Inertial.calibrate();
  waitUntil(!Inertial.isCalibrating());
  Brain.Screen.clearScreen();
}

#pragma endregion VEXcode Generated Robot Configuration