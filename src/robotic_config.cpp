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

// DR4B lift motors (two motors for a double reverse four-bar)
motor dr4bLeft  = motor(PORT5, ratio18_1, false);
motor dr4bRight = motor(PORT6, ratio18_1, true);

// Claw motor
motor clawMotor = motor(PORT7, ratio18_1, false);

void vexcodeInit(void) {
  leftFront.setStopping(brake);
  leftBack.setStopping(brake);
  rightFront.setStopping(brake);
  rightBack.setStopping(brake);

  dr4bLeft.setStopping(hold);
  dr4bRight.setStopping(hold);
  clawMotor.setStopping(hold);
}

#pragma endregion VEXcode Generated Robot Configuration