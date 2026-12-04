#pragma region VEXcode Generated Robot Configuration

#include "vex.h"
#include "robotic_config.h"

using namespace vex;

brain Brain;
controller Controller1 = controller(primary);

// ---------------------------------------------------------------------------
// Drivetrain (ports matched to working C++ Style.v5cpp)
// ratio18_1 = green cartridge, ratio6_1 = blue, ratio36_1 = red
// Last argument: true = reversed
// ---------------------------------------------------------------------------
motor leftFront  = motor(PORT1, ratio18_1, false);
motor leftBack   = motor(PORT2, ratio18_1, false);
motor rightFront = motor(PORT3, ratio18_1, true);
motor rightBack  = motor(PORT4, ratio18_1, true);

// 2-motor DR4B lift (update ports/directions to match your wiring)
motor dr4bLeft  = motor(PORT5, ratio18_1, false);
motor dr4bRight = motor(PORT6, ratio18_1, true);

// Pneumatics (ports matched to working C++ Style.v5cpp)
digital_out topClawPiston = digital_out(Brain.ThreeWirePort.A);  // Top claw
digital_out flipPiston    = digital_out(Brain.ThreeWirePort.B);  // Flip / aux

// Optional future Inertial Sensor (uncomment if installed & set USE_INERTIAL 1)
// inertial Inertial = inertial(PORT10);

void vexcodeInit(void) {
  leftFront.setStopping(brake);
  leftBack.setStopping(brake);
  rightFront.setStopping(brake);
  rightBack.setStopping(brake);

  dr4bLeft.setStopping(hold);
  dr4bRight.setStopping(hold);

  // Start pneumatics in open/retracted state
  topClawPiston.set(false);
  flipPiston.set(false);
}

#pragma endregion VEXcode Generated Robot Configuration
