#include "vex.h"
#include "robotic_config.h"
#include "autonomous.h"

using namespace vex;

competition Competition;

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous                                   */
/*---------------------------------------------------------------------------*/
void pre_auton(void) {
  vexcodeInit();

  // Hold the DR4B lift at startup so it doesn't drop before or during auton
  liftStopHold();

  // Show the 4-routine touchscreen autonomous selector on the V5 Brain
  initAutoSelector();
}

/*---------------------------------------------------------------------------*/
/*                            Autonomous                                     */
/*---------------------------------------------------------------------------*/
void autonomous(void) {
  runSelectedAuto();
}

/*---------------------------------------------------------------------------*/
/*                          Driver Control                                   */
/*---------------------------------------------------------------------------*/
void usercontrol(void) {
  while (true) {
    // Voltage arcade drive (matched to working C++ Style.v5cpp)
    double leftVolts  = (Controller1.Axis3.position() + Controller1.Axis1.position()) / 8.3;
    double rightVolts = (Controller1.Axis3.position() - Controller1.Axis1.position()) / 8.3;

    leftFront.spin(forward, leftVolts, volt);
    leftBack.spin(forward, leftVolts, volt);
    rightFront.spin(forward, rightVolts, volt);
    rightBack.spin(forward, rightVolts, volt);

    // DR4B lift control on L1 / L2
    if (Controller1.ButtonL1.pressing()) {
      dr4bLeft.spin(forward, 60, percent);
      dr4bRight.spin(forward, 60, percent);
    } else if (Controller1.ButtonL2.pressing()) {
      dr4bLeft.spin(reverse, 50, percent);
      dr4bRight.spin(reverse, 50, percent);
    } else {
      dr4bLeft.stop(hold);
      dr4bRight.stop(hold);
    }

    // Pneumatic top claw control on R1 (clamp) / R2 (release)
    if (Controller1.ButtonR1.pressing()) {
      topClawPiston.set(true);
    } else if (Controller1.ButtonR2.pressing()) {
      topClawPiston.set(false);
    }

    // Auxiliary flip piston on A (extend) / B (retract)
    if (Controller1.ButtonA.pressing()) {
      flipPiston.set(true);
    } else if (Controller1.ButtonB.pressing()) {
      flipPiston.set(false);
    }

    wait(10, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  while (true) {
    wait(100, msec);
  }
}
