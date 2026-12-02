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
  dr4bLeft.setStopping(hold);
  dr4bRight.setStopping(hold);

  // Show the touchscreen autonomous selector on the V5 Brain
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
  while (1) {
    // Arcade drive on left stick
    int fwd  = Controller1.Axis3.position();
    int turn = Controller1.Axis1.position();
    leftFront.spin(forward, fwd + turn, percent);
    leftBack.spin(forward, fwd + turn, percent);
    rightFront.spin(forward, fwd - turn, percent);
    rightBack.spin(forward, fwd - turn, percent);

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

    // Claw control on R1 / R2
    if (Controller1.ButtonR1.pressing()) {
      clawMotor.spin(forward, 60, percent);
    } else if (Controller1.ButtonR2.pressing()) {
      clawMotor.spin(reverse, 60, percent);
    } else {
      clawMotor.stop(hold);
    }

    wait(20, msec);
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