#include "vex.h"
#include "robotic_config.h"
#include "autonomous.h"

using namespace vex;

/*---------------------------------------------------------------------------*/
/*                       TUNABLE CONSTANTS - EDIT THESE                      */
/*---------------------------------------------------------------------------*/
static const double WHEEL_DIAMETER_IN = 3.25;  // 2.75, 3.25 or 4.0 typically
static const double MOTOR_TO_WHEEL    = 1.0;   // wheel turns per motor turn
                                               // (e.g. 36T motor gear -> 48T wheel gear = 0.75)

static const double DRIVE_KP   = 5.0;   // percent per inch of error
static const double DRIVE_KD   = 8.0;
static const double HEADING_KP = 1.0;   // keeps robot straight while driving

static const double TURN_KP = 1.2;      // percent per degree of error
static const double TURN_KD = 6.0;

static const double PI_VAL = 3.14159265358979;
static const double INCHES_PER_DEG = (PI_VAL * WHEEL_DIAMETER_IN / 360.0) * MOTOR_TO_WHEEL;

/*---------------------------------------------------------------------------*/
/*                               Helpers                                     */
/*---------------------------------------------------------------------------*/
static double gHeadingTarget = 0;  // the heading the robot should be facing

static double clampVal(double v, double limit) {
  if (v > limit) return limit;
  if (v < -limit) return -limit;
  return v;
}

static double normalize360(double a) {
  a = fmod(a, 360.0);
  if (a < 0) a += 360.0;
  return a;
}

// Shortest signed angle from current to target. Positive = turn clockwise.
static double angleError(double target, double current) {
  double e = fmod(target - current + 540.0, 360.0);
  if (e < 0) e += 360.0;
  return e - 180.0;
}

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

static double leftPos()  { return (leftFront.position(degrees)  + leftBack.position(degrees))  / 2.0; }
static double rightPos() { return (rightFront.position(degrees) + rightBack.position(degrees)) / 2.0; }

// Mechanism helpers
static void intakeIn()   { intake.spin(forward, 100, percent); }
static void intakeOut()  { intake.spin(reverse, 100, percent); }
static void intakeStop() { intake.stop(); }
static void clampDown()  { clampPiston.set(true); }
static void clampUp()    { clampPiston.set(false); }

/*---------------------------------------------------------------------------*/
/*                               Movement                                    */
/*---------------------------------------------------------------------------*/
// Positive inches = forward, negative = backward. Holds the current target heading.
void driveInches(double inches, double maxSpeed, int timeoutMs) {
  double startL = leftPos();
  double startR = rightPos();
  double prevErr = inches;
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double traveled = (((leftPos() - startL) + (rightPos() - startR)) / 2.0) * INCHES_PER_DEG;
    double err = inches - traveled;
    double deriv = err - prevErr;
    prevErr = err;

    double out = clampVal(DRIVE_KP * err + DRIVE_KD * deriv, maxSpeed);
    double corr = HEADING_KP * angleError(gHeadingTarget, Inertial.heading(degrees));

    driveSides(out + corr, out - corr);

    if (fabs(err) < 0.5) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
  stopDrive();
}

// Turn to an absolute heading (0 = the direction the robot faced at auton start).
void turnToHeading(double targetDeg, double maxSpeed, int timeoutMs) {
  gHeadingTarget = normalize360(targetDeg);
  double prevErr = angleError(gHeadingTarget, Inertial.heading(degrees));
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double err = angleError(gHeadingTarget, Inertial.heading(degrees));
    double deriv = err - prevErr;
    prevErr = err;

    double out = clampVal(TURN_KP * err + TURN_KD * deriv, maxSpeed);
    driveSides(out, -out);

    if (fabs(err) < 1.0) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
  stopDrive();
}

// Turn relative to the current target heading. Positive = clockwise (right).
void turnByDegrees(double deltaDeg, double maxSpeed, int timeoutMs) {
  turnToHeading(gHeadingTarget + deltaDeg, maxSpeed, timeoutMs);
}

/*---------------------------------------------------------------------------*/
/*                               ROUTINES                                    */
/*  Distances are in inches, turns in degrees (+ = right). Replace the       */
/*  numbers with measurements from your real field/robot.                    */
/*---------------------------------------------------------------------------*/

// 0: Do nothing
static void autoNothing() {}

// 1: Safe fallback - drive forward and come back
static void autoSafe() {
  driveInches(24);
  wait(200, msec);
  driveInches(-24);
}

// 2: Route A - grab a game object with the clamp, then score with the intake
static void autoRouteA() {
  clampUp();
  driveInches(-30, 60, 3000);   // back into the object
  clampDown();                  // clamp it
  wait(250, msec);

  turnToHeading(90);            // face the scoring area
  intakeIn();
  driveInches(20, 50, 3000);    // collect while driving
  wait(500, msec);
  intakeStop();

  turnToHeading(180);
  driveInches(12);
  clampUp();                    // release
}

// 3: Route B - mirror-style route, e.g. for the other side of the field
static void autoRouteB() {
  clampUp();
  driveInches(-30, 60, 3000);
  clampDown();
  wait(250, msec);

  turnToHeading(-90);           // same as 270
  intakeIn();
  driveInches(20, 50, 3000);
  wait(500, msec);
  intakeStop();

  turnToHeading(-180);
  driveInches(12);
  clampUp();
}

/*---------------------------------------------------------------------------*/
/*                      Touchscreen autonomous selector                      */
/*---------------------------------------------------------------------------*/
static const int NUM_AUTOS = 4;
static const char* AUTO_NAMES[NUM_AUTOS] = {"Do Nothing", "Safe Drive", "Route A", "Route B"};
static int selectedAuto = 1;  // default to the safe one

static const int BTN_W = 220, BTN_H = 100;
static const int BTN_X[NUM_AUTOS] = {10, 250, 10, 250};
static const int BTN_Y[NUM_AUTOS] = {10, 10, 120, 120};

static void drawSelector() {
  Brain.Screen.clearScreen();
  for (int i = 0; i < NUM_AUTOS; i++) {
    Brain.Screen.setFillColor(i == selectedAuto ? color::green : color::black);
    Brain.Screen.setPenColor(color::white);
    Brain.Screen.drawRectangle(BTN_X[i], BTN_Y[i], BTN_W, BTN_H);
    Brain.Screen.printAt(BTN_X[i] + 15, BTN_Y[i] + BTN_H / 2 + 5, false, "%s", AUTO_NAMES[i]);
  }
  Brain.Screen.setFillColor(color::transparent);
}

static void onScreenPress() {
  int x = Brain.Screen.xPosition();
  int y = Brain.Screen.yPosition();
  for (int i = 0; i < NUM_AUTOS; i++) {
    if (x >= BTN_X[i] && x <= BTN_X[i] + BTN_W && y >= BTN_Y[i] && y <= BTN_Y[i] + BTN_H) {
      selectedAuto = i;
      drawSelector();
      break;
    }
  }
}

void initAutoSelector() {
  drawSelector();
  Brain.Screen.pressed(onScreenPress);  // non-blocking, so pre_auton still returns
}

/*---------------------------------------------------------------------------*/
/*                                 Runner                                    */
/*---------------------------------------------------------------------------*/
void runSelectedAuto() {
  Inertial.setHeading(0, degrees);
  gHeadingTarget = 0;

  switch (selectedAuto) {
    case 0: autoNothing(); break;
    case 1: autoSafe();    break;
    case 2: autoRouteA();  break;
    case 3: autoRouteB();  break;
  }

  stopDrive();
  intakeStop();
}
