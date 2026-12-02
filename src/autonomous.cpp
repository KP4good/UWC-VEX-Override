#include "vex.h"
#include "robotic_config.h"
#include "autonomous.h"

using namespace vex;

/*---------------------------------------------------------------------------*/
/*                       TUNABLE CONSTANTS - EDIT THESE                      */
/*---------------------------------------------------------------------------*/
static const double WHEEL_DIAMETER_IN = 3.25;  // 2.75, 3.25, or 4.0 inches
static const double MOTOR_TO_WHEEL    = 1.0;   // wheel turns per motor turn

// Approximate drive motor revolutions for a 90-degree turn without a gyro.
// Tune this number on your actual foam tiles.
static const double DRIVE_DEG_PER_90_TURN = 220.0;

static const double DRIVE_KP = 4.0;
static const double DRIVE_KD = 6.0;
static const double TURN_KP  = 1.0;
static const double TURN_KD  = 5.0;

static const double PI_VAL = 3.14159265358979;
static const double INCHES_PER_DEG = (PI_VAL * WHEEL_DIAMETER_IN / 360.0) * MOTOR_TO_WHEEL;

/*---------------------------------------------------------------------------*/
/*                               Helpers                                     */
/*---------------------------------------------------------------------------*/
static double clampVal(double v, double limit) {
  if (v > limit) return limit;
  if (v < -limit) return -limit;
  return v;
}

static void driveSides(double left, double right) {
  leftFront.spin(forward, left, percent);
  leftBack.spin(forward, left, percent);
  rightFront.spin(forward, right, percent);
  rightBack.spin(forward, right, percent);
}

static void stopDrive() {
  leftFront.stop(brake);
  leftBack.stop(brake);
  rightFront.stop(brake);
  rightBack.stop(brake);
}

static double leftPos()  { return (leftFront.position(degrees)  + leftBack.position(degrees))  / 2.0; }
static double rightPos() { return (rightFront.position(degrees) + rightBack.position(degrees)) / 2.0; }

// DR4B & Claw helpers (update names/directions to match your robot)
static void liftUp(double deg = 350.0, double speed = 60.0) {
  dr4bLeft.spinFor(forward, deg, degrees, false);
  dr4bRight.spinFor(forward, deg, degrees, true);
}

static void liftDown(double deg = 350.0, double speed = 50.0) {
  dr4bLeft.spinFor(reverse, deg, degrees, false);
  dr4bRight.spinFor(reverse, deg, degrees, true);
}

static void liftStopHold() {
  dr4bLeft.stop(hold);
  dr4bRight.stop(hold);
}

static void clawClose(double deg = 140.0, double speed = 60.0) {
  clawMotor.setTimeout(1, seconds);
  clawMotor.spinFor(forward, deg, degrees, true);
  clawMotor.stop(hold);
}

static void clawOpen(double deg = 140.0, double speed = 60.0) {
  clawMotor.setTimeout(1, seconds);
  clawMotor.spinFor(reverse, deg, degrees, true);
  clawMotor.stop(coast);
}

/*---------------------------------------------------------------------------*/
/*                               Movement                                    */
/*---------------------------------------------------------------------------*/
// Distance-based drive using drive motor encoders only (no Inertial Sensor).
void driveInches(double inches, double maxSpeed = 45.0, int timeoutMs = 2500) {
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

    // Without a gyro, keep left and right balanced by encoder difference
    double leftTraveled  = (leftPos() - startL) * INCHES_PER_DEG;
    double rightTraveled = (rightPos() - startR) * INCHES_PER_DEG;
    double driftCorr = (rightTraveled - leftTraveled) * 1.5;

    double out = clampVal(DRIVE_KP * err + DRIVE_KD * deriv, maxSpeed);
    driveSides(out + driftCorr, out - driftCorr);

    if (fabs(err) < 0.75) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
  stopDrive();
}

// Relative turn using motor degrees only. Positive deltaDeg = clockwise (right).
void turnByDegrees(double deltaDeg, double maxSpeed = 35.0, int timeoutMs = 2000) {
  double targetMotorDeg = (deltaDeg / 90.0) * DRIVE_DEG_PER_90_TURN;
  double startL = leftPos();
  double startR = rightPos();
  double prevErr = targetMotorDeg;
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double avgTurned = ((leftPos() - startL) - (rightPos() - startR)) / 2.0;
    double err = targetMotorDeg - avgTurned;
    double deriv = err - prevErr;
    prevErr = err;

    double out = clampVal(TURN_KP * err + TURN_KD * deriv, maxSpeed);
    driveSides(out, -out);

    if (fabs(err) < 3.0) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
  stopDrive();
}

/*---------------------------------------------------------------------------*/
/*                               ROUTINES                                    */
/*---------------------------------------------------------------------------*/

// 0: Do nothing
static void autoNothing() {}

// 1: Safe fallback - drive forward slightly and stop
static void autoSafe() {
  liftStopHold();
  driveInches(18, 40, 2000);
}

// 2: Route A - open claw, drive to object, close claw, lift DR4B, turn & release
static void autoRouteA() {
  liftStopHold();
  clawOpen(120);
  driveInches(24, 45, 2500);
  clawClose(140);
  wait(200, msec);

  liftUp(350);
  turnByDegrees(90, 35, 2000);
  driveInches(12, 40, 2000);
  clawOpen(140);
  driveInches(-10, 40, 1500);
}

// 3: Route B - mirror turn direction
static void autoRouteB() {
  liftStopHold();
  clawOpen(120);
  driveInches(24, 45, 2500);
  clawClose(140);
  wait(200, msec);

  liftUp(350);
  turnByDegrees(-90, 35, 2000);
  driveInches(12, 40, 2000);
  clawOpen(140);
  driveInches(-10, 40, 1500);
}

/*---------------------------------------------------------------------------*/
/*                      Touchscreen autonomous selector                      */
/*---------------------------------------------------------------------------*/
static const int NUM_AUTOS = 4;
static const char* AUTO_NAMES[NUM_AUTOS] = {"Do Nothing", "Safe Drive", "Route A", "Route B"};
static int selectedAuto = 1;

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
  Brain.Screen.pressed(onScreenPress);
}

/*---------------------------------------------------------------------------*/
/*                                 Runner                                    */
/*---------------------------------------------------------------------------*/
void runSelectedAuto() {
  switch (selectedAuto) {
    case 0: autoNothing(); break;
    case 1: autoSafe();    break;
    case 2: autoRouteA();  break;
    case 3: autoRouteB();  break;
  }

  stopDrive();
  liftStopHold();
}