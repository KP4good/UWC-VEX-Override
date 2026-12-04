#include "vex.h"
#include "robotic_config.h"
#include "autonomous.h"

using namespace vex;

// Set to 1 if you install a V5 Inertial Sensor and uncomment Inertial in robotic_config
#define USE_INERTIAL 0

/*---------------------------------------------------------------------------*/
/*                       TUNABLE CONSTANTS - EDIT THESE                      */
/*---------------------------------------------------------------------------*/
// Chassis geometry (default 4-motor setup)
static const double WHEEL_DIAMETER_IN = 3.25;  // 2.75, 3.25, or 4.0 inches
static const double MOTOR_TO_WHEEL    = 1.0;   // wheel turns per motor turn

// Motor degrees per 90-degree point turn without an Inertial Sensor.
// Tune this on foam tiles so turnByDegrees(90) turns an exact 90 degrees.
static const double DRIVE_DEG_PER_90_TURN = 220.0;

// PD gains
static const double DRIVE_KP      = 4.0;
static const double DRIVE_KD      = 6.0;
static const double STRAIGHT_KP   = 1.5;   // encoder or IMU heading correction
static const double TURN_KP       = 1.0;
static const double TURN_KD       = 5.0;

// Mechanism defaults (tune on robot)
static const double LIFT_GOAL_DEG = 350.0; // DR4B degrees to clear Goal height
static const double LIFT_UP_SPD   = 60.0;
static const double LIFT_DN_SPD   = 50.0;
static const int    CLAW_WAIT_MS  = 150;   // pneumatic actuation settle time

// Route distances / angles (tune on Override field)
static const double DIST_OFF_WALL       = 24.0;  // drive off perimeter into quadrant
static const double DIST_TO_GOAL        = 12.0;  // approach quadrant Goal
static const double DIST_BACK_FROM_GOAL = -10.0; // clear Goal after drop
static const double DIST_TO_SECOND_PIN  = 14.0;  // approach nearby field Pin
static const double DIST_TO_TOGGLE      = 16.0;  // drive to wall Toggle
static const double DIST_OFF_TOGGLE     = -8.0;  // back off Toggle & perimeter (SC4/SC8)

static const double PI_VAL         = 3.14159265358979;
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

/*---------------------------------------------------------------------------*/
/*                          Mechanism Helpers                                */
/*---------------------------------------------------------------------------*/
void liftUp(double deg, double speed) {
  dr4bLeft.setTimeout(2000, msec);
  dr4bRight.setTimeout(2000, msec);
  dr4bLeft.setVelocity(speed, percent);
  dr4bRight.setVelocity(speed, percent);
  dr4bLeft.spinFor(forward, deg, degrees, false);
  dr4bRight.spinFor(forward, deg, degrees, true);
  liftStopHold();
}

void liftDown(double deg, double speed) {
  dr4bLeft.setTimeout(2000, msec);
  dr4bRight.setTimeout(2000, msec);
  dr4bLeft.setVelocity(speed, percent);
  dr4bRight.setVelocity(speed, percent);
  dr4bLeft.spinFor(reverse, deg, degrees, false);
  dr4bRight.spinFor(reverse, deg, degrees, true);
  liftStopHold();
}

void liftStopHold() {
  dr4bLeft.stop(hold);
  dr4bRight.stop(hold);
}

void topClawClamp() {
  topClawPiston.set(true);
  wait(CLAW_WAIT_MS, msec);
}

void topClawRelease() {
  topClawPiston.set(false);
  wait(CLAW_WAIT_MS, msec);
}

void flipExtend() {
  flipPiston.set(true);
  wait(CLAW_WAIT_MS, msec);
}

void flipRetract() {
  flipPiston.set(false);
  wait(CLAW_WAIT_MS, msec);
}

/*---------------------------------------------------------------------------*/
/*                               Movement                                    */
/*---------------------------------------------------------------------------*/
// Distance-based straight drive (positive = forward, negative = reverse)
void driveInches(double inches, double maxSpeed, int timeoutMs) {
  double startL = leftPos();
  double startR = rightPos();
#if USE_INERTIAL
  double startHeading = Inertial.rotation(degrees);
#endif
  double prevErr = inches;
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double leftTraveled  = (leftPos() - startL) * INCHES_PER_DEG;
    double rightTraveled = (rightPos() - startR) * INCHES_PER_DEG;
    double traveled      = (leftTraveled + rightTraveled) / 2.0;

    double err   = inches - traveled;
    double deriv = err - prevErr;
    prevErr      = err;

#if USE_INERTIAL
    double driftCorr = (startHeading - Inertial.rotation(degrees)) * STRAIGHT_KP;
#else
    double driftCorr = (rightTraveled - leftTraveled) * STRAIGHT_KP;
#endif

    double out = clampVal(DRIVE_KP * err + DRIVE_KD * deriv, maxSpeed);
    driveSides(out + driftCorr, out - driftCorr);

    if (fabs(err) < 0.75) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
  stopDrive();
}

// Relative point turn. Positive deltaDeg = clockwise (right), negative = left.
void turnByDegrees(double deltaDeg, double maxSpeed, int timeoutMs) {
#if USE_INERTIAL
  double targetHeading = Inertial.rotation(degrees) + deltaDeg;
  double prevErr = deltaDeg;
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double err   = targetHeading - Inertial.rotation(degrees);
    double deriv = err - prevErr;
    prevErr      = err;

    double out = clampVal(TURN_KP * err + TURN_KD * deriv, maxSpeed);
    driveSides(out, -out);

    if (fabs(err) < 1.5) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
#else
  double targetMotorDeg = (deltaDeg / 90.0) * DRIVE_DEG_PER_90_TURN;
  double startL = leftPos();
  double startR = rightPos();
  double prevErr = targetMotorDeg;
  int settled = 0;
  int elapsed = 0;

  while (elapsed < timeoutMs) {
    double avgTurned = ((leftPos() - startL) - (rightPos() - startR)) / 2.0;
    double err       = targetMotorDeg - avgTurned;
    double deriv     = err - prevErr;
    prevErr          = err;

    double out = clampVal(TURN_KP * err + TURN_KD * deriv, maxSpeed);
    driveSides(out, -out);

    if (fabs(err) < 3.0) settled += 10; else settled = 0;
    if (settled >= 150) break;

    wait(10, msec);
    elapsed += 10;
  }
#endif
  stopDrive();
}

/*---------------------------------------------------------------------------*/
/*                   15s OVERRIDE AUTONOMOUS ROUTINES                        */
/*  Preload: 1 Alliance/Yellow Pin in top claw (Yellow half facing UP).      */
/*  dir = +1 for Left Quadrant, -1 for Right Quadrant (mirrored).            */
/*---------------------------------------------------------------------------*/
static void scorePreload(int dir) {
  // 1. Secure preload and hold DR4B
  topClawClamp();
  liftStopHold();

  // 2. Drive off Field Perimeter into Quadrant
  driveInches(DIST_OFF_WALL, 45, 2500);

  // 3. Raise DR4B and turn toward Quadrant Goal
  liftUp(LIFT_GOAL_DEG, LIFT_UP_SPD);
  turnByDegrees(90.0 * dir, 35, 2000);

  // 4. Approach Goal, drop preload (Yellow visible on top), back off & lower
  driveInches(DIST_TO_GOAL, 40, 2000);
  topClawRelease();
  driveInches(DIST_BACK_FROM_GOAL, 40, 1500);
  liftDown(LIFT_GOAL_DEG, LIFT_DN_SPD);
}

// Safe AWP contributor: score preload + grab nearby field Pin + finish off wall
static void runSafeRoutine(int dir) {
  scorePreload(dir);

  // Turn toward nearby field Pin, grab it, and finish clear of Field Perimeter (SC8)
  turnByDegrees(-45.0 * dir, 35, 2000);
  driveInches(DIST_TO_SECOND_PIN, 45, 2000);
  topClawClamp();
  driveInches(-6.0, 40, 1500);
}

// Toggle routine: score preload (Yellow up) + flip Quadrant wall Toggle (10 pts)
static void runToggleRoutine(int dir) {
  scorePreload(dir);

  // Turn toward Quadrant perimeter wall Toggle, push to seat, then back off
  // so robot is not contacting Toggle (SC4) or Field Perimeter (SC8)
  turnByDegrees(-90.0 * dir, 35, 2000);
  driveInches(DIST_TO_TOGGLE, 40, 2000);
  wait(200, msec);
  driveInches(DIST_OFF_TOGGLE, 40, 1500);
}

// 0: Left Quadrant - Safe
static void autoLeftSafe()    { runSafeRoutine(+1); }
// 1: Right Quadrant - Safe
static void autoRightSafe()   { runSafeRoutine(-1); }
// 2: Left Quadrant - Preload + Wall Toggle
static void autoLeftToggle()  { runToggleRoutine(+1); }
// 3: Right Quadrant - Preload + Wall Toggle
static void autoRightToggle() { runToggleRoutine(-1); }

/*---------------------------------------------------------------------------*/
/*                      Touchscreen Autonomous Selector                      */
/*---------------------------------------------------------------------------*/
static const int NUM_AUTOS = 4;
static const char* AUTO_NAMES[NUM_AUTOS] = {
  "Left Safe",
  "Right Safe",
  "Left + Toggle",
  "Right + Toggle"
};
static int selectedAuto = 0;

static const int BTN_W = 225, BTN_H = 105;
static const int BTN_X[NUM_AUTOS] = {10, 245, 10, 245};
static const int BTN_Y[NUM_AUTOS] = {10, 10, 125, 125};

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
    if (x >= BTN_X[i] && x <= BTN_X[i] + BTN_W &&
        y >= BTN_Y[i] && y <= BTN_Y[i] + BTN_H) {
      selectedAuto = i;
      drawSelector();
      break;
    }
  }
}

void initAutoSelector() {
#if USE_INERTIAL
  Inertial.calibrate();
  while (Inertial.isCalibrating()) {
    wait(20, msec);
  }
#endif
  drawSelector();
  Brain.Screen.pressed(onScreenPress);
}

/*---------------------------------------------------------------------------*/
/*                                 Runner                                    */
/*---------------------------------------------------------------------------*/
void runSelectedAuto() {
  switch (selectedAuto) {
    case 0: autoLeftSafe();    break;
    case 1: autoRightSafe();   break;
    case 2: autoLeftToggle();  break;
    case 3: autoRightToggle(); break;
  }

  stopDrive();
  liftStopHold();
}
