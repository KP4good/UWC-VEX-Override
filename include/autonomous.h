#pragma once

#include "vex.h"

// Movement helpers (blocking)
void driveInches(double inches, double maxSpeed = 45.0, int timeoutMs = 2500);
void turnByDegrees(double deltaDeg, double maxSpeed = 35.0, int timeoutMs = 2000);

// Mechanism helpers
void liftUp(double deg = 350.0, double speed = 60.0);
void liftDown(double deg = 350.0, double speed = 50.0);
void liftStopHold();
void topClawClamp();
void topClawRelease();
void flipExtend();
void flipRetract();

// Touchscreen selector + runner
void initAutoSelector();  // call from pre_auton
void runSelectedAuto();   // call from autonomous
