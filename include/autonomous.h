#pragma once

#include "vex.h"

// Movement (all blocking)
void driveInches(double inches, double maxSpeed = 80, int timeoutMs = 3000);
void turnToHeading(double targetDeg, double maxSpeed = 70, int timeoutMs = 2000);
void turnByDegrees(double deltaDeg, double maxSpeed = 70, int timeoutMs = 2000);

// Selector + runner
void initAutoSelector();   // call from pre_auton
void runSelectedAuto();    // call from autonomous
