#pragma once

#include "vex.h"

using namespace vex;

// Devices (defined in robotic_config.cpp)
extern brain Brain;
extern controller Controller1;

extern motor leftFront;
extern motor leftBack;
extern motor rightFront;
extern motor rightBack;
extern motor intake;
extern digital_out clampPiston;
extern inertial Inertial;

// Call once at startup (from pre_auton)
void vexcodeInit(void);