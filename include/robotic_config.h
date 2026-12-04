#pragma once

#include "vex.h"

using namespace vex;

// Devices (defined in src/robotic_config.cpp)
extern brain Brain;
extern controller Controller1;

// 4-motor drivetrain (ports matched to working C++ Style.v5cpp)
extern motor leftFront;
extern motor leftBack;
extern motor rightFront;
extern motor rightBack;

// 2-motor DR4B lift (verify ports on robot)
extern motor dr4bLeft;
extern motor dr4bRight;

// Pneumatics (ports matched to working C++ Style.v5cpp)
extern digital_out topClawPiston;  // ThreeWirePort.A (top claw)
extern digital_out flipPiston;     // ThreeWirePort.B (flip / auxiliary)

// Optional future Inertial Sensor (uncomment if installed & set USE_INERTIAL 1)
// extern inertial Inertial;

// Call once at startup (from pre_auton)
void vexcodeInit(void);
