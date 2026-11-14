#pragma once

// Autonomous route metadata used by the robot's high-level competition logic.
// These enums let the robot switch between different driver routines and
// starting sides without duplicating code in multiple places.
enum class autonroute {
    match_three_pin = 1,
    skills_seven_pin = 2,
    AWP = 3,
    four_pin = 4
};

enum class autonquadrant {
    topBlue = 1,
    topRed = 2,
    bottomRed = 3,
    bottomBlue = 4
};

extern bool autonIsRuning;

// Dispatches to the selected autonomous routine for the chosen alliance side.
void autonRoute(autonroute route, autonquadrant side);