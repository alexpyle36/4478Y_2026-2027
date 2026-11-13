#pragma once

// Autonomous route metadata used by the robot's high-level competition logic.
// These enums let the robot switch between different driver routines and
// starting sides without duplicating code in multiple places.
enum autonroute {
    match_three_pin = 1,
    skills_seven_pin = 2,
    AWP = 3,
    four_pin = 4
};

enum autonside {
    left = 1,
    right = 2
};

extern bool autonIsRuning;

// Dispatches to the selected autonomous routine for the chosen alliance side.
void autonRoute(autonroute route, autonside side = right);