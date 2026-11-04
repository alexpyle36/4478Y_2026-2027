#pragma once

enum autonroute {
    match_three_pin = 1,
    skills_seven_pin = 2,
    AWP = 3
};

enum autonside {
    left = 1,
    right = 2
};

void autonRoute(autonroute route, autonside side = right);