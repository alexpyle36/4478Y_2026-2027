#pragma once

// Distance sensor and object-detection helpers.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

enum Dist {
    FRONT,
    RIGHT,
    BACK,
    LEFT
};

// A basic localization routine that rotates towards a target heading and looks
// for an object on the selected side of the robot.
void turnToFind(float aproxTheta);

// Computes a corrected pose using the distance sensors.
lemlib::Pose rayCasting();