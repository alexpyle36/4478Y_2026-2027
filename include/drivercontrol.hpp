#pragma once

// Driver-control helpers for controller input and operator actions.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

extern lemlib::ExpoDriveCurve throttle_curve;
extern lemlib::ExpoDriveCurve steer_curve;

// Handles button-based actions such as claw toggles and cascade movement.
void buttons_fn();

// Converts controller stick inputs into tank-drive chassis commands.
void joysticks();

extern pros::Task buttons;