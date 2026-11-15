#pragma once

/**
 * @file drivercontrol.hpp
 * @brief Driver-input processing and teleoperated drive configuration.
 */
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

/** Input response curve applied to the driver's forward/backward stick. */
extern lemlib::ExpoDriveCurve throttle_curve;
/** Input response curve applied to the driver's steering stick. */
extern lemlib::ExpoDriveCurve steer_curve;

/** Poll controller buttons and command the claw and cascade lift. */
void buttons_fn();

/** Convert the left and right stick axes into tank-drive commands. */
void joysticks();