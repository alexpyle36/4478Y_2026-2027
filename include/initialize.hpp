#pragma once

// Initialization and display helpers for the competition lifecycle.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep


extern pros::Task mainDisp;

extern const int maxTemp;

// Shows or hides live PID error information for calibration/debugging.
extern double expectedHeading;
extern double expectedDistance;

void pidErrorDisp_fn();

// Initial robot setup and sensor calibration routine.
void initialize_fn();

