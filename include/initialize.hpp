#pragma once

// Initialization and display helpers for the competition lifecycle.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep


extern pros::Task mainDisp;
extern pros::Task pidErrorDisp_task;

extern bool pidOn;

extern const int maxTemp;

// Shows or hides live PID error information for calibration/debugging.
void pidErrorDisp(const double expectedTheta, const double expectedDist);
void pidErrorDisp();

// Initial robot setup and sensor calibration routine.
void initialize_fn();