#pragma once

/**
 * @file initialize.hpp
 * @brief Startup, telemetry, and PID-error display interfaces.
 */
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep


/** Background LCD and controller telemetry task. */
extern pros::Task mainDisp;

/** Motor-temperature threshold used by status reporting. */
extern const int maxTemp;

/** Setpoints consumed by the PID tuning telemetry task. */
extern double expectedHeading;
extern double expectedDistance;

/** Background task that reports heading and distance tuning error. */
void pidErrorDisp_fn();

/** Initialize displays, calibrate the chassis, and configure startup devices. */
void initialize_fn();
