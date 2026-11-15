#pragma once

/**
 * @file pid.hpp
 * @brief Chassis PID tuning modes and test entry point.
 */
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

/** Selects which chassis controller axis the tuning routine exercises. */
enum PID {
	LATERAL, ///< Test lateral distance tracking.
	ANGULAR, ///< Test heading tracking.
	ALL ///< Run the combined multi-axis test sequence.
};

/**
 * @brief Run a chassis motion test and display its tracking error.
 * @param type Controller axis or sequence of axes to test.
 * @param expected Target distance or heading, depending on `type`.
 */
void PID_tuning(PID type, double expected);

