#pragma once

/**
 * @file pid.hpp
 * @brief Chassis PID tuning modes and test entry point.
 */
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

/** Selects which chassis controller axis the tuning routine exercises. */
enum pid_type {
	LATERAL, ///< Test lateral distance tracking.
	ANGULAR, ///< Test heading tracking.
	ALL ///< Run the combined multi-axis test sequence.
};

class PID{
	public:
		PID(float kP, float kI, float kD, float windupRange = 0, bool signFlipReset = false);

		float update(float error);

		void reset();
	private:
		const float kP;
        const float kI;
        const float kD;

		const float windupRange;
        const bool signFlipReset;

		float integral = 0.0f;
		float prevError = 0.0f;
};

/**
 * @brief Run a chassis motion test and display its tracking error.
 * @param type Controller axis or sequence of axes to test.
 * @param expected Target distance or heading, depending on `type`.
 */
void PID_tuning(pid_type type, double expected);

