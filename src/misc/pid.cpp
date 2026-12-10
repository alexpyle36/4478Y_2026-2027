/**
 * @file pid.cpp
 * @brief Chassis motion routines used to evaluate lateral and angular control.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/competition/initialize.hpp"
#include "4478Y/devices/devices.hpp"
#include "4478Y/misc/pid.hpp"
#include <cmath>

using namespace pros;

/**
 * @brief Exercise a chassis controller and expose its tracking error.
 * @param type Controller axis or combined sequence to run.
 * @param expected Target distance or heading, depending on `type`.
 *
 * Run this routine in a safe test area with sufficient clearance for the
 * selected movements.
 */

PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset) : 
	kP(kP), kI(kI), kD(kD), windupRange(windupRange), signFlipReset(signFlipReset) {}

float PID::update(float error) {
	if (fabsf(error) < windupRange && windupRange > 0.0f) {
		integral += error;
	}
	
	const float deltaError = error - prevError;

	if (prevError != 0.0f && std::signbit(error) != std::signbit(prevError) && signFlipReset) {
		integral = 0.0f;
	}

	prevError = error;

	return kP * error + kI * integral + kD * deltaError;
}

void PID::reset() {
	prevError = 0.0f;
	integral = 0.0f;
}

void PID_tuning(const pid_type type, const double expected) {
	chassis.setPose(0, 0, 0);
	Task pidErrorDisp_task(pidErrorDisp_fn);
	switch (type) {
		case LATERAL:
			expectedDistance = expected;
			chassis.moveToPoint(0, expected, 100000);
			chassis.waitUntilDone();
			delay(1000);
			chassis.moveToPoint(0, expected, 100000, {.forwards = false});
			chassis.waitUntilDone();
			delay(1000);
			pidErrorDisp_task.suspend();
			break;
		case ANGULAR:
			expectedHeading = expected;
			chassis.turnToHeading(expected, 100000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
			break;
		case ALL:
			expectedDistance = expected;
			chassis.moveToPoint(0, expected, 100000);
			chassis.turnToHeading(90, 100000);
			chassis.moveToPoint(expected, expected, 100000);
			chassis.turnToHeading(135, 100000);
			chassis.moveToPoint(expected/2, expected/2, 100000);
			chassis.turnToHeading(180, 100000);
			chassis.moveToPoint(expected/2, 0, 100000);
			break;
	}	
}