// TEAM: Drive tuning and PID testing.
// These routines help tune the chassis so it moves smoothly and responds well to
// target commands before a match.
// TECH: This file executes lateral and angular movement tests to evaluate PID
// behavior and diagnose over/under-correction in drivetrain control.
#include "devices.hpp"

using namespace pros;

// Runs a short movement test for a selected PID axis.
// This helps identify whether the robot is under- or over-correcting in a given
// direction or turn profile. It is a compact tuning procedure that gives useful
// feedback without requiring a full debugging setup.
void PID_tuning(const PID type, const double expected) {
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