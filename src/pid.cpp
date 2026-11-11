// TEAM: Drive tuning and PID testing.
// These routines help tune the chassis so it moves smoothly and responds well to
// target commands before a match.
// TECH: This file executes lateral and angular movement tests to evaluate PID
// behavior and diagnose over/under-correction in drivetrain control.
#include "devices.hpp"

using namespace pros;

// Lateral PID controller
lemlib::ControllerSettings lateral_controller(12, // Best working value: 20
											  0, // Best working value: 0
											  3.95, // Best working value: 5
											  0, // Best working value: 3
											  0, // Best working value: 1
											  0, // Best working value: 100
											  0, // Best working value: 3
											  0, // Best working value: 500
											  20 // Best working value: 20
);
// Angular PID controller
lemlib::ControllerSettings angular_controller(2.35, // Best working value: 2.35
											  0, // Best working value: 0
											  19.0, // Best working value: 19
											  0,
											  1,
											  100,
											  3,
											  500,
											  0
);

// Runs a short movement test for a selected PID axis.
// This helps identify whether the robot is under- or over-correcting in a given
// direction or turn profile. It is a compact tuning procedure that gives useful
// feedback without requiring a full debugging setup.
void PID_tuning(PID type, double expected) {
	chassis.setPose(0, 0, 0);
	switch (type) {
		case LATERAL:
			pidErrorDisp(0, expected);
    		chassis.moveToPoint(0, expected, 100000);
			chassis.waitUntilDone();
			delay(2000);
			pidErrorDisp();
    		//chassis.moveToPoint(0, expected, 100000);
			break;
		case ANGULAR:
			pidErrorDisp(expected, 0);
			chassis.turnToHeading(expected, 100000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
			break;
		case ALL:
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