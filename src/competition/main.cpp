/**
 * @file main.cpp
 * @brief PROS competition callbacks and mode-level task orchestration.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/api.hpp" // IWYU pragma: keep

using namespace pros;

/**
 * @brief Perform one-time robot setup at program startup.
 *
 * PROS invokes this before the competition callbacks. Keep initialization
 * bounded so sensor calibration and subsystem setup finish promptly.
 */

void initialize() {
	initialize_fn();
}

/**
 * @brief Disabled-mode callback.
 *
 * This callback is intentionally empty; no mechanism commands are issued while
 * the robot is disabled.
 */
void disabled() {

}

/**
 * @brief Competition-specific setup performed before the robot is enabled.
 *
 * This callback is currently unused and is reserved for setup such as an
 * autonomous selector.
 */
void competition_initialize() {

}

/**
 * @brief Execute the currently configured autonomous startup action.
 *
 * The autonomous route dispatch is not currently enabled here; this callback
 * marks autonomous active and commands the cascade to its starting target.
 */
void autonomous() {
	autonIsRuning = true;
	//cascade.score(1, 10000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	//cascade.score(0, 1000);
	autonRoute(autonroute::match_three_pin, autonquadrant::topBlue);
	/*chassis.setPose(0, 0, 0);
	drive(16, 600, 2500);
	cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	turnTo(90, 1000);
	drive(24, 600, 5000);
	turnTo(90, 1000);
	cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	claw.setClaw(Claw::OPEN);
	delay(100);
	drive(-30, 600, 5000);
	turnTo(180, 1000);
	cascade.score(0, 1000);
	drive(16, 600, 5000);
	claw.setClaw(Claw::CLOSED);
	turnTo(180, 1000);
	drive(-16, 600, 5000);
	turnTo(90, 1000);
	cascade.score(1.75, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	drive(30, 600, 5000);
	turnTo(90, 1000);
	cascade.score(1, 1000);
	claw.setClaw(Claw::OPEN);
	delay(100);
	drive(-30, 600, 5000);*/

}

/**
 * @brief Run the driver-control loop.
 *
 * Controller axes are sampled continuously for drivetrain commands while a
 * separate task processes mechanism buttons.
 */
void opcontrol() {
	autonIsRuning = false;
	chassis.cancelMotion();
	Task buttons(buttons_fn);
	while (true) {
		joysticks();
		delay(20);
	}
	buttons.suspend();
}
