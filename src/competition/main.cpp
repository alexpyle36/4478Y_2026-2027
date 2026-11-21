/**
 * @file main.cpp
 * @brief PROS competition callbacks and mode-level task orchestration.
 */
 #include "4478Y/api.hpp" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"

using namespace pros;

/**
 * @brief Perform one-time robot setup at program startup.
 *
 * PROS invokes this before the competition callbacks. Keep initialization
 * bounded so sensor calibration and subsystem setup finish promptly.
 */

void pid(const double target, const int maxSpeed, const int timeout) {
	left_mg.tare_position_all();
	right_mg.tare_position_all();
	lemlib::PID pid(10, 0, 2);
	const double targetHeading = imu.get_heading();
	const std::uint32_t startTime = pros::millis();
	while (true) {
		double averagePosition = ((left_mg.get_position(0) + left_mg.get_position(1) + right_mg.get_position(0) + right_mg.get_position(1)) / 4.0);
		averagePosition *= ((3.25 * M_PI) * (3.0 / 4.0)) / 360.0;
		const double error = target - averagePosition;
		if (std::abs(error) <= 0.1) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		if (pros::millis() - startTime >= static_cast<std::uint32_t>(timeout)) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		const double outputInchesPerSecond = pid.update(static_cast<float>(error));
		double velocityRpm = outputInchesPerSecond * 60 / ((3.25 * M_PI) * (3.0/4.0));
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		double headingError = targetHeading - imu.get_heading();
		if (headingError > 180) headingError -= 360;
		if (headingError < -180) headingError += 360;
		const int headingCorrection = static_cast<int>(std::round(headingError * 3.0));
		left_mg.move_velocity(std::max(-maxSpeed, std::min(velocity - headingCorrection, maxSpeed)));
		right_mg.move_velocity(std::max(-maxSpeed, std::min(velocity + headingCorrection, maxSpeed)));
		pros::delay(10);
	}
}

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
	//autonRoute(autonroute::match_three_pin, autonquadrant::topBlue);
	chassis.setPose(0, 0, 0);
	pid(16, 600, 1000);
	cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	chassis.turnToHeading(90, 1000);
	pid(24, 600, 5000);
	chassis.turnToHeading(90, 1000);
	cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	claw.setClaw(Claw::OPEN);
	delay(100);
	pid(-30, 600, 5000);
	chassis.turnToHeading(180, 1000);
	cascade.score(0, 1000);
	pid(16, 600, 5000);
	claw.setClaw(Claw::CLOSED);
	chassis.turnToHeading(180, 1000);
	pid(-16, 600, 5000);
	chassis.turnToHeading(90, 1000);
	cascade.score(1.75, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	pid(30, 600, 5000);
	chassis.turnToHeading(90, 1000);
	cascade.score(1, 1000);
	claw.setClaw(Claw::OPEN);
	delay(100);
	pid(-30, 600, 5000);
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
