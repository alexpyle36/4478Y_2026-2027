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
	lemlib::PID pid(3.0, 0, 4.0);
	const int speedLimit = std::min(maxSpeed, 600);
	const double inchesPerMotorRevolution = (3.25 * M_PI) * (3.0 / 4.0);
	const double targetHeading = imu.get_heading();
	const std::uint32_t startTime = pros::millis();
	while (true) {
		const double leftRawPosition = (left_mg.get_position(0) + left_mg.get_position(1)) / 2.0;
		const double rightRawPosition = (right_mg.get_position(0) + right_mg.get_position(1)) / 2.0;
		const double leftPosition = leftRawPosition * inchesPerMotorRevolution;
		const double rightPosition = rightRawPosition * inchesPerMotorRevolution;
		const double averagePosition = (leftPosition + rightPosition) / 2.0;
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
		double velocityRpm = outputInchesPerSecond * 60 / inchesPerMotorRevolution;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		double headingError = targetHeading - imu.get_heading();
		if (headingError > 180) headingError -= 360;
		if (headingError < -180) headingError += 360;
		const int headingCorrection = static_cast<int>(std::round(headingError * 3.0));
		left_mg.move_velocity(std::max(-600, std::min(velocity - headingCorrection, 600)));
		right_mg.move_velocity(std::max(-600, std::min(velocity + headingCorrection, 600)));
		pros::delay(10);
	}
}

void turn(const double targetHeading, const int timeout) {
	const std::uint32_t startTime = pros::millis();
	const double trackWidthInches = 11.5;
	const double inchesPerMotorRevolution = (3.25 * M_PI) * (3.0 / 4.0);
	const double maxTurnRateDegreesPerSecond = 90.0;
	const int maxMotorRpm = 150;
	lemlib::PID pid(4.0, 0, 10.0);
	while (true) {
		const double currentHeading = imu.get_heading();
		double error = targetHeading - currentHeading;
		if (error > 180) error -= 360;
		if (error < -180) error += 360;
		if (std::abs(error) <= 1) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		if (pros::millis() - startTime >= static_cast<std::uint32_t>(timeout)) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		double turnRateDegreesPerSecond = pid.update(static_cast<float>(error));
		turnRateDegreesPerSecond = std::max(
			-maxTurnRateDegreesPerSecond,
			std::min(turnRateDegreesPerSecond, maxTurnRateDegreesPerSecond)
		);
		double velocityRpm = turnRateDegreesPerSecond * M_PI / 180.0 *
			(trackWidthInches / 2.0) * 60.0 / inchesPerMotorRevolution;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		left_mg.move_velocity(std::max(-maxMotorRpm, std::min(velocity, maxMotorRpm)));
		right_mg.move_velocity(std::max(-maxMotorRpm, std::min(-velocity, maxMotorRpm)));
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
	autonRoute(autonroute::match_three_pin, autonquadrant::topBlue);
	/*chassis.setPose(0, 0, 0);
	pid(16, 600, 2500);
	cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	turn(90, 1000);
	pid(24, 600, 5000);
	turn(90, 1000);
	cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	claw.setClaw(Claw::OPEN);
	delay(100);
	pid(-30, 600, 5000);
	turn(180, 1000);
	cascade.score(0, 1000);
	pid(16, 600, 5000);
	claw.setClaw(Claw::CLOSED);
	turn(180, 1000);
	pid(-16, 600, 5000);
	turn(90, 1000);
	cascade.score(1.75, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	pid(30, 600, 5000);
	turn(90, 1000);
	cascade.score(1, 1000);
	claw.setClaw(Claw::OPEN);
	delay(100);
	pid(-30, 600, 5000);*/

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
