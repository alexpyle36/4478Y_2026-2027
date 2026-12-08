/**
 * @file main.cpp
 * @brief PROS competition callbacks and mode-level task orchestration.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/api.hpp" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"
#include "4478Y/devices/pneumatics.hpp"
#include "4478Y/misc/motionControl.hpp"
#include "lemlib/util.hpp"
#include <cmath>
#include <numbers>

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

/*constexpr float WHEEL_DIAMETER = 2.75f;
constexpr float RPM = 450.0f;
constexpr float TRACK_WIDTH = 11.5f;

struct pidParams{
	int maxSpeed = 600;
	std::uint32_t timeout = 60000;
};
 
void drive(const float target, const pidParams params = {}) {
	float targetHeading = imu.get_heading();
	const int motorRPM = motorMaxRPM(left_mg);
	const float gearRatio = RPM / motorRPM;
	const float motorDegToIn = (WHEEL_DIAMETER * std::numbers::pi_v<float>) / 360.0f * gearRatio;
	const float inToMotorDeg = 1.0f / motorDegToIn;
	int errorCount = 0;
	lemlib::PID pid(3.0, 0, 4.0);
	const int speedLimit = std::min(params.maxSpeed, motorMaxRPM(left_mg));
	
	const float leftStartPos = 
		(left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
	const float rightStartPos = 
		(right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;

	const std::uint32_t startTime = pros::millis();
	std::uint32_t delayTime = pros::millis();

	while (true) {
		const float leftCurPosition = 
			(left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
		const float rightCurPosition = 
			(right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;

		const float leftDeltaPosition = leftCurPosition - leftStartPos;
		const float rightDeltaPosition = rightCurPosition - rightStartPos;

		const float leftPosition = leftDeltaPosition * motorDegToIn;
		const float rightPosition = rightDeltaPosition * motorDegToIn;

		const float averagePosition = (leftPosition + rightPosition) / 2.0f;

		const float error = target - averagePosition;

		if (std::abs(error) <= 0.1f) {
			errorCount += 1;
			if (errorCount >= 5) {
				left_mg.brake();
				right_mg.brake();
				break;
			}
		} else errorCount = 0;

		if (pros::millis() - startTime >= params.timeout) {
			left_mg.brake();
			right_mg.brake();
			break;
		}

		const float outputInchesPerSecond = pid.update(error);
		float velocityRpm = outputInchesPerSecond * inToMotorDeg / 6.0f;
		if (std::abs(error) > 0.1f && std::abs(velocityRpm) < 8) velocityRpm = error > 0 ? 8 : -8;
		const int velocity = std::round(velocityRpm);
		float headingError = lemlib::angleError(targetHeading, imu.get_heading(), false);
		const int headingCorrection = std::round(headingError * 3.0f);
		left_mg.move_velocity(std::max(-speedLimit, 
									 std::min(velocity + headingCorrection, speedLimit)));
		right_mg.move_velocity(std::max(-speedLimit, 
									  std::min(velocity - headingCorrection, speedLimit)));
		static int tick = 0;
		if (++tick % 5 == 0) {
			master.print(2,0, "avg:%.2f err:%.2f vel:%d\n",
				averagePosition, error, velocity);
		}
		Task::delay_until(&delayTime, 10);
	}
}

void turnTo(const float targetHeading, const pidParams params = {}) {
	const int motorRPM = motorMaxRPM(left_mg);
	const float gearRatio = RPM / motorRPM;
	const float motorDegToIn = (WHEEL_DIAMETER * std::numbers::pi_v<float>) / 360.0f * gearRatio;
	const float inToMotorDeg = 1.0f / motorDegToIn;
	const int speedLimit = std::min(params.maxSpeed, motorMaxRPM(left_mg));
	int errorCount = 0;
	lemlib::PID pid(3.0, 0, 10.0);
	const std::uint32_t startTime = pros::millis();
	std::uint32_t delayTime = pros::millis();
	while (true) {
		const float currentHeading = imu.get_heading();
		const float error = lemlib::angleError(targetHeading, currentHeading, false);
		if (std::abs(error) <= 1.0f) {
			errorCount += 1;
			if (errorCount >= 5) {
				left_mg.brake();
				right_mg.brake();
				break;
			}
		} else errorCount = 0;

		if (pros::millis() - startTime >= params.timeout) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		
		const float turnRads = lemlib::degToRad(pid.update(error));
		const float turnInches = turnRads * (TRACK_WIDTH / 2.0f);
		const float turnMDPS = turnInches * inToMotorDeg;
		int turnRPM = std::round(turnMDPS / 6.0f);
		if (std::abs(error) > 1.0f && std::abs(turnRPM) < 8) turnRPM = error > 0 ? 8 : -8;

		left_mg.move_velocity(std::max(-speedLimit, 
									 std::min(turnRPM, speedLimit)));
		right_mg.move_velocity(std::max(-speedLimit, 
									  std::min(-turnRPM, speedLimit)));
		Task::delay_until(&delayTime, 10);
	}
}*/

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
	drivePIDDegrees(1333); // 24 inches in motor degrees (2.75" wheel, 36:48 gearing)
	/*claw.setState(Pneumatic::CLOSED);
	chassis.setPose(0, 8, 0);
	chassis.moveToPoint(0, 24, 1000);
	cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	chassis.turnToHeading(90, 1000, {}, false);
	chassis.moveToPoint(24, 24, 1500, {}, false);
	chassis.turnToHeading(90, 1000, {}, false);
	cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	claw.setState(Pneumatic::OPEN);
	delay(100);
	chassis.moveToPoint(-6, 24, 1500, {.forwards = false}, false);
	chassis.turnToHeading(180, 1000, {}, false);
	cascade.score(0, 1000);
	chassis.moveToPoint(-6, 8, 1500, {}, false);
	claw.setState(Pneumatic::CLOSED);
	chassis.turnToHeading(180, 1000, {}, false);
	chassis.moveToPoint(-6, 24, 1500, {.forwards = false}, false);
	chassis.turnToHeading(90, 1000, {}, false);
	cascade.score(1.75, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	chassis.moveToPoint(24, 24, 1500, {}, false);
	chassis.turnToHeading(90, 1000, {}, false);
	cascade.score(1, 1000);
	cascade.waitUntilDone();
	claw.setState(Pneumatic::OPEN);
	delay(100);
	chassis.moveToPoint(-6, 24, 1500, {.forwards = false}, false);*/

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
}