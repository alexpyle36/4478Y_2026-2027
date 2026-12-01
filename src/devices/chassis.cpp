#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"
#include "4478Y/devices/chassis.hpp"
#include "4478Y/misc/helperFunctions.hpp"
#include "4478Y/misc/math.hpp"
#include "4478Y/misc/pid.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

using namespace pros;

constexpr float WHEEL_DIAMETER = 3.25f;
constexpr float RPM = 450.0f;



void drive(const float target, const driveParams params = {}) {
	int targetHeading = imu.get_heading();
	const int motorRPM = motorMaxRPM(left_mg);
	const float gearRatio = RPM / motorRPM;
	const float motorDegToIn = (WHEEL_DIAMETER * std::numbers::pi_v<float>) / 360.0f * gearRatio;
	PID pid(3.0, 0, 4.0);
	const int speedLimit = std::min(params.maxSpeed, motorMaxRPM(left_mg));
	const float inchesPerMotorRevolution = (3.25 * M_PI) * (3.0 / 4.0);
	float leftPrevPosition = 
		(left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
	float rightPrevPosition = 
		(right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;
	const std::uint32_t startTime = pros::millis();
	while (true) {
		const float leftCurPosition = 
			(left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
		const float rightCurPosition = 
			(right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;

		const float leftDeltaPosition = leftCurPosition - leftPrevPosition;
		const float rightDeltaPosition = rightCurPosition - rightPrevPosition;

		const float leftPosition = leftDeltaPosition * inchesPerMotorRevolution;
		const float rightPosition = rightDeltaPosition * inchesPerMotorRevolution;

		const float averagePosition = (leftPosition + rightPosition) / 2.0f;

		const float error = target - averagePosition;

		if (std::abs(error) <= 0.1f) {
			left_mg.brake();
			right_mg.brake();
			break;
		}

		if (pros::millis() - startTime >= params.timeout) {
			left_mg.brake();
			right_mg.brake();
			break;
		}

		const float outputInchesPerSecond = pid.update(static_cast<float>(error));
		float velocityRpm = outputInchesPerSecond * 60 / inchesPerMotorRevolution;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		float headingError = targetHeading - imu.get_heading();
		if (headingError > 180) headingError -= 360;
		if (headingError < -180) headingError += 360;
		const int headingCorrection = static_cast<int>(std::round(headingError * 3.0));
		left_mg.move_velocity(std::max(-speedLimit, 
									 std::min(velocity - headingCorrection, speedLimit)));
		right_mg.move_velocity(std::max(-speedLimit, 
									  std::min(velocity + headingCorrection, speedLimit)));
		leftPrevPosition = leftCurPosition;
		rightPrevPosition = rightCurPosition;
		pros::delay(10);
	}
}

void turnTo(const float targetHeading, const turnParams params = {}) {
	const int speedLimit = std::min(params.maxSpeed, motorMaxRPM(left_mg));
	const std::uint32_t startTime = pros::millis();
	PID pid(3.0, 0, 10.0);
	while (true) {
		const float currentHeading = imu.get_heading();
		const float error = wrap(targetHeading - currentHeading, -180, 180);
		if (std::abs(error) <= 1) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		if (pros::millis() - startTime >= static_cast<std::uint32_t>(params.timeout)) {
			left_mg.brake();
			right_mg.brake();
			break;
		}
		const int velocity = static_cast<int>(std::round(pid.update(error)));
		left_mg.move_velocity(std::max(-speedLimit, 
									 std::min(velocity, speedLimit)));
		right_mg.move_velocity(std::max(-speedLimit, 
									  std::min(-velocity, speedLimit)));
		pros::delay(10);
	}
}

std::array<float, 3> coords({0.0f, 0.0f, 0.0f});

void coordinateTracking() {
	const int motorRPM = motorMaxRPM(left_mg);
	const float gearRatio = RPM / motorRPM;
	const float motorDegToIn = (WHEEL_DIAMETER * std::numbers::pi_v<float>) / 360.0f * gearRatio;
	float prevX = coords.at(0);
	float prevY = coords.at(1);
	float prevLeft = (left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
	float prevRight = (right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;
	float prevTheta = imu.get_rotation() * DEG_TO_RAD;
	std::uint32_t currentTime = millis();
	while (true) {
		const float curTheta = imu.get_rotation() * DEG_TO_RAD;
		const float curLeft = (left_mg.get_position(0) + left_mg.get_position(1)) / 2.0f;
		const float curRight = (right_mg.get_position(0) + right_mg.get_position(1)) / 2.0f;

		const float deltaLeft = curLeft - prevLeft;
		const float deltaRight = curRight - prevRight;
		const float deltaTheta = curTheta - prevTheta;

		const float leftInches = deltaLeft * motorDegToIn;
		const float rightInches = deltaRight * motorDegToIn;
		
		const float totalDist = ((leftInches + rightInches) / 2.0f);

		const float R = (fabsf(deltaTheta) < 1e-6f) ? totalDist : (totalDist / deltaTheta);

		const float deltaX = (fabsf(deltaTheta) < 1e-6f) 
							 ? R * std::sinf(curTheta)
							 : R * (std::cosf(prevTheta) - std::cosf(curTheta));
		const float deltaY = (fabsf(deltaTheta) < 1e-6f) 
							 ? R * std::cosf(curTheta)
							 : R * (std::sinf(curTheta) - std::sinf(prevTheta));
		
			const float curX = prevX + (deltaX);
		const float curY = prevY + (deltaY);

		coords.at(0) = curX;
		coords.at(1) = curY;
		coords.at(2) = curTheta / DEG_TO_RAD;

		prevX = curX;
		prevY = curY;
		prevLeft = curLeft;
		prevRight = curRight;
		prevTheta = curTheta;
		pros::Task::delay_until(&currentTime, 20);
	}
}