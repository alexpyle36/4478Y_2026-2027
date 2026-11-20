#include "4478Y/api.hpp" // IWYU pragma: keep

/** Nominal vertical height represented by one pin unit, in inches. */
const double pinHeight = 6.5;

/** Bind the cascade controller to the supplied lift motor group. */
Cascade::Cascade(AbstractMotor& motorgroup) : motors(motorgroup) {}

const double Cascade::startingHeight = 3.0;

/** Effective lift travel per motor revolution, in inches. */
const double Cascade::perimeter =
	1.2 * M_PI;

/** Return true when cascade is in motion, false when the lift is stationary. */
bool Cascade::isActive = false;

/**
 * @brief Return the supported free-speed limit for the lift motor group.
 * @return Nominal motor velocity in RPM, or zero when gearing is invalid/mixed.
 */
int Cascade::maxMotorSpeed() {
	const auto gearings = motors.get_gearing_all();
	if (gearings.empty() || gearings.front() == MotorGears::invalid) return 0;

	const auto gearing = gearings.front();
	for (const auto motorGearing : gearings) {
		if (motorGearing != gearing) return 0;
	}

	if (gearing == MotorGears::red) return 100;
	if (gearing == MotorGears::green) return 200;
	if (gearing == MotorGears::blue) return 600;
	return 0;
}

/** Convert linear lift travel in inches to motor-shaft degrees. */
const int Cascade::inchesToDegrees(const double inches) {
	return std::round((inches * 360 * 3.0) / perimeter);
}

/** Convert motor-shaft degrees to linear lift travel in inches. */
const double Cascade::degreesToInches(const double deg) {
	return (deg * perimeter) / (360 * 3.0);
}

/**
 * @brief Run the lift PID loop until the target is reached or time expires.
 * @param target Target height in inches.
 * @param maxSpeed Absolute motor-velocity limit in RPM.
 * @param timeout Maximum controller runtime in milliseconds.
 *
 * PID output is interpreted as linear travel rate, converted to motor RPM, and
 * clamped to the configured motor limit before being sent to the motor group.
 */
void Cascade::pid(const double target, const int maxSpeed, const int timeout) {
	lemlib::PID pid(4, 0, 7);
	while (isActive) {
		pros::delay(10);
	}
	const std::uint32_t startTime = pros::millis();
	isActive = true;
	while (true) {
		const double error = target - getHeightAll();
		if (std::abs(error) <= 0.1) {
			brake();
			isActive = false;
			break;
		}
		if (pros::millis() - startTime >= static_cast<std::uint32_t>(timeout)) {
			brake();
			isActive = false;
			break;
		}
		const double outputInchesPerSecond = pid.update(static_cast<float>(error));
		double velocityRpm = outputInchesPerSecond * 60 / perimeter;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		motors.move_velocity(std::max(-maxSpeed, std::min(velocity, maxSpeed)));
		pros::delay(10);
	}
}

/**
 * @brief Convert a scoring request to inches and move the cascade to that height.
 * @param height Requested target height.
 * @param timeout Maximum PID runtime in milliseconds.
 * @param params Goal offset, half-pin conversion, and speed-limit options.
 */
void Cascade::score(double height, const int timeout, const scoreParams params) {
	if (params.inHalfPins) {
		switch (params.goalType) {
		case Goal::ALLIANCE:
			height += 1;
			break;
		case Goal::NEUTRAL:
			height += 2;
			break;
		case Goal::CENTER:
			height += 3;
			break;
		}
		height *= pinHeight / 2;
	}
	const int motorMaxSpeed = maxMotorSpeed();
	const int speedLimit = params.maxspeed == -1
		? motorMaxSpeed
		: std::min(std::abs(params.maxspeed), motorMaxSpeed);
	height = std::max(0.0, height);
	pid(height, speedLimit, timeout);
}	

/** Set all lift motor encoders so the measured mechanism height is `inches`. */
void Cascade::setZeroPos(const double inches) {
	motors.set_zero_position_all(inchesToDegrees(inches));
}

/** Apply continuous manual lift motion using the requested direction and limit. */
void Cascade::move(const moveParams params) {
	while (isActive) {
		pros::delay(10);
	}
	const int maxSpeed = maxMotorSpeed();
	const int speed = params.maxspeed == -1
		? maxSpeed
		: std::min(std::abs(params.maxspeed), maxSpeed);
	motors.move_velocity(params.up ? speed : -speed);
}

/** Apply the hold-brake mode and stop the cascade motors. */
void Cascade::brake() {
	motors.set_brake_mode_all(E_MOTOR_BRAKE_HOLD);
	motors.brake();
}

/** @return Encoder-derived average cascade height in inches. */
double Cascade::getHeightAll() {
	double totalPos = 0.0;
	for (const auto& motor : motors.get_position_all()) {
		totalPos += motor;
	}
	const double averagePos = (totalPos / motors.size());
	const double height = degreesToInches(averagePos) + startingHeight;
	return height;
}

/** @return Encoder-derived cascade motor height in inches. */
double Cascade::getHeight(int motorIndex) {
	const double pos = motors.get_position(motorIndex);
	const double height = degreesToInches(pos) + startingHeight;
	return height;
}

/** @return True when any cascade motor reaches the configured temperature limit. */
bool Cascade::isOverheated() {
	for (const auto& motor : motors.get_temperature_all()) {
		if (motor >= maxTemp) {
			return true;
		}
	}
	return false;
}

/** Block until the cascade motion is complete. */
void Cascade::waitUntilDone() {
	while (isActive) {
		pros::delay(10);
	}
}

/** @return True when the cascade is actively moving. */
const bool Cascade::isInMotion() {
	return isActive;
}