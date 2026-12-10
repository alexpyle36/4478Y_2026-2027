#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/cascade.hpp"
#include "4478Y/devices/devices.hpp"
#include "4478Y/misc/helperFunctions.hpp"
#include "4478Y/misc/pid.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <type_traits>

using namespace pros;

/** Nominal vertical height represented by one pin unit, in inches. */
const double pinHeight = 6.5;

/** Bind the cascade controller to the supplied lift motor group. */
Cascade::Cascade(AbstractMotor& motorgroup) : motors(motorgroup) {}

const double Cascade::startingHeight = 3.0;

// Spool the lift string wraps around: the 36-tooth gear drives it, but the
// string itself wraps around the FOUR SCREWS set into the gear's holes
// (see photo), NOT around the gear teeth. so the effective spool diameter
// is the diameter of the circle through those screws, plus one screw
// diameter for the string sitting on their outside - MEASURE IT with a
// ruler across opposite screws before trusting any height number.
// 1.2" below is the OLD guess, kept until that measurement is in.
// N does not help here: N's casGoTo() is raw degrees (top 3450 deg) tuned
// on N's own spool, so do NOT copy N's 600/1300/1900 numbers to this bot.
// Photo estimate (Dec 8): string wraps 4x #8 screws in the 36T gear holes,
// adjacent screws ~0.65" apart -> square perimeter ~2.6" + pi*0.164" corners
// = ~3.1" per motor rev -> spool diameter ~3.1/pi = 1.0".
// That makes 1 half-pin (3.25" lift, /3 cascade) ~= 3.1 motor rev,
// 1 pin ~= 6.2 rev, 7 pins ~= 25.3 rev.
// CALIBRATE: run cascade to 10 rev from bottom, measure actual lift.
// If it lifts H inches, real spool = 1.0 * H / 10.3 - plug it in here.
const double spoolDiameterIn = 1.0;
/** Effective lift travel per motor revolution, in inches. */
const double Cascade::perimeter =
	spoolDiameterIn * M_PI;

/** Convert linear lift travel in inches to motor-shaft rotations. */
const double Cascade::inchesToRotations(const double inches) {
	return (inches * 3.0) / perimeter;
}

/** Convert motor-shaft rotations to linear lift travel in inches. */
const double Cascade::rotationsToInches(const double rot) {
	return (rot * perimeter) / 3.0;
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
void Cascade::pid() {
	PID pid(4, 0, 7);
	while (isActive) {
		pros::delay(10);
	}
	const std::uint32_t startTime = pros::millis();
	isActive = true;
	while (true) {
		const double error = pidTarget - getHeightAll();
		if ((std::abs(error) <= 0.1)
				|| (pros::millis() - startTime >= static_cast<std::uint32_t>(pidTimeout))
				|| (isActive == false)) {
			brake();
			isActive = false;
			break;
		}
		const double outputInchesPerSecond = pid.update(static_cast<float>(error));
		// 1 motor rev moves the lift perimeter/3 inches (3-stage cascade),
		// not a full perimeter, so divide by perimeter/3, not perimeter.
		double velocityRpm = outputInchesPerSecond * 60 * 3.0 / perimeter;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		motors.move_velocity(std::max(-pidMaxSpeed, 
												std::min(velocity, pidMaxSpeed)));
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
		height *= 0.4;
		switch (params.goalType) {
		case Goal::ALLIANCE:
			height += 0.35;
			break;
		case Goal::NEUTRAL:
			height += 0.75;
			break;
		case Goal::CENTER:
			height += 1.15;
			break;
		}
	}
	const int motorMaxSpeed = motorMaxRPM(motors);
	const int speedLimit = params.maxspeed == -1
		? motorMaxSpeed
		: std::min(std::abs(params.maxspeed), motorMaxSpeed);
	height = std::max(0.0, height);
	pidTarget = height;
	pidMaxSpeed = speedLimit;
	pidTimeout = timeout;
	waitUntilDone();
	if (params.async) {
		Task pid_task([this]() { motors.move_absolute(pidTarget, pidMaxSpeed); });
	} else {
		motors.move_absolute(pidTarget, pidMaxSpeed);
	}
}	

/** Set all lift motor encoders so the measured mechanism height is `inches`. */
void Cascade::setZeroPos(const double inches) {
	motors.set_zero_position_all(inchesToRotations(inches));
}

/** Apply continuous manual lift motion using the requested direction and limit. */
void Cascade::move(const moveParams params) {
	while (isActive) {
		pros::delay(10);
	}
	const int maxSpeed = motorMaxRPM(motors);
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
double Cascade::getHeightAll(bool inInches) {
	double totalPos = 0.0;
	for (std::size_t i = 0; i < motors.size(); i++) {
		totalPos += motors.get_position(i);
	}
	const double averagePos = (totalPos / motors.size());
	double averagePosInches = rotationsToInches(averagePos) + startingHeight;
	if (inInches) return averagePosInches;
	return averagePos;
}

/** @return Encoder-derived cascade motor height in inches. */
double Cascade::getHeight(int motorIndex, bool inInches) {
	const double pos = motors.get_position(motorIndex);
	const double height = rotationsToInches(pos) + startingHeight;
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

void Cascade::cancelMotion() {
	isActive = false;
	brake();
}

/** @return True when the cascade is actively moving. */
const bool Cascade::isInMotion() {
	return isActive;
}