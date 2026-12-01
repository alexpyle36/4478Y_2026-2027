#include "main.h" // IWYU pragma: keep
#include "4478Y/misc/helperFunctions.hpp"
#include "pros/motor_group.hpp"

using namespace pros;

/**
 * @brief Return the supported free-speed limit for the lift motor group.
 * @return Nominal motor velocity in RPM, or zero when gearing is invalid/mixed.
 */
const int motorMaxRPM(const pros::MotorGroup& motors) {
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

