// TEAM: Shared utility helpers.
// These functions support the robot's math and control logic across multiple
// subsystems.
// TECH: This file contains general-purpose helper functions such as value
// wrapping for angle continuity and other reusable math utilities.
#include "devices.hpp" // IWYU pragma: keep

using namespace pros;

// Wraps a value into a circular range. This is especially useful for angles,
// where 359 degrees should wrap back to 0 instead of continuing past the limit.
// min is inclusive, max is exlusive. It keeps heading math stable when the
// robot crosses the 0/360 boundary.
double wrap(double value, double min, double max) {
	if (value < min) value += max;
	else if (value >= max) value -= std::abs(max - min);
	return value;
}

// Wraps an angle in radians to (0, 2π).
double wrapRadians(double angle) {
   return wrap(angle, 0.0, 2.0 * M_PI);
}

// Wraps an angle in radians to (0, 360).
double wrapDegrees(double angle) {
   return wrap(angle, 0.0, 360);
}