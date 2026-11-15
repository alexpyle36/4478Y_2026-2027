/**
 * @file math.cpp
 * @brief Scalar and angle helpers shared across robot subsystems.
 */
#include "4478Y/api.hpp" // IWYU pragma: keep

using namespace pros;

/**
 * @brief Apply one wrap adjustment to a value outside the requested range.
 * @param a Input value.
 * @param min Inclusive lower bound.
 * @param max Exclusive upper bound.
 * @return The adjusted value.
 *
 * Values below `min` are increased by `max`; values at or above `max` are
 * decreased by the interval width. Inputs more than one adjustment away are
 * not fully normalized.
 */
double wrap(const double a, const double min, const double max) {
	if (a < min) return a + max;
	else if (a >= max) return a - std::abs(max - min);
	else return a;
}

/** Wrap a radian angle into [0, 2*pi). */
double wrapRadians(const double angle) {
   return wrap(angle, 0.0, 2.0 * M_PI);
}

/** Wrap a degree angle into [0, 360). */
double wrapDegrees(const double angle) {
   return wrap(angle, 0.0, 360);
}