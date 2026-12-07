#pragma once

/**
 * @file math.hpp
 * @brief Shared scalar and angle utility declarations.
 */
#include <numbers>

/**
 * @brief Apply one wrap adjustment to a value outside the requested range.
 * @param a Value to wrap.
 * @param min Inclusive lower bound.
 * @param max Exclusive upper bound.
 * @return The value after at most one wrap adjustment.
 *
 * Values below `min` are increased by `max`; values at or above `max` are
 * decreased by the interval width. Inputs more than one adjustment away are
 * not fully normalized.
 */
double wrap(double a, double min, double max);

/** Wrap an angle in radians into the interval [0, 2*pi). */
double wrapRadians(double angle);

/** Wrap an angle in degrees into the interval [0, 360). */
double wrapDegrees(double angle);

/** Number of inches per millimeter, used by distance-sensor geometry. */
constexpr double MM_TO_IN = 1.0 / 25.4;

/** Number of millimeters per inch, used by distance-sensor geometry. */
constexpr double IN_TO_MM = 25.4;

/** Number of degrees per radian, used by trigonometry. */
constexpr float DEG_TO_RAD = (std::numbers::pi_v<float> / 180.0f);

/** Number of radians per degree, used by trigonometry. */
constexpr float RAD_TO_DEG = (180.0f / std::numbers::pi_v<float>);