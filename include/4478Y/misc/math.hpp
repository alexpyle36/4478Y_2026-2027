#pragma once

/**
 * @file math.hpp
 * @brief Shared scalar and angle utility declarations.
 */
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

using namespace pros;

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

/** Number of millimeters per inch, used by distance-sensor geometry. */
constexpr double MMTOIN = 25.4;