#pragma once

// Utility helpers used by robot movement and filtering logic.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

using namespace pros;

// Wraps a value into the range [min, max), preserving continuity for angles.
double wrap(double a, double min, double max);

double wrapRadians(double angle);

double wrapDegrees(double angle);

constexpr double MMTOIN = 25.4;