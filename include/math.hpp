#pragma once

// Utility helpers used by robot movement and filtering logic.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

using namespace pros;

// Wraps a value into the range [min, max), preserving continuity for angles.
double wrap(const double a, const double min, const double max);

double wrapRadians(const double angle);

double wrapDegrees(const double angle);

const double mmToIn(const double a);