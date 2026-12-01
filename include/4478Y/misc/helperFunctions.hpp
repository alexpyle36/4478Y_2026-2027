#pragma once

#include "main.h" // IWYU pragma: keep

/** @return Maximum velocity supported by the configured motor gearing. */
const int motorMaxRPM(const pros::MotorGroup& motors);