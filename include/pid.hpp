#pragma once

// PID tuning and movement validation utilities.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;

enum PID {
	LATERAL,
	ANGULAR,
	ALL
};

// Runs a simple tuning routine to observe correction behavior for the given axis.
void PID_tuning(PID type, double expected);

