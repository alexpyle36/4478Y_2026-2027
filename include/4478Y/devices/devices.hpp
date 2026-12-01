#pragma once

#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/distance.hpp" // IWYU pragma: keep
#include "4478Y/devices/cascade.hpp" // IWYU pragma: keep
#include "4478Y/devices/pneumatics.hpp" // IWYU pragma: keep
#include "pneumatics.hpp"

/** Competition controller used by driver-control and feedback code. */
extern pros::Controller master;
/** Left and right drivetrain motor groups. */
extern pros::MotorGroup left_mg;
extern pros::MotorGroup right_mg;
extern pros::MotorGroup cascadeMotorGroup;
/** Shared lift, claw, toggle, and distance-sensor subsystem instances. */
extern Cascade cascade;
extern Pneumatic claw;
extern Pneumatic pullToggle;
extern Pneumatic toggleLock;
extern DistanceSensors distanceSensors;
/** Shared inertial sensor and LemLib chassis controller. */
extern pros::Imu imu;
extern lemlib::Chassis chassis;

/** Motor-temperature threshold used by status reporting. */
extern const int maxTemp;