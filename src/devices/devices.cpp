/**
 * @file devices.cpp
 * @brief Hardware instances and implementations of robot subsystems.
 */
#include "4478Y/devices/pneumatics.hpp"
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "4478Y/competition/driverControl.hpp"
#include "pros/abstract_motor.hpp"
#include "4478Y/devices/devices.hpp"

using namespace pros;

/** Competition controller. */
Controller master(E_CONTROLLER_MASTER);
/** Left and right drivetrain motor groups. */
Motor leftF(-11, MotorGearset::blue, MotorUnits::rotations);
Motor leftB(-12, MotorGearset::blue, MotorUnits::rotations);
Motor rightF(19, MotorGearset::blue, MotorUnits::rotations);
Motor rightB(20, MotorGearset::blue, MotorUnits::rotations);
MotorGroup left_mg({-11, -12}, MotorGearset::blue, MotorUnits::rotations);
MotorGroup right_mg({19, 20}, MotorGearset::blue, MotorUnits::rotations);
/** Physical drivetrain dimensions and motor configuration. */
lemlib::Drivetrain drivetrainSettings(&left_mg,
							  &right_mg,
							  11.5,
							  lemlib::Omniwheel::NEW_275,
							  450,
							  8
);
/** Chassis inertial sensor. */
Imu imu(15);
/** Pneumatic output and high-level claw interface. */
adi::DigitalOut clawADI('A');
Pneumatic claw(clawADI);
adi::DigitalOut toggleLockADI('B');
Pneumatic toggleLock(toggleLockADI);
adi::DigitalOut pullToggleADI('C');
Pneumatic pullToggle(pullToggleADI);
/** Four field-facing distance sensors and their shared interface. */
Distance front_sensor(13);
Distance right_sensor(14);
Distance back_sensor(16);
Distance left_sensor(17);
DistanceSensors distanceSensors(front_sensor, right_sensor, back_sensor, left_sensor);
/** Horizontal odometry sensor, cascade motor group, and lift controller. */
Rotation horizontal_sensor(5);
MotorGroup cascadeMotorGroup({1, -2, 9, -10}, MotorGearset::green, MotorUnits::rotations);
Cascade cascade(cascadeMotorGroup);
/** LemLib tracking-wheel and odometry configuration. */
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_sensor, lemlib::Omniwheel::NEW_2, 0.5);
lemlib::OdomSensors odomSensors(nullptr,
								nullptr,
								&horizontal_tracking_wheel,
								nullptr,
								&imu
);

/** Chassis lateral and angular feedback-controller settings. */
lemlib::ControllerSettings lateral_controller(12.0, // Best working value: 9.0
											  0, // Best working value: 0
											  5.0, // Best working value: 4.1
											  3, // Best working value: 3
											  1, // Best working value: 1
											  100, // Best working value: 100
											  3, // Best working value: 3
											  500, // Best working value: 500
											  20 // Best working value: 20
);
lemlib::ControllerSettings angular_controller(2.0, // Best working value: 2.35
											  0, // Best working value: 0
											  10.0, // Best working value: 19.0
											  3,
											  1,
											  100,
											  3,
											  500,
											  0
);

/** Shared chassis controller used by autonomous and driver-control routines. */
lemlib::Chassis chassis(drivetrainSettings,
						lateral_controller,
						angular_controller,
						odomSensors,
						&throttle_curve,
						&steer_curve
);
