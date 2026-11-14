// TEAM: Robot hardware wiring and subsystem setup.
// This file defines the physical devices that the robot uses: drivetrain, lift,
// claw, controller, and sensors. It is the robot's wiring diagram in software.
// TECH: Motor groups, sensor objects, and chassis configuration are created here
// and exposed as global subsystem instances for the rest of the project.
#include "devices.hpp" // IWYU pragma: keep
#include "lemlib/pid.hpp"
#include "lemlib/util.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace pros;

/*struct Height {
	static constexpr double BASE = 0;
	static constexpr double ONE = 1; // temporary
	static constexpr double TWO = 2; // temporary
	static constexpr double THREE = 3; // temporary
	static constexpr double FOUR = 4; // temporary
	static constexpr double FIVE = 5; // temporary
	static constexpr double SIX = 6; // temporary
	static constexpr double SEVEN = 7; // temporary
	static constexpr double EIGHT = 8; // temporary
	static constexpr double NINE = 9; // temporary
	static constexpr double TEN = 10; // temporary
	static constexpr double ELEVEN = 11; // temporary
	static constexpr double TWELVE = 12; // temporary
	static constexpr double THIRTEEN = 13; // temporary
}*/

const double pinHeight = 6.5;

// Cascade class
Cascade::Cascade(AbstractMotor& motorgroup) : motors(motorgroup) {}

const int startingHeight = 2;

const double Cascade::perimeter = ((0.164 * M_PI) + (((31.0 / 36.0) - 0.164) * 4)) / 1.5;

const int Cascade::maxMotorSpeed() {
	const auto gearings = motors.get_gearing_all();
	if (gearings.empty() || gearings.front() == MotorGears::invalid) return 0;

	const auto gearing = gearings.front();
	for (const auto motorGearing : gearings) {
		if (motorGearing != gearing) return 0;
	}

	if (gearing == MotorGears::red) return 100;
	if (gearing == MotorGears::green) return 200;
	if (gearing == MotorGears::blue) return 600;
	return 0;
}

const int Cascade::inchesToDegrees(const double inches) {
	return std::round((inches * 360) / perimeter);
}

const double Cascade::degreesToInches(const double deg) {
	return (deg * perimeter) / 360;
}

// Raises or lowers the cascade to a target scoring height.
// This is the key lift-control function: it takes a field-friendly height and
// converts it into the exact motor movement needed for the mechanism. It also
// supports scoring offsets used when the robot must line up with pins or goal
// geometry.
// Alliance goal heights: 6, 12

void Cascade::pid(const double target, const int maxSpeed, const int timeout) {
	lemlib::PID pid(2, 0, 5);
	const std::uint32_t startTime = pros::millis();
	while (true) {
		const double error = target - getHeight();
		if (std::abs(error) <= 0.1) {
			brake();
		}
		if (pros::millis() - startTime >= static_cast<std::uint32_t>(timeout)) {
			brake();
		}

		const double outputInchesPerSecond = pid.update(static_cast<float>(error));
		double velocityRpm = outputInchesPerSecond * 60 / perimeter;
		if (std::abs(velocityRpm) < 1) velocityRpm = error > 0 ? 1 : -1;
		const int velocity = static_cast<int>(std::round(velocityRpm));
		motors.move_velocity(std::max(-maxSpeed, std::min(velocity, maxSpeed)));
		pros::delay(10);
	}
}

void Cascade::score(double height, const int timeout, const scoreParams params) {
	
	switch (params.goalType) {
		case Goal::ALLIANCE:
			height += 1;
			break;
		case Goal::NEUTRAL:
			height += 2;
			break;
		case Goal::CENTER:
			height += 3;
			break;
	}
	if (params.inHalfPins) {
		height *= pinHeight / 2;
	}
	const int motorMaxSpeed = maxMotorSpeed();
	const int speedLimit = params.maxspeed == -1
		? motorMaxSpeed
		: std::min(std::abs(params.maxspeed), motorMaxSpeed);
	height = std::max(0.0, height);
	pid(height, speedLimit, timeout);
}	

// Resets the lift's measured zero position so future heights are referenced from
// a known starting point.
void Cascade::setZeroPos(const double inches) {
	motors.set_zero_position_all(inchesToDegrees(inches));
}

// Drives the lift in a direction until told to stop.
// This is used for manual control, while the score() method is for target-based
// scoring moves.
void Cascade::move(const moveParams params) {
	const int maxSpeed = maxMotorSpeed();
	const int speed = params.maxspeed == -1
		? maxSpeed
		: std::min(std::abs(params.maxspeed), maxSpeed);
	motors.move_velocity(params.up ? speed : -speed);
}

// Holds the lift in place instead of letting it coast.
// This makes the lift feel much more controlled during operator input.
void Cascade::brake() {
	motors.set_brake_mode_all(E_MOTOR_BRAKE_HOLD);
	motors.brake();
}

const double Cascade::getHeight() {
	double totalPos = 0.0;
	for (const auto& motor : motors.get_position_all()) {
		totalPos += motor;
	}
	const double averagePos = (totalPos / motors.size()) + startingHeight;
	return degreesToInches(averagePos);
}

const bool Cascade::isOverheated() {
	for (const auto& motor : motors.get_temperature_all()) {
		if (motor >= maxTemp) {
			return true;
		}
	}
	return false;
}

/*--------------------------------------------------------------------------------------*/

Claw::Claw(adi::DigitalOut& pnuematic) : piston(pnuematic) {}

// Updates the pneumatic claw state and stores the new state internally.
// This makes it easy for the rest of the code to toggle the claw without
// re-reading the physical valve directly.
void Claw::setClaw(const clawState state) {
	if (currentClawState != state) {
		currentClawState = state;
		piston.set_value(state);
	}
}

const Claw::clawState Claw::getState() {
	return currentClawState;
}

/*--------------------------------------------------------------------------------------*/

DistanceSensors::DistanceSensors(Distance& f, Distance& r, Distance& b, Distance& l) : front(f), right(r), back(b), left(l) {}

// Polls the selected distance sensor until the robot sees an object in range.
// This effectively turns the sensor into a simple detection trigger for turning
// and field-feature alignment routines. It is a basic object-search loop used
// before aiming a motion toward a target.
void DistanceSensors::findObject_fn() {
	while (true) {
		if (!chassis.isInMotion()) break;
		if (dir == Dist::FRONT) {
			if (front.get_object_size() > 100 && front.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::RIGHT) {
			if (right.get_object_size() > 100 && right.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::BACK) {
			if (back.get_object_size() > 100 && back.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::LEFT) {
			if (left.get_object_size() > 100 && left.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		delay(20);
	}
}

// Rotates the robot through a small window around the target heading while
// checking for an object. This is useful for a sensor sweep that narrows down an
// object's direction before moving toward it.
// In practical terms, this is a "scan then commit" behavior: turn a bit,
// look for the object, and only continue once the robot has a reliable estimate.
void DistanceSensors::turnToFind(const float aproxTheta, const Dist side) {
	dir = side;
	chassis.turnToHeading(aproxTheta - 15, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta + 15, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta, 500);
	findObject_fn();
	chassis.waitUntilDone();
	objectDetected = false;
}

// Estimates the robot's pose using the distance sensors and current chassis
// state. This function tries to reject bad readings by checking whether the
// calculated position is close enough to the current estimate.
// This is a sanity check layer: if the sensor-based pose would drift wildly from
// the current one, we ignore it rather than corrupting the robot's state.
lemlib::Pose DistanceSensors::rayCasting(lemlib::Pose distPose, const bool ignoreError = false) {
    // Variables

    const double C = 3568.7;

    const double fHorOffset = 1; // temp
    const double rHorOffset = 2; // temp
    const double bHorOffset = 3; // temp
    const double lHorOffset = 4; // temp
    const double fVertOffset = 1; // temp
    const double rVertOffset = 2; // temp
    const double bVertOffset = 3; // temp
    const double lVertOffset = 4; // temp

    int frontWall;
    int rightSideOfWall;

    const double fDist = front.get_distance();
    const double rDist = right.get_distance();
    const double bDist = back.get_distance();
    const double lDist = left.get_distance();

    double A;
    double B;

    double distX;
    double distY;

    const double maxLinearError = 5;
    const double maxThetaError = 5;

    // Control structs

    if (chassis.getPose().theta >= 225 && chassis.getPose().theta < 315) frontWall = 4;
    else if (chassis.getPose().theta >= 135 && chassis.getPose().theta < 225) frontWall = 3;
    else if (chassis.getPose().theta >= 45 && chassis.getPose().theta < 135) frontWall = 2;
    else frontWall = 1;

    switch (frontWall) {
        case 1:
            A = fDist + bDist + fVertOffset + bVertOffset;
            B = fHorOffset + bHorOffset;
            if (chassis.getPose().theta < 45) rightSideOfWall = 1;
            else rightSideOfWall = -1;
            break;
        case 2:
            A = rDist + lDist + rVertOffset + lVertOffset;
            B = rHorOffset + lHorOffset;
            if (chassis.getPose().theta < 90) rightSideOfWall = -1;
            else rightSideOfWall = 1;
            break;
        case 3:
            A = bDist + fDist + bVertOffset + fVertOffset;
            B = bHorOffset + fHorOffset;
            if (chassis.getPose().theta < 180) rightSideOfWall = -1;
            else rightSideOfWall = 1;
            break;
        case 4:
            A = lDist + rDist + lVertOffset + rVertOffset;
            B = lHorOffset + rHorOffset;
            if (chassis.getPose().theta < 270) rightSideOfWall = -1;
            else rightSideOfWall = 1;
            break;
    }

    // Math

    const double alpha = std::atan2(B, A);
    const double R = std::sqrt(std::pow(A, 2) + std::pow(B, 2));
    const double distTheta = lemlib::radToDeg(alpha + (rightSideOfWall * std::acos(C / R)));
    switch (frontWall) {
        case 1:
            distX = mmToIn((((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2);
            distY = mmToIn((((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2);
            break;
        case 2:
            distX = mmToIn((((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2);
            distY = mmToIn((((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2);
            break;
        case 3:
            distX = mmToIn((((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2);
            distY = mmToIn((((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2);
            break;
        case 4:
            distX = mmToIn((((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2);
            distY = mmToIn((((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2);
            break;
    }

    // Sanity check

    const double xError = distX - chassis.getPose().x;
    const double yError = distY - chassis.getPose().y;
    const double linearError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
    const double thetaError = lemlib::angleError(chassis.getPose().theta, distTheta, false);
    if (ignoreError || (std::abs(linearError) < maxLinearError && std::abs(thetaError) < maxThetaError)) return lemlib::Pose(distX, distY, distTheta);
	else return distPose;
}

/*--------------------------------------------------------------------------------------*/

// Master controller
Controller master(E_CONTROLLER_MASTER);
// Left motor group
MotorGroup left_mg({-11, -12}, MotorGearset::blue);
// Right motor group
MotorGroup right_mg({19, 20}, MotorGearset::blue);
// Drivetrain settings
lemlib::Drivetrain drivetrainSettings(&left_mg,
							  &right_mg,
							  11.5, // temporary 
							  lemlib::Omniwheel::NEW_325,
							  450,
							  2 // temporary
);
// Imu
Imu imu(15);
// Pneumatic claw
adi::DigitalOut clawADI('A');
// Claw object for controlling the claw pneumatic
Claw claw(clawADI);
// Front distance sensor
Distance front_sensor(13);
// Right distance sensor
Distance right_sensor(14);
// Back distance sensor
Distance back_sensor(16);
// Left distance sensor
Distance left_sensor(17);
// Distance sensor object for controlling the distance sensors
DistanceSensors distanceSensors(front_sensor, right_sensor, back_sensor, left_sensor);
// Horizontal rotation sensor
Rotation horizontal_sensor(5);
// Cascade motor group
MotorGroup cascadeMotorGroup({1, -2, 9, -10}, MotorGearset::green);
// Cascade object for controlling the cascade lift
Cascade cascade(cascadeMotorGroup);
// Horizontal tracking wheel
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_sensor, lemlib::Omniwheel::NEW_2, 0.5);
// Odometry settings
lemlib::OdomSensors odomSensors(nullptr,
								nullptr,
								&horizontal_tracking_wheel,
								nullptr,
								&imu
);

// Lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // Best working value: 12
											  0, // Best working value: 0
											  3.95, // Best working value: 3.95
											  0, // Best working value: 3
											  0, // Best working value: 1
											  0, // Best working value: 100
											  0, // Best working value: 3
											  0, // Best working value: 500
											  0 // Best working value: 20
);
// Angular PID controller
lemlib::ControllerSettings angular_controller(2.35, // Best working value: 2.35
											  0, // Best working value: 0
											  19.0, // Best working value: 19
											  0,
											  1,
											  100,
											  3,
											  500,
											  0
);

// Chassis settiings
lemlib::Chassis chassis(drivetrainSettings,
						lateral_controller,
						angular_controller,
						odomSensors,
						&throttle_curve,
						&steer_curve
);