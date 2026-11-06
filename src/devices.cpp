// TEAM: Robot hardware wiring and subsystem setup.
// This file defines the physical devices that the robot uses: drivetrain, lift,
// claw, controller, and sensors. It is the robot's wiring diagram in software.
// TECH: Motor groups, sensor objects, and chassis configuration are created here
// and exposed as global subsystem instances for the rest of the project.
#include "devices.hpp"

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
};*/

// Cascade class
Cascade::Cascade(AbstractMotor& motorgroup) : motors(motorgroup) {}

double Cascade::perimeter = ((0.164 * M_PI) + (((31.0 / 36.0) - 0.164) * 4));

int Cascade::maxMotorSpeed() {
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

int Cascade::inchesToDegrees(double inches) {
	return std::round((inches * 360) / perimeter);
}

double Cascade::degreesToInches(double deg) {
	return (deg * perimeter) / 360;
}

// Raises or lowers the cascade to a target scoring height.
// This is the key lift-control function: it takes a field-friendly height and
// converts it into the exact motor movement needed for the mechanism. It also
// supports scoring offsets used when the robot must line up with pins or goal
// geometry.
void Cascade::score(double height, scoreParams params) {// One half pin/cup is 3.25 inches
	if (params.inHalfPins) {
		height *= 3.25;
		if (params.goalType == Goal::ALLIANCE) height += 3.25;
		else if (params.goalType == Goal::NEUTRAL) height += 5.8;
		else height += 8.7;
	}
	const int maxSpeed = maxMotorSpeed();
	const int speed = params.maxspeed == -1
		? maxSpeed
		: std::min(std::abs(params.maxspeed), maxSpeed);
	motors.move_absolute(inchesToDegrees(height), maxSpeed);
}	

// Resets the lift's measured zero position so future heights are referenced from
// a known starting point.
void Cascade::setZeroPos(double inches) {
	motors.set_zero_position_all(inchesToDegrees(inches));
}

// Drives the lift in a direction until told to stop.
// This is used for manual control, while the score() method is for target-based
// scoring moves.
void Cascade::move(moveParams params) {
	const int maxSpeed = maxMotorSpeed();
	const int speed = params.maxspeed == -1
		? maxSpeed
		: std::min(std::abs(params.maxspeed), maxSpeed);
	motors.move_velocity(params.up ? speed : -speed);
}

// Holds the lift in place instead of letting it coast.
// This makes the lift feel much more controlled during operator input.
void Cascade::brake(/*brakeParams params*/) {
	motors.set_brake_mode_all(E_MOTOR_BRAKE_HOLD);
	motors.brake();
	/*if (params.snapToPin) {
		double height = Cascade::getHeight();
		double div = 3.25;
		double sub;
		if (params.goalType == Goal::ALLIANCE) {
			sub = 3.25;
		}
		else if (params.goalType == Goal::NEUTRAL) {
			sub = 5.8;
		}
		else {
			sub = 8.7;
		}
		height -= sub;
		height /= div;
		int i = 0;
		while ((i * div + sub) < height) {
			i++;
		}
		if (((i * div + sub) - height) < (height - ((i - 1) * div))) {
			Cascade::score((i * div + sub), {.inHalfPins = true});
		} else {
			Cascade::score(std::max(0.0, (i - 1) * div), {.inHalfPins = true});
		}
	}*/
}

double Cascade::getHeight() {
	double totalPos = 0;
	for (int i = 0; i < motors.size(); i++) {
		totalPos += motors.get_position(i);
	}
	return degreesToInches(totalPos / motors.get_position_all().size());;
}

/*--------------------------------------------------------------------------------------*/

Claw::Claw(adi::DigitalOut& pnuematic) : piston(pnuematic) {}

// Updates the pneumatic claw state and stores the new state internally.
// This makes it easy for the rest of the code to toggle the claw without
// re-reading the physical valve directly.
void Claw::setClaw(clawState state) {
	currentClawState = state;
	piston.set_value(state);
}

Claw::clawState Claw::getState() {
	return currentClawState;
}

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
// Cascade motor group
MotorGroup cascadeMotorGroup({1, -2, 9, -10}, MotorGearset::green);
// Cascade object for controlling the cascade lift
Cascade cascade(cascadeMotorGroup);
// Odometry settings
	lemlib::OdomSensors odomSensors(nullptr,
								nullptr,
								nullptr,
								nullptr,
								&imu
);
// Lateral PID controller
lemlib::ControllerSettings lateral_controller(12, // Best working value: 20
											  0, // Best working value: 0
											  3.95, // Best working value: 5
											  0, // Best working value: 3
											  0, // Best working value: 1
											  0, // Best working value: 100
											  0, // Best working value: 3
											  0, // Best working value: 500
											  20 // Best working value: 20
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
// Input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(3, // Out of 127
                                      12, // Out of 127
                                      1.015
);
// Input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(4, // Out of 127
                                   12, // Out of 127
                                   1.08
);
// Chassis settiings
lemlib::Chassis chassis(drivetrainSettings,
						lateral_controller,
						angular_controller,
						odomSensors,
						&throttle_curve,
						&steer_curve
);