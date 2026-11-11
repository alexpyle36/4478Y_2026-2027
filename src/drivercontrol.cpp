// TEAM: Teleop and manual control layer.
// This file translates driver input into robot commands such as drivetrain motion,
// claw toggles, and lift movement. It is the human-to-robot interface.
// TECH: Controller inputs are read here and converted into tank-drive and motor
// control calls in a periodic loop.
#include "devices.hpp"

using namespace pros;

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

// Reads the controller buttons and performs the robot's operator actions.
// This loop is the main bridge between the gamepad and the subsystem logic.
// It decides when to open/close the claw, move the cascade lift, and hold the
// mechanism in place when no button is being pressed.
void buttons_fn() {
	// State for button effects (1 = Alliance, 2 = Neutral, 3 = Center)
	// Goal GoalType = Goal::ALLIANCE;
	
	while (true) {
		bool buttonL1 = master.get_digital(E_CONTROLLER_DIGITAL_L1); // Bool for controller button "L1"
		bool buttonR1 = master.get_digital(E_CONTROLLER_DIGITAL_R1); // Bool for controller button "L2"
		bool buttonB = master.get_digital_new_press(E_CONTROLLER_DIGITAL_B); // Bool for controller button "B"
		// bool buttonA = master.get_digital_new_press(E_CONTROLLER_DIGITAL_A); // Bool for controller button "A"

		if (buttonB) claw.setClaw(claw.getState() == Claw::CLOSED ? Claw::OPEN : Claw::CLOSED);

		/*if (buttonA) {
			switch (GoalType) {
				case Goal::ALLIANCE:
					GoalType = Goal::NEUTRAL;
					break;
				case Goal::NEUTRAL:
					GoalType = Goal::CENTER;
					break;
				case Goal::CENTER:
					GoalType = Goal::ALLIANCE;
					break;
			}
		}*/
		
		// selection process for the cascade buttons
		if (buttonR1 && !buttonL1) cascade.move();
		//else if ((cascade.getHeight() <= 36)) cascade.brake();
		else if (buttonL1 && !buttonR1) cascade.move({.up = false});
		else cascade.brake(/*{.snapToPin = true, .goalType = GoalType}*/);
		// 20 msec delay to save resources
		delay(20);
	}
}

// Task for handling the controller buttons.
// The 'buttons' task runs in the background so driver actions are always
// monitored while the main loop is focused on drive motion. This keeps the
// controls responsive without blocking the drivetrain loop.
Task buttons(buttons_fn);

// Converts the left and right stick values into tank-drive movement.
// This is the standard teleop drive style used on a two-side drivetrain.
// The driver gives left/right commands, and the robot mirrors that into wheel
// velocity commands.
void joysticks() {
	// Left y axis controler position
	int leftY = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
	// Right y axis controler position
	int rightY = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_Y);
		
	// Move the robot based of of inputs from the controlers left and right y axis position
	chassis.tank(leftY, rightY);
}