/**
 * @file drivercontrol.cpp
 * @brief Controller input mapping for driver-operated robot functions.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/competition/driverControl.hpp"
#include "4478Y/devices/devices.hpp"
#include "4478Y/devices/pneumatics.hpp"

using namespace pros;

/** Expo response curve for the forward/backward joystick axis. */
lemlib::ExpoDriveCurve throttle_curve(3, // Out of 127
                                      12, // Out of 127
                                      1.015
);
/** Expo response curve for the steering joystick axis. */
lemlib::ExpoDriveCurve steer_curve(6, // Out of 127
                                   12, // Out of 127
                                   1.08
);

/**
 * @brief Poll mechanism controls and apply claw and lift commands.
 *
 * The claw toggles on a new B press. L1 and R1 command opposing cascade motion;
 * when both or neither is held, the lift is braked.
 */
void buttons_fn() {
	int toggleState;
	bool matchloaderRaise;
	while (true) {
		const bool buttonL1 = master.get_digital(E_CONTROLLER_DIGITAL_L1);
		const bool buttonR1 = master.get_digital(E_CONTROLLER_DIGITAL_R1);
		const bool buttonB = master.get_digital_new_press(E_CONTROLLER_DIGITAL_B);
		const bool buttonX = master.get_digital_new_press(E_CONTROLLER_DIGITAL_X);
		const bool buttonL2 = master.get_digital_new_press(E_CONTROLLER_DIGITAL_L2);
		const bool buttonR2 = master.get_digital_new_press(E_CONTROLLER_DIGITAL_R2);

		if (buttonB) claw.setState(claw.getState() == Pneumatic::CLOSED ? Pneumatic::OPEN : Pneumatic::CLOSED);

		if (claw.getState() == Pneumatic::CLOSED && cascade.getHeightAll(false) < 0.2) {
			cascade.move();
			matchloaderRaise = false;
		} else if (matchloaderRaise == false) {
			cascade.brake();
			matchloaderRaise = true;
		}

		if (buttonX) pullToggle.setState(pullToggle.getState() == Pneumatic::DOWN ? Pneumatic::UP : Pneumatic::DOWN);
		
		if (buttonR1 && !buttonL1) cascade.move();
		else if (buttonL1 && !buttonR1) cascade.move({.up = false});
		else if (!(claw.getState() == Pneumatic::CLOSED || cascade.getHeightAll(false) < 0.2)) cascade.brake();
		delay(20);
	}
}

/** Read both vertical stick axes and pass them to the tank-drive controller. */
void joysticks() {
	const int leftY = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
	const int rightY = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_Y);
	chassis.tank(leftY, rightY);
}