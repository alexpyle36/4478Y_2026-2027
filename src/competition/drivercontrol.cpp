/**
 * @file drivercontrol.cpp
 * @brief Controller input mapping for driver-operated robot functions.
 */
#include "4478Y/api.hpp" // IWYU pragma: keep

using namespace pros;

/** Expo response curve for the forward/backward joystick axis. */
lemlib::ExpoDriveCurve throttle_curve(3, // Out of 127
                                      12, // Out of 127
                                      1.015
);
/** Expo response curve for the steering joystick axis. */
lemlib::ExpoDriveCurve steer_curve(4, // Out of 127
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
	while (true) {
		const bool buttonL1 = master.get_digital(E_CONTROLLER_DIGITAL_L1);
		const bool buttonR1 = master.get_digital(E_CONTROLLER_DIGITAL_R1);
		const bool buttonB = master.get_digital_new_press(E_CONTROLLER_DIGITAL_B);

		if (buttonB) claw.setClaw(claw.getState() == Claw::CLOSED ? Claw::OPEN : Claw::CLOSED);

		if (buttonR1 && !buttonL1) cascade.move();
		else if (buttonL1 && !buttonR1) cascade.move({.up = false});
		else cascade.brake();
		delay(20);
	}
}

/** Read both vertical stick axes and pass them to the tank-drive controller. */
void joysticks() {
	const int leftY = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
	const int rightY = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_Y);
	chassis.tank(leftY, rightY);
}