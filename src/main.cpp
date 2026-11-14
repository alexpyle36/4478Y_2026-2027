// TEAM: Top-level match lifecycle controller.
// This file decides what the robot should do during startup, disabled mode,
// autonomous, and driver control. It is the high-level traffic controller for the
// full codebase.
// TECH: PROS calls these functions during each competition phase and routes the
// robot into the relevant subsystem logic.
#include "devices.hpp" // IWYU pragma: keep

using namespace pros;

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 *
 * This is the place where the robot starts up sensors, tasks, and any one-time
 * setup before the field is enabled. In practice, we want this phase to be
 * quick, stable, and predictable so the robot does not drift into an odd state
 * before the match starts.
 */
void initialize() {
	initialize_fn();
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 *
 * This is the safety state: the robot should be idle and should not perform any
 * autonomous motion unless something explicitly re-enables it. This is where we
 * keep the drivetrain and mechanisms from accidentally moving while the field is
 * not active.
 */
void disabled() {

}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {

}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 *
 * This is the autonomous routine selector. The robot chooses a pre-planned path
 * to score points without driver input. In the competition context, this is the
 * place where the strategy routine is picked and executed.
 */
void autonomous() {
	autonIsRuning = true;
	cascade.score(0, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
	//autonRoute(four_pin);
	//PID_tuning(LATERAL, 24);
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 *
 * This is the human-controlled mode. Driver inputs are read continuously and
 * translated into drivetrain and mechanism commands in a loop. This is where the
 * operator is effectively "driving the robot in real time".
 */

void opcontrol() {
	autonIsRuning = false;
	chassis.cancelMotion();
	Task buttons(buttons_fn);
	// Loops until broken by controller or competition control
	while (true) {
		joysticks();
		// 20 msec delay to save resources
		delay(20);
	}
	buttons.suspend();
}