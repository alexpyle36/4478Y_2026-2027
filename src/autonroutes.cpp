#include "autonroutes.hpp"
#include "devices.hpp"

using namespace pros;

void three_pin_match_auto(autonside side = right) {
	if (side == right) {
		// Alliance goal pin 1
		chassis.setPose(-9.5, 9, 0);
		cascade.score(13);
		chassis.moveToPoint(-9.5, 24, 800);
		chassis.turnToHeading(270, 500);
		chassis.moveToPoint(-30, 24, 1400);
		chassis.waitUntil(17);
		cascade.score(6);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		// Matchloader pin 1
		chassis.moveToPoint(0, 24, 1200, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
		// Alliance goal pin 2
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
		cascade.score(20);
		chassis.turnToHeading(270, 500);
		chassis.moveToPoint(-28.5, 22, 1400);
		chassis.waitUntil(27);
		cascade.score(12);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
		// Alliance goal pin 3
		chassis.moveToPoint(0, 20, 1000, {.forwards = false});
		cascade.score(40);
		chassis.turnToHeading(270, 500);
		chassis.moveToPoint(-28.5, 20, 1400);
		chassis.waitUntil(27);
		cascade.score(34);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
	} else {
		// Alliance goal pin 1
		chassis.setPose(9.5, 9, 0);
		cascade.score(13);
		chassis.moveToPoint(9.5, 24, 800);
		chassis.turnToHeading(90, 500);
		chassis.moveToPoint(29.5, 24, 1400);
		chassis.waitUntil(17);
		cascade.score(6);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		// Matchloader pin 1
		chassis.moveToPoint(0, 24, 1200, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
		// Alliance goal pin 2
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
		cascade.score(20);
		chassis.turnToHeading(90, 500);
		chassis.moveToPoint(28.5, 22, 1400);
		chassis.waitUntil(27);
		cascade.score(12);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		// Matchloader pin 2
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
		// Alliance goal pin 3
		chassis.moveToPoint(0, 20, 1000, {.forwards = false});
		cascade.score(40);
		chassis.turnToHeading(90, 500);
		chassis.moveToPoint(28.5, 20, 1400);
		chassis.waitUntil(27);
		cascade.score(34);
		chassis.waitUntilDone();
		claw.setClaw(Claw::OPEN);
		delay(100);
		chassis.moveToPoint(0, 22, 1000, {.forwards = false});
	}
}

/** Seven pins, 5 cups(1 preload and 5 matchloads), all yellow sides visible, 4 allaiance, 2 mid, toggle to red.
 * 
 * @brief 70 points total.
 */
void seven_pin_skills_auto() {
	// Alliance goal pins 1-3 & Matchloader pins 1-2
	three_pin_match_auto();
	// Matchloader pin 3
	cascade.score(0);
	chassis.turnToHeading(180, 500);
	chassis.moveToPoint(-4, 4, 850);
	chassis.waitUntilDone();
	claw.setClaw(Claw::CLOSED);
	chassis.setPose(chassis.getPose().x+2, 6, chassis.getPose().theta);
	delay(200);
	// Alliance goal pin 4
	chassis.moveToPoint(0, 20, 1000, {.forwards = false});
	cascade.score(60);
	chassis.turnToHeading(270, 500);
	chassis.moveToPoint(-28.5, 20, 2000, {.maxSpeed = 60});
	chassis.waitUntil(27);
	cascade.score(50);
	chassis.waitUntilDone();
	claw.setClaw(Claw::OPEN);
	delay(100);
	// Matchloader pin 4
	chassis.moveToPoint(0, 22, 1000, {.forwards = false});
	cascade.score(0);
	chassis.turnToHeading(180, 500);
	chassis.moveToPoint(4, 2, 850);
	chassis.waitUntilDone();
	claw.setClaw(Claw::CLOSED);
	chassis.setPose(chassis.getPose().x - 4, 6, chassis.getPose().theta);
	delay(200);
	// Middle goal pin 1
	chassis.moveToPoint(0, 20, 1000, {.forwards = false});
	chassis.turnToPoint(-52, 65, 500);
	chassis.moveToPoint(-52, 65, 3500);
	cascade.score(40);
	chassis.waitUntil(30);
	cascade.score(34);
	chassis.waitUntilDone();
	claw.setClaw(Claw::OPEN);
	delay(100);
}

// AWP auton route - Not finished or tested
void AWPAuton() {
    
}

void autonRoute(autonroute route, autonside side) {
	switch (route) {
		case skills_seven_pin:
			seven_pin_skills_auto();
			break;
		case match_three_pin:
			if (side == right) three_pin_match_auto(right);
			else three_pin_match_auto(left);
			break;
		case AWP:
			AWPAuton();
			break;
	};
}