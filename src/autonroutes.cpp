#include "autonroutes.hpp"
#include "devices.hpp"

using namespace pros;

void three_pin_match_auto(autonside side = right) {
	if (side == right) {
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
		chassis.moveToPoint(0, 24, 1200, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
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
		chassis.moveToPoint(0, 24, 1200, {.forwards = false});
		cascade.score(0);
		chassis.turnToHeading(180, 500);
		chassis.moveToPoint(0, 4, 850);
		chassis.waitUntilDone();
		claw.setClaw(Claw::CLOSED);
		chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
		delay(200);
		chassis.moveToPoint(0, 22, 800, {.forwards = false});
		cascade.score(20);
		chassis.turnToHeading(90, 500);
		chassis.moveToPoint(28.5, 22, 1400);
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

void seven_pin_skills_auto() {
	// Alliance
	three_pin_match_auto();
	cascade.score(0);
	chassis.turnToHeading(180, 500);
	chassis.moveToPoint(0, 4, 850);
	chassis.waitUntilDone();
	claw.setClaw(Claw::CLOSED);
	chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
	delay(200);
	chassis.moveToPoint(0, 20, 1000, {.forwards = false});
	cascade.score(60);
	chassis.turnToHeading(270, 500);
	chassis.moveToPoint(-28.5, 20, 2000, {.maxSpeed = 60});
	chassis.waitUntil(27);
	cascade.score(52);
	chassis.waitUntilDone();
	claw.setClaw(Claw::OPEN);
	delay(100);
	// Middle goal
	chassis.moveToPoint(0, 22, 1000, {.forwards = false});
	cascade.score(0);
	chassis.turnToHeading(180, 500);
	chassis.moveToPoint(0, 4, 850);
	chassis.waitUntilDone();
	claw.setClaw(Claw::CLOSED);
	chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
	delay(200);
	chassis.moveToPoint(0, 20, 1000, {.forwards = false});
	chassis.turnToPoint(-60, 72, 500);
	chassis.moveToPoint(-60, 72, 2500);
	cascade.score(40);
	chassis.waitUntil(27);
	cascade.score(34);
	chassis.waitUntilDone();
	claw.setClaw(Claw::OPEN);
	delay(100);
	chassis.moveToPoint(0, 22, 2500, {.forwards = false});
	cascade.score(0);
	chassis.turnToHeading(180, 500);
	chassis.moveToPoint(0, 4, 850);
	chassis.waitUntilDone();
	claw.setClaw(Claw::CLOSED);
	chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
	delay(200);
	chassis.moveToPoint(0, 20, 1000, {.forwards = false});
	chassis.turnToPoint(-60, 72, 500);
	chassis.moveToPoint(-60, 72, 2500);
	cascade.score(40);
	chassis.waitUntil(27);
	cascade.score(34);
	chassis.waitUntilDone();
	claw.setClaw(Claw::OPEN);
	delay(100);
	chassis.moveToPoint(-60, 4, 3000, {.forwards = false});
	chassis.moveToPoint(-60, 10, 500);
	chassis.moveToPoint(-60, 4, 500, {.forwards = false});
	chassis.moveToPoint(-60, 10, 500);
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