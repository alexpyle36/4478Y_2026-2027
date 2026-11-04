#include "devices.hpp"

using namespace pros;

// Skills auton route - Not Finished or tested
void skillsAuton() {
	cascade.move();
	delay(1000);
	
	cascade.brake();
	left_mg.move_relative(-1.2, 300);
	right_mg.move_relative(-1.2, 300);
	delay(500);
	left_mg.move_relative(0.5, 300);
	right_mg.move_relative(0.5, 300);
	delay(1000);
	left_mg.move_relative(-1, 200);
	right_mg.move_relative(-1, 200);
	delay(400);
	left_mg.move_relative(3.2, 200);
	right_mg.move_relative(3.2, 200);
	delay(620);
	left_mg.move_relative(1.3, 200);
	right_mg.move_relative(-1.3, 200);
	delay(800);
	left_mg.move_relative(2.6, 200);
	right_mg.move_relative(2.6, 200);
	delay(1400);
	cascade.score(10);
	delay(1000);
	claw.setClaw(Claw::OPEN);
	delay(500);
	left_mg.move_relative(-1.3, 200);
	right_mg.move_relative(-1.3, 200);
	delay(2000);
	chassis.turnToPoint(23.5, 40, 3000);
	chassis.turnToPoint(23.5, 40, 1000);
	chassis.moveToPoint(23.5, 40, 7000, {.maxSpeed = 31.75});
	claw.setClaw(Claw::CLOSED);
	delay(500);
	cascadeMotorGroup.move(200);
	delay(1000);
	cascadeMotorGroup.brake();
	chassis.turnToHeading(180, 2000);
	chassis.turnToHeading(180, 2000);
	delay(2000);
	left_mg.move_relative(2.6, 200);
	right_mg.move_relative(2.6, 200);
	delay(1400);
	cascade.score(10);
	delay(1000);
	claw.setClaw(Claw::OPEN);
	delay(500);
	left_mg.move_relative(-1.3, 200);
	right_mg.move_relative(-1.3, 200);
	delay(2000);
	left_mg.move_relative(1.3, 200);
	right_mg.move_relative(-1.3, 200);
	delay(800);
	left_mg.move_relative(-4, 200);
	right_mg.move_relative(-4, 200);	
}

void fullSkills() {
	chassis.setPose(-10, 9, 0);
	cascade.score(13);
	chassis.moveToPoint(-10, 24, 800);
	chassis.turnToHeading(270, 500);
	chassis.moveToPoint(-29.5, 24, 1400);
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
	chassis.moveToPoint(-20, 20, 1000, {.forwards = false, .maxSpeed = 63.5});
	/*chassis.moveToPoint(10, 74, 5000, {.maxSpeed = 60});
	chassis.waitUntilDone();
	cascade.score(10);
	delay(1500);
	claw.setClaw(Claw::OPEN);
	delay(200);
	chassis.moveToPoint(10, 64, 1000, {.forwards = false});
	chassis.waitUntilDone();
	chassis.moveToPoint(0, 0, 5000, {.maxSpeed = 30});*/
	//*/
}

// Basic auton route - Finished and tested
void baseAuton() {
	cascadeMotorGroup.move(200);
	delay(1000);
	cascadeMotorGroup.brake();
	left_mg.move_relative(-1.2, 300);
	right_mg.move_relative(-1.2, 300);
	delay(500);
	left_mg.move_relative(0.5, 300);
	right_mg.move_relative(0.5, 300);
	delay(1000);
	left_mg.move_relative(-1, 200);
	right_mg.move_relative(-1, 200);
	delay(400);
	left_mg.move_relative(3.2, 200);
	right_mg.move_relative(3.2, 200);
	delay(620);
	left_mg.move_relative(1.3, 200);
	right_mg.move_relative(-1.3, 200);
	delay(800);
	left_mg.move_relative(2.6, 200);
	right_mg.move_relative(2.6, 200);
	delay(1400);
	cascade.score(10);
	delay(1000);
	claw.setClaw(Claw::CLOSED);
	delay(500);
	left_mg.move_relative(-1.3, 200);
	right_mg.move_relative(-1.3, 200);
}

// Main side auton route - Finished but not tested
void leftAuton() {
	chassis.moveToPoint(0, -5, 1000, {.forwards = false});
    chassis.setPose(0, 0, chassis.getPose().theta);
	chassis.moveToPoint(0, 20, 2000);
	chassis.setPose(chassis.getPose().x, 23.5, chassis.getPose().theta);
	chassis.turnToPoint(23.5, 23.5, 3000);
	cascade.score(720);
	chassis.moveToPoint(23.5, 23.5, 2000);
	claw.setClaw(Claw::CLOSED);
	chassis.moveToPoint(0, 23.5, 2000, {.forwards = false});
	cascade.score(20);
	chassis.turnToPoint(23.5, 47, 1000);
	chassis.moveToPoint(23.5, 47, 3000);
	claw.setClaw(Claw::OPEN);
	cascade.score(720);
}

// Right side auton route - Not tested
void rightAuton() {
	cascadeMotorGroup.move(200);
	delay(1000);
	cascadeMotorGroup.brake();
	left_mg.move_relative(-1.2, 300);
	right_mg.move_relative(-1.2, 300);
	delay(500);
	left_mg.move_relative(0.5, 300);
	right_mg.move_relative(0.5, 300);
	delay(1000);
	left_mg.move_relative(-1, 200);
	right_mg.move_relative(-1, 200);
	delay(400);
	left_mg.move_relative(3.2, 200);
	right_mg.move_relative(3.2, 200);
	delay(620);
	left_mg.move_relative(-1.3, 200);
	right_mg.move_relative(1.3, 200);
	delay(800);
	left_mg.move_relative(2.6, 200);
	right_mg.move_relative(2.6, 200);
	delay(1400);
	cascade.score(10);
	delay(1000);
	claw.setClaw(Claw::CLOSED);
	delay(500);
	cascade.score(360);
	delay(500);
	left_mg.move_relative(-1.3, 200);
	right_mg.move_relative(-1.3, 200);
}

// AWP auton route - Not finished or tested
void AWPAuton() {
    
}

void autonRoute(autonroute route) {
	switch (route) {
		case Skills:
			skillsAuton();
			break;
		case FullSkills:
			fullSkills();
			break;
		case Base:
			baseAuton();
			break;
		case Left:
			leftAuton();
			break;
		case Right:
			rightAuton();
			break;
		case AWP:
			AWPAuton();
			break;
	};
}