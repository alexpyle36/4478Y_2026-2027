// TEAM: Autonomous playbook for the robot.
// These routines define the robot's match and skills strategies. They describe
// the sequence of actions the robot performs without driver input to score points.
// TECH: This file chains movement calls, lift actions, and claw state changes to
// execute a scripted autonomous plan.
#include "devices.hpp" // IWYU pragma: keep

using namespace pros;

// Executes the standard 3-pin match autonomous routine.
// The robot scores the alliance goal, moves to a pickup position, grabs a
// matchload, and then returns to score again on the same side of the field.
// This is the simplest repeatable route and is the baseline for testing drive
// and scoring reliability.
bool autonIsRuning = false;

void three_pin_match_auto(const autonquadrant quadrant) {
    if (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomRed) {
        // Alliance goal pin 1
        chassis.setPose(-9.5, 9, 0);
        cascade.score(6, 1000);
        chassis.moveToPoint(-9.5, 24, 800);
        chassis.turnToHeading(270, 500);
        chassis.moveToPoint(-30, 24, 1400);
        chassis.waitUntilDone();
        cascade.score(3, 1000);
        claw.setClaw(Claw::OPEN);
        delay(100);
        // Matchloader pin 1
        chassis.moveToPoint(0, 24, 1200, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setClaw(Claw::CLOSED);
        chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
        delay(200);
        // Alliance goal pin 2
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
        cascade.score(20, 1000);
        chassis.turnToHeading(270, 500);
        chassis.moveToPoint(-28.5, 22, 1400, {.maxSpeed = 60});
        chassis.waitUntil(27);
        cascade.score(12, 1000);
        chassis.waitUntilDone();
        delay(400);
        claw.setClaw(Claw::OPEN);
        delay(100);
        // Matchloader pin 2
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setClaw(Claw::CLOSED);
        chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
        delay(200);
        // Alliance goal pin 3
        chassis.moveToPoint(0, 20, 1000, {.forwards = false});
        cascade.score(43, 1000);
        chassis.turnToHeading(270, 500);
        chassis.moveToPoint(-28.5, 20, 1400, {.maxSpeed = 45});
        chassis.waitUntil(27);
        delay(300);
        cascade.score(32, 1000);
        chassis.waitUntilDone();
        delay(400);
        claw.setClaw(Claw::OPEN);
        delay(100);
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
    } else {
        // Alliance goal pin 1
        chassis.setPose(9.5, 9, 0);
        cascade.score(13, 1000);
        chassis.moveToPoint(9.5, 24, 800);
        chassis.turnToHeading(90, 500);
        chassis.moveToPoint(29.5, 24, 1400);
        chassis.waitUntil(17);
        cascade.score(6, 1000);
        chassis.waitUntilDone();
        claw.setClaw(Claw::OPEN);
        delay(100);
        // Matchloader pin 1
        chassis.moveToPoint(0, 24, 1200, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setClaw(Claw::CLOSED);
        chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
        delay(200);
        // Alliance goal pin 2
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
        cascade.score(20, 1000);
        chassis.turnToHeading(90, 500);
        chassis.moveToPoint(28.5, 22, 1400);
        chassis.waitUntil(27);
        cascade.score(12, 1000);
        chassis.waitUntilDone();
        claw.setClaw(Claw::OPEN);
        delay(100);
        // Matchloader pin 2
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setClaw(Claw::CLOSED);
        chassis.setPose(chassis.getPose().x, 6, chassis.getPose().theta);
        delay(200);
        // Alliance goal pin 3
        chassis.moveToPoint(0, 20, 1000, {.forwards = false});
        cascade.score(40, 1000);
        chassis.turnToHeading(90, 500);
        chassis.moveToPoint(28.5, 20, 1400, {.maxSpeed = 70});
        chassis.waitUntil(27);
        cascade.score(34, 1000);
        chassis.waitUntilDone();
        claw.setClaw(Claw::OPEN);
        delay(100);
        chassis.moveToPoint(0, 22, 1000, {.forwards = false});
    }
}

const double allaianceGoalActualX = 47;
const double allaianceGoalActualY = 23.5;

void score_and_matchload_one_alliance(const double scoreHeight, const bool inHalfPins, const autonquadrant quadrant, const double initialX, const double initialY, const double initialHeading) {
    const double loweringHeight = 
        inHalfPins 
            ? scoreHeight - 1 
            : scoreHeight - pinHeight;

    const double xSign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 1 
            : -1;
    const double ySign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::topRed) 
            ? 1 
            : -1;
    const double headingOffset = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 180 
            : 360;

    const double goalStopDist = 7.3125;
    const double goalTotalDistance = goalDistance - goalStopDist;
    const double goalXShift = (goalDX * (goalDistance - goalStopDist) / goalDistance);
    const double goalYShift = (goalDY * (goalDistance - goalStopDist) / goalDistance);

    const double matchloaderXShift = 5;


    cascade.score(scoreHeight, 1000, {.inHalfPins = inHalfPins, .goalType = Goal::ALLIANCE});
    chassis.moveToPoint((initialX + goalXShift) * xSign, (initialY + goalYShift) * ySign, 1000);
    chassis.waitUntilDone();
    cascade.score(loweringHeight, 1000, {.inHalfPins = inHalfPins, .goalType = Goal::ALLIANCE});
    claw.setClaw(Claw::OPEN);
    chassis.moveToPoint(initialX * xSign, initialY * ySign, 1000, {.forwards = false});
    cascade.score(0, 1000);
    chassis.turnToHeading(headingOffset - 90, 1000);
    chassis.moveToPoint((initialX + matchloaderXShift) * xSign, initialY * ySign, 1000);
    chassis.waitUntilDone();
    claw.setClaw(Claw::CLOSED);
    delay(200);
    chassis.moveToPoint(initialX * xSign, initialY * ySign, 1000, {.forwards = false});
    chassis.turnToHeading(headingOffset - initialHeading * xSign, 1000);
}

void four_pin_auto(const autonquadrant quadrant) {
    const double initialX = 57;
    const double initialY = 59;
    
    const double goalDX = allaianceGoalActualX - initialX;
    const double goalDY = allaianceGoalActualY - initialY;
    const double goalDistance = std::hypot(goalDX, goalDY);

    //15.732

    const double initialHeading = ;

    const double xSign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 1 
            : -1;
    const double ySign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::topRed) 
            ? 1 
            : -1;
    const double headingOffset = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 180 
            : 360;
    chassis.setPose(initialX * xSign, initialY * ySign, headingOffset - initialHeading * xSign);
    score_and_matchload_one_alliance(1, true, quadrant, initialX, initialY, initialHeading);
    score_and_matchload_one_alliance(2, true, quadrant, initialX, initialY, initialHeading);
    score_and_matchload_one_alliance(4, true, quadrant, initialX, initialY, initialHeading);
    score_and_matchload_one_alliance(6, true, quadrant, initialX, initialY, initialHeading);
}

/** Seven pins, 5 cups(1 preload and 5 matchloads), all yellow sides visible, 4 allaiance, 2 mid, toggle to red.
 * @brief a brief statement explaining what the code does
 * @param xparam the x param
 * @param yparam the y param
 * @param zparam the z param
 */
// Runs the long-form skills autonomous.
// It builds on the match routine by continuing to score more goals and then
// driving to a middle objective for the final high-value pickup.
// This is the full-field skills route: longer, more aggressive, and more likely
// to reveal motion or scoring inconsistencies.
void seven_pin_skills_auto() {
    // Alliance goal pins 1-3 & Matchloader pins 1-2
    three_pin_match_auto(autonquadrant::topBlue);
    // Matchloader pin 3
    cascade.score(0, 1000);
    chassis.turnToHeading(180, 500);
    chassis.moveToPoint(-4, 4, 850);
    chassis.waitUntilDone();
    claw.setClaw(Claw::CLOSED);
    chassis.setPose(chassis.getPose().x + 2, 6, chassis.getPose().theta);
    delay(200);
    // Alliance goal pin 4
    chassis.moveToPoint(0, 20, 1000, {.forwards = false});
    cascade.score(60, 1000);
    chassis.turnToHeading(270, 500);
    chassis.moveToPoint(-28.5, 20, 2000, {.maxSpeed = 60});
    chassis.waitUntil(27);
    cascade.score(50, 1000);
    chassis.waitUntilDone();
    claw.setClaw(Claw::OPEN);
    delay(100);
    // Matchloader pin 4
    chassis.moveToPoint(0, 22, 1000, {.forwards = false});
    cascade.score(0, 1000);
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
    cascade.score(40, 1000);
    chassis.waitUntil(30);
    cascade.score(34, 1000);
    chassis.waitUntilDone();
    claw.setClaw(Claw::OPEN);
    delay(100);
}

// Placeholder autonomous route for an AWP-style strategy.
// This is intentionally incomplete and should be implemented once the field
// approach and scoring sequence are validated. It exists as a named strategy
// hook so we can add it later without changing the main dispatch logic.
void AWPAuton() {
    
}

// Dispatches the selected autonomous routine based on the route enum.
// This keeps the rest of the robot code simple and allows the same autonomous
// entry point to handle multiple strategies. In team terms: one function picks
// the play, and the rest of the code does not need to know which autonomous was
// chosen.
void autonRoute(autonroute route, autonquadrant quadrant) {
	switch (route) {
		case autonroute::skills_seven_pin:
			seven_pin_skills_auto();
			break;
		case autonroute::match_three_pin:
			three_pin_match_auto(quadrant);
			break;
		case autonroute::AWP:
			AWPAuton();
			break;
        case autonroute::four_pin:
            four_pin_auto(quadrant);
            break;
	};
}