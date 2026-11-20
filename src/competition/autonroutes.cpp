/**
 * @file autonroutes.cpp
 * @brief Autonomous route sequences and route selection.
 *
 * Field positions are expressed in inches and use LemLib's field coordinate
 * convention. Quadrant-specific routes mirror these base coordinates.
 */
#include "4478Y/api.hpp" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"

using namespace pros;

/** Tracks whether autonomous execution is active for telemetry. */
bool autonIsRuning = false;

/**
 * @brief Run the three-pin match route for the selected quadrant.
 *
 * The two branches use mirrored field paths while preserving the same sequence:
 * score an alliance goal, collect matchloads, and return to score.
 */
void three_pin_match_auto(const autonquadrant quadrant) {
    if (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomRed) {
        // Alliance goal pin 1
        chassis.setPose(-9.5, 6, 0);
        chassis.moveToPoint(-9.5, 
                            25, 
                            1000, 
                            {.minSpeed = 10, .earlyExitRange = 13});
        cascade.score(1, 
                      500,
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        
        chassis.turnToHeading(275, 1000, {.minSpeed = 10, .earlyExitRange = 5});
        chassis.waitUntil(3);
        chassis.setPose(9.5, 25, chassis.getPose().theta);
        chassis.moveToPoint(-26, 25, 1400);
        chassis.waitUntilDone();
        cascade.score(0, 
                      500, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        claw.setClaw(Claw::OPEN);
        // Matchloader pin 1
        chassis.setPose(-27, 25, chassis.getPose().theta);
        chassis.moveToPoint(-12, 25, 1500, {.forwards = false, .minSpeed = 70, .earlyExitRange = 2});
        cascade.score(0, 500);
        chassis.turnToHeading(180, 1000);
        chassis.setPose(0, 25, chassis.getPose().theta);
        chassis.moveToPoint(0, 0, 850);
        chassis.waitUntilDone();
        chassis.setPose(0, 6, chassis.getPose().theta);
        claw.setClaw(Claw::CLOSED);
        delay(200);
        // Alliance goal pin 2
        chassis.moveToPoint(0, 24, 800, {.forwards = false});
        cascade.score(1.75, 
                      1000, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        chassis.turnToHeading(270, 1000);
        chassis.moveToPoint(-27, 23, 1400);
        chassis.waitUntilDone();
        cascade.score(0, 500);
        claw.setClaw(Claw::OPEN);
        delay(50);
        // Matchloader pin 2
        chassis.moveToPoint(0, 24, 800, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 1000);
        chassis.moveToPoint(5, 4, 850);
        chassis.waitUntilDone();
        claw.setClaw(Claw::CLOSED);
        chassis.setPose(0, 9, chassis.getPose().theta);
        delay(100);
        // Alliance goal pin 3
        chassis.moveToPoint(0, 24, 1000, {.forwards = false});
        cascade.score(2, 
                      1000, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        chassis.turnToHeading(270, 1000);
        chassis.moveToPoint(-27, 24, 1400);
        chassis.waitUntilDone();
        cascade.score(1, 
                      1000, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        claw.setClaw(Claw::OPEN);
        delay(50);
        chassis.moveToPoint(0, 24, 800, {.forwards = false});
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

/** Alliance-goal reference coordinates used by the four-pin route, in inches. */
const double allaianceGoalCenterX = 47;
const double allaianceGoalCenterY = 23.5;

/**
 * @brief Score one alliance goal and collect the adjacent matchload.
 * @param scoreHeight Requested lift height for the scoring action.
 * @param inHalfPins Whether lift heights are expressed in half-pin units.
 * @param quadrant Field quadrant used to mirror route coordinates.
 * @param initialX Base starting x-coordinate before quadrant mirroring.
 * @param initialY Base starting y-coordinate before quadrant mirroring.
 * @param initialHeading Straight LemLib heading to restore after the matchload.
 * @param turnToGoal Whether to explicitly turn toward the goal before driving.
 */
void score_and_matchload_one_alliance(const double scoreHeight, 
                                      const bool inHalfPins, 
                                      const autonquadrant quadrant, 
                                      const lemlib::Pose& initPose) {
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
    // Scale the start-to-goal vector so the waypoint stops short of the goal.
    const double goalStopDist = 7.3125;
    const double goalDX = allaianceGoalCenterX - std::abs(initPose.x);
    const double goalDY = allaianceGoalCenterY - std::abs(initPose.y);
    const double goalDistance = std::hypot(goalDX, goalDY);
    const double goalTotalDistance = goalDistance - goalStopDist;
    const double goalDistScale = goalTotalDistance / goalDistance;
    const double goalXShift = goalDX * goalDistScale;
    const double goalYShift = goalDY * goalDistScale;

    // Offset from the start pose to reach the matchloader approach point.
    const double matchloaderXShift = 5;

    chassis.turnToPoint(
        (initPose.x + goalXShift) * xSign,
        (initPose.y + goalYShift) * ySign,
        1000,
        {},
        false
    );

    cascade.score(scoreHeight,
                 1000,
                  {.inHalfPins = inHalfPins});
    chassis.moveToPoint(initPose.x + (goalXShift * xSign), 
                        initPose.y + (goalYShift * ySign),
                        1000);
    chassis.waitUntilDone();
    cascade.score(loweringHeight, 1000, {.inHalfPins = inHalfPins, .goalType = Goal::ALLIANCE});
    claw.setClaw(Claw::OPEN);
    chassis.moveToPoint(initPose.x * xSign, initPose.y * ySign, 1000, {.forwards = false});
    cascade.score(0, 1000);
    chassis.turnToHeading(xSign > 0 ? 90 : 270, 1000);
    chassis.moveToPoint((initPose.x + matchloaderXShift) * xSign, initPose.y * ySign, 1000);
    chassis.waitUntilDone();
    claw.setClaw(Claw::CLOSED);
    delay(200);
    chassis.moveToPoint(initPose.x * xSign, initPose.y * ySign, 1000, {.forwards = false});
    chassis.turnToHeading(initPose.theta, 1000);
}

/**
 * @brief Run four alliance-goal scoring cycles from the selected quadrant.
 *
 * Base coordinates and the straight starting heading are calculated once,
 * then reused by each score-and-matchload cycle.
 */
void four_pin_auto(const autonquadrant quadrant) {
    const double initialX = 57;
    const double initialY = 59;
    
    const double xSign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 1 
            : -1;
    const double ySign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::topRed) 
            ? 1 
            : -1;
    const double initialHeading = ySign > 0 ? 180 : 0;
    chassis.setPose(initialX * xSign, initialY * ySign, initialHeading);
    const lemlib::Pose initPose = chassis.getPose();
    score_and_matchload_one_alliance(1, true, quadrant, initPose);
    score_and_matchload_one_alliance(2, true, quadrant, initPose);
    score_and_matchload_one_alliance(4, true, quadrant, initPose);
    score_and_matchload_one_alliance(6, true, quadrant, initPose);
}

/**
 * @brief Run the seven-pin skills route.
 *
 * Executes the three-pin routine, collects additional matchloads, and finishes
 * by approaching a middle-field goal.
 */
void seven_pin_skills_auto() {
    // Complete the opening three-goal and two-matchload sequence.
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

/** @brief Run three alliance-goal scoring cycles from the selected quadrant,
 * then toggles driver-side toggle to our alliance color.
 * Base coordinates and the straight starting heading are calculated once,
 * then reused by each score-and-matchload cycle. */
void AWPAuton(const autonquadrant quadrant) {
    const double initialX = -62;
    const double initialY = 59;

    const double xSign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::bottomBlue) 
            ? 1 
            : -1;
    const double ySign = 
        (quadrant == autonquadrant::topBlue || quadrant == autonquadrant::topRed) 
            ? 1 
            : -1;
    const double initialHeading = 90;
    chassis.setPose(initialX, initialY, initialHeading);
    chassis.moveToPoint(-47, 59, 1000);
    chassis.waitUntilDone();
    chassis.setPose(-47, 59, chassis.getPose().theta);
    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    chassis.setPose(-47, 59, chassis.getPose().theta);
    chassis.moveToPoint(-47, 23.5, 1000);
    cascade.score(1, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    claw.setClaw(Claw::OPEN);
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.setPose(-47, 23.5, chassis.getPose().theta);
    chassis.moveToPoint(-47, 59, 2000, {.forwards = false});
    chassis.waitUntilDone();
    chassis.setPose(-47, 59, chassis.getPose().theta);
    chassis.turnToHeading(270, 1000);
    chassis.waitUntilDone();
    chassis.setPose(-47, 59, chassis.getPose().theta);
    chassis.moveToPoint(-60, 59, 1000);
    chassis.waitUntilDone();
    chassis.setPose(-60, 59, chassis.getPose().theta);
    claw.setClaw(Claw::CLOSED);
    delay(200);
    /*chassis.setPose(initialX * xSign, initialY * ySign, initialHeading);
    chassis.moveToPoint(47 * xSign, 23.5 * ySign, 750);
    cascade.score(1, 1000, {.goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    cascade.score(0, 500, {.goalType = Goal::ALLIANCE});
    claw.setClaw(Claw::OPEN);
    cascade.score(1, 100, {.goalType = Goal::ALLIANCE});
    chassis.moveToPoint(50 * xSign, 59 * ySign, 1500, {.forwards = false});
    cascade.score(0, 1000);
    chassis.turnToHeading(initialHeading + 90, 700);
    chassis.waitUntilDone();
    chassis.setPose(chassis.getPose().x, 59 * ySign, chassis.getPose().theta);
    chassis.moveToPoint(60 * xSign, 59 * ySign, 500);
    chassis.waitUntilDone();
    claw.setClaw(Claw::CLOSED);
    delay(200);
    chassis.waitUntilDone();
    chassis.moveToPoint(50 * xSign, 59 * ySign, 750, {.forwards = false});
    chassis.turnToHeading(initialHeading, 700);
    chassis.moveToPoint(47 * xSign, 23.5 * ySign, 1000);
    cascade.score(2, 500, {.goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    cascade.score(1, 500, {.goalType = Goal::ALLIANCE});
    claw.setClaw(Claw::OPEN);
    delay(100);*/
}

/**
 * @brief Dispatch the selected autonomous strategy.
 * @param route Strategy identifier.
 * @param quadrant Starting quadrant used by quadrant-aware routes.
 */
void autonRoute(autonroute route, autonquadrant quadrant) {
	switch (route) {
		case autonroute::skills_seven_pin:
			seven_pin_skills_auto();
			break;
		case autonroute::match_three_pin:
			three_pin_match_auto(quadrant);
			break;
		case autonroute::AWP:
			AWPAuton(quadrant);
			break;
        case autonroute::four_pin:
            four_pin_auto(quadrant);
            break;
	};
}
