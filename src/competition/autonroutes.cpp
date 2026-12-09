/**
 * @file autonroutes.cpp
 * @brief Autonomous route sequences and route selection.
 *
 * Field positions are expressed in inches and use LemLib's field coordinate
 * convention. Quadrant-specific routes mirror these base coordinates.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/competition/autonRoutes.hpp"
#include "4478Y/devices/devices.hpp"
#include "4478Y/misc/motionControl.hpp" // drivePID / drivePIDAsync used by left/right3_4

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
                            28, 
                            1000, 
                            {.minSpeed = 10, .earlyExitRange = 13});
        cascade.score(1, 
                      500,
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        
        chassis.turnToHeading(290, 1000, {.minSpeed = 10, .earlyExitRange = 5});
        chassis.waitUntil(3);
        chassis.setPose(-9.5, 28, chassis.getPose().theta);
        chassis.moveToPoint(-31, 28, 700);
        chassis.waitUntilDone();
        cascade.score(0, 
                      500, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        claw.setState(Pneumatic::OPEN);
        delay(200);
        // Matchloader pin 1
        chassis.setPose(-27, 25, chassis.getPose().theta);
        chassis.waitUntilDone();
        chassis.moveToPoint(30, 25, 1000, {.forwards = false, .minSpeed = 70, .earlyExitRange = 2});
        cascade.score(0, 500);
        chassis.turnToHeading(180, 1000);
        chassis.waitUntilDone();
        chassis.setPose(0, 25, chassis.getPose().theta);
        chassis.moveToPoint(0, 0, 850);
        chassis.waitUntilDone();
        chassis.setPose(0, 6, chassis.getPose().theta);
        claw.setState(Pneumatic::CLOSED);
        delay(200);
        // Alliance goal pin 2
        chassis.moveToPoint(-5, 18, 800, {.forwards = false});
        cascade.score(1.75, 
                      1000, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        chassis.turnToHeading(270, 1000);
        chassis.moveToPoint(-30, 18, 1300);
        chassis.waitUntilDone();
        cascade.score(0, 500);
        claw.setState(Pneumatic::OPEN);
        delay(100);
        // Matchloader pin 2
        chassis.moveToPoint(30, 25, 1000, {.forwards = false, .minSpeed = 70, .earlyExitRange = 2});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 1000);
        chassis.waitUntilDone();
        chassis.setPose(0, 25, chassis.getPose().theta);
        chassis.moveToPoint(0, 0, 850);
        chassis.waitUntilDone();
        claw.setState(Pneumatic::CLOSED);
        chassis.setPose(0, 9, chassis.getPose().theta);
        delay(100);
        // Alliance goal pin 3
        chassis.moveToPoint(0, 20, 1000, {.forwards = false});
        cascade.score(2, 
                      1000, 
                      {.inHalfPins = true, .goalType = Goal::ALLIANCE});
        chassis.turnToHeading(270, 1000);
        chassis.moveToPoint(-30, 20, 1400);
        chassis.waitUntilDone();
        claw.setState(Pneumatic::OPEN);
        delay(100);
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
        claw.setState(Pneumatic::OPEN);
        delay(100);
        // Matchloader pin 1
        chassis.moveToPoint(0, 24, 1200, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setState(Pneumatic::CLOSED);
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
        claw.setState(Pneumatic::OPEN);
        delay(100);
        // Matchloader pin 2
        chassis.moveToPoint(0, 22, 800, {.forwards = false});
        cascade.score(0, 1000);
        chassis.turnToHeading(180, 500);
        chassis.moveToPoint(0, 4, 850);
        chassis.waitUntilDone();
        claw.setState(Pneumatic::CLOSED);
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
        claw.setState(Pneumatic::OPEN);
        delay(100);
        chassis.moveToPoint(0, 22, 1000, {.forwards = false});
    }
}


/**
 * @brief Run the left-side 3-pin match route, N's left3_4 style.
 *
 * NOTE: there is no "left3_1" in N's repo - the closest N route is
 * left3_4 / left3_4Alliance in 4478N_26-27 recfAuton.cpp, and this is a
 * port of that route's STRUCTURE, not its numbers:
 *  - moveToPose() at high minSpeed (80-100) for the long legs into the
 *    matchloader and back to the goal, instead of moveToPoint()
 *  - drivePID() for the straight legs: backing out of the matchloader
 *    (-17) and backing up from the goal (-28/-30), and the first drive
 *    to the goal
 *  - drivePIDAsync() for the small final push into the goal (10 in, 50%)
 *    while the cascade drops, instead of moveToPoint()
 *  - cascade lift happens right after the claw closes on a matchload,
 *    before driving to the goal, like N's casGoTo() after closeClaw()
 * Geometry (coords and headings) is Y's own three_pin topBlue geometry,
 * NOT N's field-centred coords - N's (-47,30) / (-75,61) would be wrong
 * in this frame. Lift heights are Y half-pins via cascade.score(), NOT
 * N's raw degrees (600/1300/1900, top 3450) - those are tuned to N's
 * spool and do not transfer.
 * What is NOT ported: N's resetOdom() - N re-zeroes pose from its 4
 * distance sensors after backing out of the loader. Y has no equivalent
 * (its raycasting/MCL is dead code), so Y's existing setPose() teleports
 * are kept instead. That is the known drift risk on cycles 2-3.
 * Start: left matchloader, facing the goal (+y, heading 0), preload in
 * the claw. Untested on the bot - verify the loader-entry heading and
 * the drivePID distances on the field before the comp.
 */
void left3_4_match_auto() {
    // --- preload: score pin 1 on the alliance goal ---
    claw.setState(Pneumatic::CLOSED);
    chassis.setPose(-9.5, 6, 0);
    drivePIDAsync(22, 100, 1000); // to the goal, 22 in (was moveToPoint)
    cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    delay(500);
    drivePIDAsync(10, 50, 500); // small push into the goal
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    claw.setState(Pneumatic::OPEN);
    delay(500); // let the async push finish before the turn
    // --- drive to the staging point (-31,28), go to the loader ---
    // turn MUST be synchronous: LemLib turns are async by default, and a
    // still-running turn fights the drivePID (backup of a couple inches,
    // wrong-way turn, oscillation - seen Dec 8). forward, not backward:
    // facing 270 (-x), drivePID(-22) would travel +x, away from (-31,28).
    chassis.turnToHeading(270, 1000, {}, false);
    drivePID(22, 100, 1050); // forward to (-31,28)
    cascade.score(0, 500);
    chassis.setPose(-27, 25, chassis.getPose().theta);
    chassis.moveToPose(30, 25, 180, 1000, {.minSpeed = 100}, false); // into the loader, high minSpeed (N: -75,61,270, minSpeed 100)
    claw.setState(Pneumatic::CLOSED);
    delay(200);
    // --- pin 2: lift, back out, score ---
    cascade.score(1.75, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    drivePID(-17, 100, 700); // back out of the loader (N: -17)
    chassis.moveToPose(-5, 18, 270, 1100, {.minSpeed = 80}, false); // to the goal (N: -47,30,180, minSpeed 80)
    drivePIDAsync(10, 50, 500);
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    claw.setState(Pneumatic::OPEN);
    delay(500); // let the async push finish before the sync drive starts
    // --- back up, loader again ---
    drivePID(-28, 100, 800); // back up from the goal (N: -28)
    cascade.score(0, 500);
    chassis.turnToHeading(180, 1000, {}, false);
    chassis.setPose(0, 25, chassis.getPose().theta);
    chassis.moveToPose(0, 0, 180, 850, {.minSpeed = 100}, false); // into the loader (N: -75,61,-90, minSpeed 100)
    claw.setState(Pneumatic::CLOSED);
    chassis.setPose(0, 9, chassis.getPose().theta);
    delay(100);
    // --- pin 3: lift, back out, score ---
    cascade.score(2, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.moveToPose(0, 20, 270, 1000, {.minSpeed = 80}, false); // to the goal
    drivePIDAsync(10, 50, 500);
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    delay(500); // let the async push finish before the turn
    chassis.turnToHeading(270, 1000, {}, false);
    chassis.moveToPose(-30, 20, 270, 1400, {.minSpeed = 80}, false);
    claw.setState(Pneumatic::OPEN);
    delay(100);
    chassis.moveToPose(0, 24, 270, 800, {.forwards = false}, false);
}


/**
 * @brief Right-side mirror of left3_4_match_auto().
 *
 * Same N left3_4 structure (moveToPose minSpeed 80/100, drivePID back-ups,
 * drivePIDAsync final push, lift right after claw closes), mirrored across
 * the field centreline: x -> -x, heading -> 360 - heading.
 * Start: right matchloader, facing the goal (+y, heading 0), preload in claw.
 * Cascade heights come from cascade.score() with spoolDiameterIn = 1.0
 * (photo estimate): ~1117 deg per half-pin, so pin 1 ~= 2235 deg,
 * pin 2 ~= 3350 deg, pin 3 ~= 4470 deg. See cascade.cpp to calibrate.
 */
void right3_4_match_auto() {
    // --- preload: score pin 1 on the alliance goal ---
    claw.setState(Pneumatic::CLOSED);
    chassis.setPose(9.5, 6, 300);
    drivePIDAsync(26, 100, 1100);
    cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    delay(500);
    drivePIDAsync(10, 50, 500);
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE, .async = false});
    claw.setState(Pneumatic::OPEN);
    delay(500); // let the async push finish before the turn
    // --- back up from the goal, go to the loader ---
    // turn MUST be synchronous (see left route note): async turn + sync
    // drivePID fight each other.
    chassis.turnToHeading(270, 1000, {}, false);
    drivePID(-22, 100, 1050);
    cascade.score(0, 500);
    chassis.setPose(-33, 25, chassis.getPose().theta);
    chassis.moveToPose(-30, 25, 180, 1000, {.minSpeed = 100});
    claw.setState(Pneumatic::CLOSED);
    delay(200);
    // --- pin 2: lift, back out, score ---
    cascade.score(1.5, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    drivePID(-17, 100, 700);
    chassis.moveToPose(-30, 25, 270, 1100, {.minSpeed = 80}, false);
    cascade.score(1, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    drivePIDAsync(10, 50, 500);
    claw.setState(Pneumatic::OPEN);
    delay(500); // let the async push finish before the sync drive starts
    // --- back up, loader again ---
    drivePID(-28, 100, 800);
    cascade.score(0, 500);
    chassis.turnToHeading(180, 1000, {}, false);
    chassis.setPose(0, 25, chassis.getPose().theta);
    /*chassis.moveToPose(0, 0, 180, 850, {.minSpeed = 100}, false);
    claw.setState(Pneumatic::CLOSED);
    chassis.setPose(0, 9, chassis.getPose().theta);
    delay(100);
    // --- pin 3: lift, back out, score ---
    cascade.score(2, 1000, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.moveToPose(0, 20, 90, 1000, {.minSpeed = 80}, false);
    drivePIDAsync(10, 50, 500);
    cascade.score(0, 500, {.inHalfPins = true, .goalType = Goal::ALLIANCE});
    chassis.turnToHeading(90, 1000);
    chassis.moveToPose(30, 20, 90, 1400, {.minSpeed = 80}, false);
    claw.setState(Pneumatic::OPEN);
    delay(100);
    chassis.moveToPose(0, 24, 90, 800, {.forwards = false}, false);*/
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
    claw.setState(Pneumatic::CLOSED);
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
    claw.setState(Pneumatic::OPEN);
    delay(100);
    // Matchloader pin 4
    chassis.moveToPoint(0, 22, 1000, {.forwards = false});
    cascade.score(0, 1000);
    chassis.turnToHeading(180, 500);
    chassis.moveToPoint(4, 2, 850);
    chassis.waitUntilDone();
    claw.setState(Pneumatic::CLOSED);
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
    claw.setState(Pneumatic::OPEN);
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
    claw.setState(Pneumatic::OPEN);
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
    claw.setState(Pneumatic::CLOSED);
    delay(200);
    /*chassis.setPose(initialX * xSign, initialY * ySign, initialHeading);
    chassis.moveToPoint(47 * xSign, 23.5 * ySign, 750);
    cascade.score(1, 1000, {.goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    cascade.score(0, 500, {.goalType = Goal::ALLIANCE});
    claw.setState(Pneumatic::OPEN);
    cascade.score(1, 100, {.goalType = Goal::ALLIANCE});
    chassis.moveToPoint(50 * xSign, 59 * ySign, 1500, {.forwards = false});
    cascade.score(0, 1000);
    chassis.turnToHeading(initialHeading + 90, 700);
    chassis.waitUntilDone();
    chassis.setPose(chassis.getPose().x, 59 * ySign, chassis.getPose().theta);
    chassis.moveToPoint(60 * xSign, 59 * ySign, 500);
    chassis.waitUntilDone();
    claw.setState(Pneumatic::CLOSED);
    delay(200);
    chassis.waitUntilDone();
    chassis.moveToPoint(50 * xSign, 59 * ySign, 750, {.forwards = false});
    chassis.turnToHeading(initialHeading, 700);
    chassis.moveToPoint(47 * xSign, 23.5 * ySign, 1000);
    cascade.score(2, 500, {.goalType = Goal::ALLIANCE});
    chassis.waitUntilDone();
    cascade.score(1, 500, {.goalType = Goal::ALLIANCE});
    claw.setState(Pneumatic::OPEN);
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
