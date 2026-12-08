#pragma once

/**
 * @brief Selects the autonomous strategy to execute.
 */
enum class autonroute {
    match_three_pin = 1, ///< Three-pin match strategy.
    skills_seven_pin = 2, ///< Seven-pin skills strategy.
    AWP = 3, ///< Autonomous-win-point strategy.
    four_pin = 4, ///< Four-alliance-goal strategy.
    left3_4 = 5, ///< Left-side 3-pin match route, N left3_4 style.
    right3_4 = 6 ///< Right-side 3-pin match route, mirror of left3_4.
};

/**
 * @brief Identifies the starting quadrant and alliance for an autonomous run.
 */
enum class autonquadrant {
    topBlue = 1, ///< Upper field quadrant, blue side.
    topRed = 2, ///< Upper field quadrant, red side.
    bottomRed = 3, ///< Lower field quadrant, red side.
    bottomBlue = 4 ///< Lower field quadrant, blue side.
};

/** Set while autonomous execution is active. */
extern bool autonIsRuning;

/**
 * @brief Dispatches to the selected autonomous routine.
 * @param route Strategy to run.
 * @param quadrant Starting quadrant used by routines that mirror field paths.
 */
void autonRoute(autonroute route, autonquadrant quadrant);

/** Left-side 3-pin match route, N left3_4 style. See autonroutes.cpp. */
void left3_4_match_auto();

/** Right-side 3-pin match route, mirror of left3_4. See autonroutes.cpp. */
void right3_4_match_auto();
