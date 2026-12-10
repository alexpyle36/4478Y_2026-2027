#pragma once

/**
 * @brief Selects the autonomous strategy to execute.
 */
enum class autonroute {
    match_three_pin = 1, ///< Three-pin match strategy.
    skills_seven_pin = 2, ///< Seven-pin skills strategy.
    AWP = 3, ///< Autonomous-win-point strategy.
    four_pin = 4 ///< Four-alliance-goal strategy.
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

/** Left-side 3-pin match route. See autonroutes.cpp. */
void left3a_match_auto();

/** Right-side 3-pin match route, mirror of left3a. See autonroutes.cpp. */
void right3a_match_auto();

/** Right-side 5-pin on mid skills route. See autonroutes.cpp. */
void right1a_5m_skills_auto();