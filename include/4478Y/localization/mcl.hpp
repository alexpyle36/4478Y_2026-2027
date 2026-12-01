#pragma once

/**
 * @file mcl.hpp
 * @brief Particle-filter data types and localization entry points.
 */
#include "lemlib/pose.hpp"
#include <vector>

/** One candidate field pose and its relative likelihood. */
struct Particle{
    float x; ///< Candidate field x-coordinate in inches.
    float y; ///< Candidate field y-coordinate in inches.
    float theta; ///< Candidate heading in degrees.
    float weight; ///< Relative likelihood of this candidate.
};

/** Signed x, y, and heading change used to propagate particle poses. */
struct deltaPose{
    float x; ///< Field-relative x displacement in inches.
    float y; ///< Field-relative y displacement in inches.
    float theta; ///< Heading displacement in degrees.
};

/** Generate a uniformly distributed initial particle cloud. */
std::vector<Particle> generator();

/**
 * @brief Update a particle cloud and return its estimated robot pose.
 * @param particle Particle cloud to update in place.
 * @param raycastingPose Current sensor-derived pose observation.
 * @param lastRaycastingPose Previous observation used to estimate motion.
 */
lemlib::Pose mcl(std::vector<Particle>& particle, const lemlib::Pose& raycastingPose, const lemlib::Pose& lastRaycastingPose);