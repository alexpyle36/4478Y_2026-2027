/**
 * @file mcl.hpp
 * @brief Particle-filter data types and localization entry points.
 */
#include "lemlib/pose.hpp"
#include "main.h" // IWYU pragma: keep

#include <vector> // IWYU pragma: keep

/** One candidate field pose and its relative likelihood. */
struct Particle{
    double x; ///< Candidate field x-coordinate in inches.
    double y; ///< Candidate field y-coordinate in inches.
    double theta; ///< Candidate heading in degrees.
    double weight; ///< Relative likelihood of this candidate.
};

/** Signed x, y, and heading change used to propagate particle poses. */
struct deltaPose{
    double x; ///< Field-relative x displacement in inches.
    double y; ///< Field-relative y displacement in inches.
    double theta; ///< Heading displacement in degrees.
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