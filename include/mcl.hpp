// Monte Carlo localization support types and declarations.
// This header is intentionally lightweight and is used by the particle filter.
#include "lemlib/pose.hpp"
#include "main.h" // IWYU pragma: keep

#include <vector> // IWYU pragma: keep

// A single hypothesis for the robot's pose in the field.
// Each particle stores a possible x/y/heading plus its confidence weight.
struct Particle{
    double x;
    double y;
    double theta;
    double weight;
};

// The relative motion between the robot's current estimate and each particle.
// This is used to update the particle cloud when odometry changes.
struct deltaPose{
    double x;
    double y;
    double theta;
};

std::vector<Particle> generator();

lemlib::Pose mcl(std::vector<Particle>& particle, const lemlib::Pose& raycastingPose, const lemlib::Pose& lastRaycastingPose);