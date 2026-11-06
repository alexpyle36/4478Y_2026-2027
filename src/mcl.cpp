// TEAM: Experimental localization approach.
// This file explores a particle-filter method for estimating the robot's pose on
// the field. It is a concept for how the robot could reason about uncertainty and
// choose the most likely field position.
// TECH: This is a Monte Carlo localization prototype using a particle cloud, a
// weight update step, and filtering logic for valid positions.
#include "devices.hpp" // IWYU pragma: keep
#include "lemlib/pose.hpp"
#include <vector>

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

// Create an initial particle cloud of size N.
// The robot starts at the origin with a very small weight so it can be updated later.
std::vector<Particle> spawner(int N) {
    std::vector<Particle> particle;
    particle.reserve(N);
    particle.resize(N);
    for (int i = 0; i < N; i++) {
        particle[i].x = 0.0;
        particle[i].y = 0.0;
        particle[i].theta = 0.0;
        particle[i].weight = 0.0002;
    }
    if (particle.size() < particle.capacity()) lcd::print(1, "Failure");
    return particle;
}

// Generate a random starting cloud across the field.
// Each particle is scattered across the arena and assigned a random heading.
std::vector<Particle> generator() {
    std::mt19937 randGen(pros::millis()); 
    std::uniform_real_distribution<double> randLoc(-72.0, 72.0);
    std::uniform_real_distribution<double> randTheta(0.0, 360.0);
    std::vector<Particle> particle = spawner(500);
    for (int i = 0; i < particle.size(); i++) {
        particle[i].x = randLoc(randGen);
        particle[i].y = randLoc(randGen);
        particle[i].theta = randTheta(randGen);
    }
    return particle;
}

// Apply a pose delta to every particle so the cloud tracks robot motion.
// This is the prediction step of the particle filter.
std::vector<Particle> teleport(std::vector<Particle> particle, std::vector<deltaPose> ΔPose) {
    for (int i = 0; i < particle.size(); i++) {
        particle[i].x = particle[i].x + ΔPose[i].x;
        particle[i].y = particle[i].y + ΔPose[i].y;
        particle[i].theta = wrap(particle[i].theta + ΔPose[i].theta, 0, 360);
    }
    return particle;
}

// Remove particles that are outside the valid field bounds.
// This acts like a basic confidence gate before weighting the remaining hypotheses.
std::vector<Particle> filter(std::vector<Particle> particle) {
    std::vector<Particle> valid_particle;
    valid_particle.reserve(particle.size());
    for (int i = 0; i < particle.size(); i++) {
        if (particle[i].x < 72.0 && particle[i].x > -72.0 && particle[i].y < 72.0 && particle[i].y > -72.0) valid_particle.emplace_back(particle[i]);
    }
    return valid_particle;
}

// Normalize the weights of the surviving particles.
// If the total weight is large enough, each particle is rescaled and inverted.
std::vector<Particle> normalizer(std::vector<Particle> particle) {
    double weightSum = 0.0;
    for (int i = 0; i < particle.size(); i++) {
        weightSum += particle[i].weight;
    }
    if (weightSum > 1.1) {
        for (int i = 0; i < particle.size(); i++) {
            particle[i].weight /= weightSum;
            particle[i].weight = 1 - particle[i].weight;
        }
    }
    return particle;
}

// Sort particles by confidence so the best hypotheses are placed first.
// Higher weights represent more likely matches to the observed robot pose.
void particle_sort(std::vector<Particle>& particle) {
    std::sort(particle.begin(), particle.end(), [](const Particle& a, const Particle& b) {
        return a.weight > b.weight;
    });
}

// Simple placeholder resampling routine.
// Right now it copies the strongest particle into a new cloud of fixed size.
std::vector<Particle> resample(std::vector<Particle> old_cloud) {
    std::vector<Particle> new_cloud;
    new_cloud.reserve(500);
    for (int i = 0; i < 500; i++) {
        new_cloud.emplace_back(old_cloud[0]);
    }
    return new_cloud;
}

// Compute the pose error between the measured robot pose and each particle.
// The result is a vector of relative offsets for x, y, and theta.
std::vector<deltaPose> poseError(std::vector<Particle> particle, lemlib::Pose raycastingPose) {
    std::vector<deltaPose> ΔPose;
    for (int i = 0; i < particle.size(); i++) {
        ΔPose[i].x = raycastingPose.x -  particle[i].x;
        ΔPose[i].y = raycastingPose.y -  particle[i].y;
        ΔPose[i].theta = raycastingPose.theta -  particle[i].theta;
    }
    return ΔPose;
}

// Recalculate each particle's weight based on how far it is from the robot's measured pose.
// Larger linear error and heading error change the confidence score.
std::vector<Particle> weigh(std::vector<Particle> particle, std::vector<deltaPose> ΔPose) {
    for (int i = 0; i < particle.size(); i++) {
        double linError = std::sqrt(std::pow(ΔPose[i].x, 2) + std::pow(ΔPose[i].y, 2));
        particle[i].weight = (linError * 2.0) * ΔPose[i].theta;
    }
    return particle;
}

// Full Monte Carlo localization update pipeline.
// 1. Compare each particle to the current pose estimate.
// 2. Move particles using odometry.
// 3. Drop impossible particles.
// 4. Re-weight them relative to the measurement.
// 5. Sort by confidence for the next cycle.
std::vector<Particle> mcl(std::vector<Particle> particle, lemlib::Pose raycastingPose) {
    std::vector<deltaPose> ΔPose = poseError(particle, raycastingPose);
    particle = normalizer(weigh(filter(teleport(particle, ΔPose)), ΔPose));
    particle_sort(particle);
    return particle;
}