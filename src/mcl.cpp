// TEAM: Experimental localization approach.
// This file explores a particle-filter method for estimating the robot's pose on
// the field. It is a concept for how the robot could reason about uncertainty and
// choose the most likely field position.
// TECH: This is a Monte Carlo localization prototype using a particle cloud, a
// weight update step, and filtering logic for valid positions.
#include "devices.hpp" // IWYU pragma: keep
#include "lemlib/pose.hpp"
#include "lemlib/util.hpp"
#include "math.hpp"
#include <algorithm>
#include <random>
#include <vector>

// Create an initial particle cloud of size N.
// The robot starts at the origin with a very small weight so it can be updated later.
std::vector<Particle> spawner(const int N) {
    std::vector<Particle> particle;
    particle.reserve(N);
    particle.resize(N);
    for (auto& p : particle) {
        p.x = 0.0;
        p.y = 0.0;
        p.theta = 0.0;
        p.weight = 0.0002;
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
    for (auto& p : particle) {
        p.x = randLoc(randGen);
        p.y = randLoc(randGen);
        p.theta = randTheta(randGen);
    }
    return particle;
}

// Apply a pose delta to every particle so the cloud tracks robot motion.
// This is the prediction step of the particle filter.
std::vector<Particle> teleport(std::vector<Particle>& particle, const deltaPose ΔPose) {
    std::mt19937 randGen(pros::millis()); 
    std::normal_distribution<double> linNoise(0.0, 0.15);
    std::normal_distribution<double> thetaNoise(0.0, 0.4);
    for (auto& p : particle) {
        p.x = p.x + ΔPose.x + linNoise(randGen);
        p.y = p.y + ΔPose.y + linNoise(randGen);
        const double theta = p.theta + ΔPose.theta + thetaNoise(randGen);
        p.theta = wrap(theta, 0, 360);
    }
    return particle;
}

// Remove particles that are outside the valid field bounds.
// This acts like a basic confidence gate before weighting the remaining hypotheses.
std::vector<Particle> filter(const std::vector<Particle>& particle) {
    std::vector<Particle> valid_particle;
    valid_particle.reserve(particle.size());
    for (const auto& p : particle) {
        if (p.x < 72.0 && p.x > -72.0 && p.y < 72.0 && p.y > -72.0) {
            valid_particle.emplace_back(p);
        }
    }
    if (valid_particle.empty()) return generator(); // Respawn cloud across the field if completely lost
    return valid_particle;
}

// Normalize the weights of the surviving particles.
// If the total weight is large enough, each particle is rescaled and inverted.
std::vector<Particle> normalizer(std::vector<Particle>& particle) {
    double weightSum = 0.0;
    for (const auto& p : particle) {
        weightSum += p.weight;
    }
    if (weightSum > 0.0001) {
        for (auto& p : particle) {
            p.weight /= weightSum;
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
std::vector<Particle> resample(const std::vector<Particle>& old_cloud) {
    std::mt19937 randGen(pros::millis());
    std::uniform_real_distribution<double> weightWheel(0.0, 1.0);
    std::vector<Particle> new_cloud;
    new_cloud.reserve(500);
    for (int i = 0; i < 500; i++) {
        const double wheel = weightWheel(randGen);
        int selectedParticle = 0;
        for (int j = 0; j < old_cloud.size(); j++) {
            if (wheel >= old_cloud[j].weight || j == old_cloud.size() - 1) {
                selectedParticle = j;
                break;
            }
        }
        new_cloud.emplace_back(old_cloud[selectedParticle]);
    }
    return new_cloud;
}

// Compute the pose error between the measured robot pose and each particle.
// The result is a vector of relative offsets for x, y, and theta.
deltaPose poseError(const lemlib::Pose raycastingPose, const lemlib::Pose lastRaycastingPose) {
    deltaPose ΔPose;
    ΔPose.x = raycastingPose.x - lastRaycastingPose.x;
    ΔPose.y = raycastingPose.y - lastRaycastingPose.y;
    ΔPose.theta = lemlib::angleError(raycastingPose.theta, lastRaycastingPose.theta);
    return ΔPose;
}

// Recalculate each particle's weight based on how far it is from the robot's measured pose.
// Larger linear error and heading error change the confidence score.
std::vector<Particle> weigh(std::vector<Particle>& particle, const lemlib::Pose raycastingPose) {
    const double linSigma = 2.0;
    const double thetaSigma = 8.0;
    for (auto& p : particle) {
        const double linError = std::sqrt(std::pow(raycastingPose.x - p.x, 2) + std::pow(raycastingPose.y - p.y, 2));
        const double linprob = std::exp(-std::pow(linError, 2) / (2.0 * pow(linSigma, 2)));
        const double thetaprob = std::exp(-std::pow(lemlib::angleError(raycastingPose.theta, p.theta), 2) / (2.0 * pow(thetaSigma, 2)));
        p.weight = linprob * thetaprob;
    }
    return particle;
}

lemlib::Pose estimatePose(const std::vector<Particle>& particle) {
    double x = 0.0;
    double y = 0.0;
    double totalSin = 0.0;
    double totalCos = 0.0;
    double totalWeight = 0.0;
    for (const auto& p : particle) {
        x += p.x * p.weight;
        y += p.y * p.weight;
        const double rad = lemlib::degToRad(p.theta);
        totalSin += std::sin(rad) * p.weight;
        totalCos += std::cos(rad) * p.weight;
        totalWeight += p.weight;
    }
    const double finalRad = std::atan2(totalSin, totalCos);
    const double finalTheta = wrapDegrees(lemlib::radToDeg(finalRad));
    if (totalWeight == 0.0) {
        return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(finalTheta)};
    }
    return {static_cast<float>(x / totalWeight), static_cast<float>(y / totalWeight), static_cast<float>(finalTheta)};
}

// Full Monte Carlo localization update pipeline.
// 1. Compare each particle to the current pose estimate.
// 2. Move particles using odometry.
// 3. Drop impossible particles.
// 4. Re-weight them relative to the measurement.
// 5. Sort by confidence for the next cycle.
lemlib::Pose mcl(std::vector<Particle>& particle, const lemlib::Pose raycastingPose, const lemlib::Pose lastRaycastingPose) {
    const deltaPose ΔPose = poseError(raycastingPose, lastRaycastingPose);
    particle = teleport(particle, ΔPose);
    particle = filter(particle);
    particle = weigh(particle, raycastingPose);
    particle = normalizer(particle);
    particle_sort(particle);
    particle = resample(particle);
    particle = weigh(particle, raycastingPose);
    particle = normalizer(particle);
    particle_sort(particle);
    return estimatePose(particle);
}