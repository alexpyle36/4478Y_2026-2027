// TEAM: Experimental localization approach.
// This file explores a particle-filter method for estimating the robot's pose on
// the field. It is a concept for how the robot could reason about uncertainty and
// choose the most likely field position.
// TECH: This is a Monte Carlo localization prototype using a particle cloud, a
// weight update step, and filtering logic for valid positions.
#include "devices.hpp" // IWYU pragma: keep
#include "lemlib/pose.hpp"
#include "lemlib/util.hpp"
#include <random>
#include <vector>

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
std::vector<Particle> teleport(std::vector<Particle> particle, deltaPose ΔPose) {
    std::mt19937 randGen(pros::millis()); 
    std::normal_distribution<double> linNoise(0.0, 0.15);
    std::normal_distribution<double> thetaNoise(0.0, 0.4);
    for (int i = 0; i < particle.size(); i++) {
        particle[i].x = particle[i].x + ΔPose.x + linNoise(randGen);
        particle[i].y = particle[i].y + ΔPose.y + linNoise(randGen);
        double theta = particle[i].theta + ΔPose.theta + thetaNoise(randGen);
        particle[i].theta = wrap(theta, 0, 360);
    }
    return particle;
}

// Remove particles that are outside the valid field bounds.
// This acts like a basic confidence gate before weighting the remaining hypotheses.
std::vector<Particle> filter(std::vector<Particle> particle) {
    std::vector<Particle> valid_particle;
    valid_particle.reserve(particle.size());
    for (int i = 0; i < particle.size(); i++) {
        if (particle[i].x < 72.0 && particle[i].x > -72.0 && particle[i].y < 72.0 && particle[i].y > -72.0) {
            valid_particle.emplace_back(particle[i]);
        }
    }
    if (valid_particle.empty()) return generator(); // Respawn cloud across the field if completely lost
    return valid_particle;
}

// Normalize the weights of the surviving particles.
// If the total weight is large enough, each particle is rescaled and inverted.
std::vector<Particle> normalizer(std::vector<Particle> particle) {
    double weightSum = 0.0;
    for (int i = 0; i < particle.size(); i++) {
        weightSum += particle[i].weight;
    }
    if (weightSum > 0.0001) {
        for (int i = 0; i < particle.size(); i++) {
            particle[i].weight /= weightSum;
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
    std::mt19937 randGen(pros::millis());
    std::uniform_real_distribution<double> weightWheel(0.0, 1.0);
    std::vector<Particle> new_cloud;
    new_cloud.reserve(500);
    for (int i = 0; i < 500; i++) {
        double wheel = weightWheel(randGen);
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
deltaPose poseError(lemlib::Pose raycastingPose, lemlib::Pose lastRaycastingPose) {
    deltaPose ΔPose;
    ΔPose.x = raycastingPose.x - lastRaycastingPose.x;
    ΔPose.y = raycastingPose.y - lastRaycastingPose.y;
    ΔPose.theta = lemlib::angleError(raycastingPose.theta, lastRaycastingPose.theta);
    return ΔPose;
}

// Recalculate each particle's weight based on how far it is from the robot's measured pose.
// Larger linear error and heading error change the confidence score.
std::vector<Particle> weigh(std::vector<Particle> particle, lemlib::Pose raycastingPose) {
    for (int i = 0; i < particle.size(); i++) {
        double linError = std::sqrt(std::pow(raycastingPose.x - particle[i].x, 2) + std::pow(raycastingPose.y - particle[i].y, 2));
        double linprob = std::exp(-std::pow(linError, 2) / (2.0 * pow(2.0, 2)));
        double thetaprob = std::exp(-std::pow(lemlib::angleError(raycastingPose.theta, particle[i].theta), 2) / (2.0 * pow(8.0, 2)));
        particle[i].weight = linprob * thetaprob;
    }
    return particle;
}

lemlib::Pose estimatePose(const std::vector<Particle>& particle) {
    float x = 0.0;
    float y = 0.0;
    float totalSin = 0.0;
    float totalCos = 0.0;
    float totalWeight = 0.0;
    for (int i = 0; i < particle.size(); i++) {
        x += particle[i].x * particle[i].weight;
        y += particle[i].y * particle[i].weight;
        double rad = particle[i].theta * (M_PI / 180.0);
        totalSin += std::sin(rad) * particle[i].weight;
        totalCos += std::cos(rad) * particle[i].weight;
        totalWeight += particle[i].weight;
    }
    float finalRad = std::atan2(totalSin, totalCos);
    float finalTheta = finalRad * (180.0 / M_PI);
    if (finalTheta < 0.0) finalTheta += 360.0;
    if (totalWeight == 0.0) {
        return {x, y, finalTheta};
    }
    return {(x / totalWeight), (y / totalWeight), finalTheta};
}

// Full Monte Carlo localization update pipeline.
// 1. Compare each particle to the current pose estimate.
// 2. Move particles using odometry.
// 3. Drop impossible particles.
// 4. Re-weight them relative to the measurement.
// 5. Sort by confidence for the next cycle.
lemlib::Pose mcl(std::vector<Particle>& particle, lemlib::Pose raycastingPose, lemlib::Pose lastRaycastingPose) {
    deltaPose ΔPose = poseError(raycastingPose, lastRaycastingPose);
    particle = teleport(particle, ΔPose);
    particle = filter(particle);
    particle = weigh(particle, raycastingPose);
    particle = normalizer(particle);
    particle_sort(particle);
    particle = resample(particle);
    particle = normalizer(weigh(particle, raycastingPose));
    particle_sort(particle);
    return estimatePose(particle);
}