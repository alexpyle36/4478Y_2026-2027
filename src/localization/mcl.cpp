/**
 * @file mcl.cpp
 * @brief Particle-filter localization utilities and update pipeline.
 *
 * Each particle represents a candidate field pose with an associated weight.
 */
#include "4478Y/api.hpp" // IWYU pragma: keep
#include "lemlib/pose.hpp"
#include "lemlib/util.hpp"
#include "4478Y/misc/math.hpp"
#include <algorithm>
#include <random>
#include <vector>

/** Create `N` zero-pose particles with a small initial weight. */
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

/** Generate an initial particle cloud uniformly across the field and heading. */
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

/**
 * @brief Propagate every particle by the measured pose delta plus motion noise.
 * @param particle Particle cloud to update in place.
 * @param ΔPose Odometry-derived change in x, y, and heading.
 * @return Updated particle cloud.
 */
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

/**
 * @brief Remove particles outside the field bounds.
 * @return Valid particles, or a newly generated cloud if none survive.
 */
std::vector<Particle> filter(const std::vector<Particle>& particle) {
    std::vector<Particle> valid_particle;
    valid_particle.reserve(particle.size());
    for (const auto& p : particle) {
        if (p.x < 72.0 && p.x > -72.0 && p.y < 72.0 && p.y > -72.0) {
            valid_particle.emplace_back(p);
        }
    }
    if (valid_particle.empty()) return generator();
    return valid_particle;
}

/**
 * @brief Normalize particle weights when their sum exceeds the small-value guard.
 * @param particle Cloud whose weights are normalized in place.
 * @return The same cloud with normalized weights when normalization is applied.
 */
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

/** Sort particles in descending order of weight. */
void particle_sort(std::vector<Particle>& particle) {
    std::sort(particle.begin(), particle.end(), [](const Particle& a, const Particle& b) {
        return a.weight > b.weight;
    });
}

/**
 * @brief Construct a fixed-size particle cloud by selecting from the input.
 * @param old_cloud Source candidates and weights.
 * @return A new cloud containing 500 selected particles.
 */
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

/**
 * @brief Compute the signed pose delta between two observations.
 * @param raycastingPose Current sensor-derived pose.
 * @param lastRaycastingPose Previous sensor-derived pose.
 */
deltaPose poseError(const lemlib::Pose raycastingPose, const lemlib::Pose lastRaycastingPose) {
    deltaPose ΔPose;
    ΔPose.x = raycastingPose.x - lastRaycastingPose.x;
    ΔPose.y = raycastingPose.y - lastRaycastingPose.y;
    ΔPose.theta = lemlib::angleError(raycastingPose.theta, lastRaycastingPose.theta);
    return ΔPose;
}

/**
 * @brief Assign likelihood weights using position and heading error.
 * @param particle Cloud whose weights are replaced.
 * @param raycastingPose Sensor-derived pose observation.
 * @return The updated cloud.
 */
std::vector<Particle> weigh(std::vector<Particle>& particle, const lemlib::Pose raycastingPose) {
    const double linSigma = 2.0;
    const double thetaSigma = 8.0;
    for (auto& p : particle) {
        const double xError = raycastingPose.x - p.x;
        const double yError = raycastingPose.y - p.y;
        const double linError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
        const double linprob = std::exp(-std::pow(linError, 2) / (2.0 * pow(linSigma, 2)));
        const double thetaError = lemlib::angleError(raycastingPose.theta, p.theta);
        const double thetaprob = std::exp(-std::pow(thetaError, 2) / (2.0 * pow(thetaSigma, 2)));
        p.weight = linprob * thetaprob;
    }
    return particle;
}

/**
 * @brief Compute the weighted mean position and circular mean heading.
 * @param particle Weighted candidate poses.
 * @return Estimated pose; returns the unnormalized weighted sums if total weight is zero.
 */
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

/**
 * @brief Run one particle-filter localization update.
 *
 * Applies odometry propagation, field-bound filtering, measurement weighting,
 * normalization, sorting, and resampling before returning the pose estimate.
 *
 * @param particle Particle cloud updated in place.
 * @param raycastingPose Current sensor-derived pose observation.
 * @param lastRaycastingPose Previous observation used to estimate motion.
 * @return Estimated robot pose.
 */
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