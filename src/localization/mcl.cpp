/**
 * @file mcl.cpp
 * @brief Particle-filter localization utilities and update pipeline.
 *
 * Each particle represents a candidate field pose with an associated weight.
 */
#include "main.h" // IWYU pragma: keep
#include "4478Y/localization/mcl.hpp"
#include "lemlib/pose.hpp"
#include "lemlib/util.hpp"
#include "4478Y/misc/math.hpp"
#include <cstddef>
#include <cmath>
#include <random>
#include <vector>

using namespace pros;

namespace {
    std::mt19937& getRng() {
        // Seeded on first actual use, not before main() starts.
        // Mixing micros() with battery/controller state adds extra entropy on V5.
        static std::mt19937 randGen(
            static_cast<unsigned int>(pros::micros()) ^
            static_cast<unsigned int>(pros::battery::get_voltage())
        );
        return randGen;
    }

}

const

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
    std::uniform_real_distribution<float> randLoc(-72.0f, 72.0f);
    std::uniform_real_distribution<float> randTheta(0.0f, 360.0f);
    std::vector<Particle> particle = spawner(500);
    for (auto& p : particle) {
        p.x = randLoc(getRng());
        p.y = randLoc(getRng());
        p.theta = randTheta(getRng());
    }
    return particle;
}

/**
 * @brief Propagate every particle by the measured pose delta plus motion noise.
 * @param particle Particle cloud to update in place.
 * @param ΔPose Odometry-derived change in x, y, and heading.
 */
void teleport(std::vector<Particle>& particle, const deltaPose ΔPose) {
    std::normal_distribution<float> linNoise(0.0f, 0.15f);
    std::normal_distribution<float> thetaNoise(0.0f, 0.4f);
    for (auto& p : particle) {
        p.x = p.x + ΔPose.x + linNoise(getRng());
        p.y = p.y + ΔPose.y + linNoise(getRng());
        const float theta = p.theta + ΔPose.theta + thetaNoise(getRng());
        p.theta = wrap(theta, 0, 360);
    }
}

/**
 * @brief Remove particles outside the field bounds.
 * @param particle Particle cloud to filter in place.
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
 * @brief Construct a fixed-size particle cloud by selecting from the input.
 * @param old_cloud Source candidates and weights.
 * @return A new cloud containing 500 selected particles.
 */
std::vector<Particle> resample(const std::vector<Particle>& old_cloud) {
    std::vector<float> weights;
    weights.reserve(old_cloud.size());
    for (const auto& p : old_cloud) {
        weights.push_back(p.weight);
    }

    // Automatically normalizes weights and builds the cumulative table
    std::discrete_distribution<std::size_t> weightWheel(weights.begin(), weights.end());

    std::vector<Particle> new_cloud;
    new_cloud.reserve(500);
    for (int i = 0; i < 500; i++) {
        std::size_t selectedIndex = weightWheel(getRng());
        new_cloud.emplace_back(old_cloud[selectedIndex]);
    }

    return new_cloud;
}

/**
 * @brief Compute the signed pose delta between two observations.
 * @param raycastingPose Current sensor-derived pose.
 * @param lastRaycastingPose Previous sensor-derived pose.
 * @return Change in x, y, and heading from the last pose to the current pose.
 */
deltaPose poseError(const lemlib::Pose raycastingPose, const lemlib::Pose lastRaycastingPose) {
    deltaPose ΔPose;
    ΔPose.x = raycastingPose.x - lastRaycastingPose.x;
    ΔPose.y = raycastingPose.y - lastRaycastingPose.y;
    ΔPose.theta = lemlib::angleError(raycastingPose.theta, 
                                     lastRaycastingPose.theta);
    return ΔPose;
}

/**
 * @brief Assign likelihood weights using position and heading error.
 * @param particle Cloud whose weights are replaced.
 * @param raycastingPose Sensor-derived pose observation.
 */
void weigh(std::vector<Particle>& particle, const lemlib::Pose& raycastingPose) {
    constexpr float LIN_SIGMA = 2.0f;
    constexpr float THETA_SIGMA = 8.0f;
    for (auto& p : particle) {
        const float xError = raycastingPose.x - p.x;
        const float yError = raycastingPose.y - p.y;
        const float linError = std::sqrt(xError * xError + yError * yError);
        const float linprob = std::exp(-linError * linError / (2.0 * LIN_SIGMA * LIN_SIGMA));
        const float thetaError = lemlib::angleError(raycastingPose.theta, 
                                                    p.theta,
                                                    false);
        const float thetaprob = std::exp(-thetaError * thetaError 
            / (2.0 * THETA_SIGMA * THETA_SIGMA));
        p.weight = linprob * thetaprob;
    }
}

/**
 * @brief Compute the weighted mean position and circular mean heading.
 * @param particle Weighted candidate poses.
 * @param fallbackPose Pose to return if the total weight is zero.
 * @return Estimated pose; returns the unnormalized weighted sums if total weight is zero.
 */
lemlib::Pose estimatePose(const std::vector<Particle>& particle, 
                          const lemlib::Pose& fallbackPose) {
    float x = 0.0;
    float y = 0.0;
    float totalSin = 0.0;
    float totalCos = 0.0;
    float totalWeight = 0.0;
    for (const auto& p : particle) {
        x += p.x * p.weight;
        y += p.y * p.weight;
        const float rad = lemlib::degToRad(p.theta);
        totalSin += std::sin(rad) * p.weight;
        totalCos += std::cos(rad) * p.weight;
        totalWeight += p.weight;
    }
    const float finalRad = std::atan2(totalSin, totalCos);
    const float finalTheta = wrapDegrees(lemlib::radToDeg(finalRad));
    if (totalWeight == 0.0) {
        return fallbackPose;
    }
    x = x / totalWeight;
    y = y / totalWeight;
    return {x, y, finalTheta};
}

/**
 * @brief Run one particle-filter localization update.
 *
 * Applies odometry propagation, field-bound filtering, measurement weighting,
 * and resampling after returning the pose estimate.
 *
 * @param particle Particle cloud updated in place.
 * @param raycastingPose Current sensor-derived pose observation.
 * @param lastRaycastingPose Previous observation used to estimate motion.
 * @return Estimated robot pose.
 */
lemlib::Pose mcl(std::vector<Particle>& particle, 
                 const lemlib::Pose& raycastingPose, 
                 const lemlib::Pose& lastRaycastingPose) {
    const deltaPose ΔPose = poseError(raycastingPose, lastRaycastingPose);
    teleport(particle, ΔPose);
    particle = filter(particle);
    weigh(particle, raycastingPose);
    const lemlib::Pose estimatedPose = estimatePose(particle, raycastingPose);
    particle = resample(particle);
    return estimatedPose;
}