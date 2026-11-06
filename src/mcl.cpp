// all other includes in devices
#include "devices.hpp" // IWYU pragma: keep
#include "functions.hpp"
#include <algorithm>
#include <cmath>
#include <vector>
#include <random>

struct Particle{
    double x;
    double y;
    double theta;
    double weight;
};

std::vector<Particle> spawner(int N) {
    std::vector<Particle> particle;
    particle.reserve(N);
    particle.resize(N);
    for (int i = 0; i < N; i++) {
        particle[i].x = 0.0;
        particle[i].y = 0.0;
        particle[i].theta = 0.0;
        particle[i].weight = 0.0;
    }
    if (particle.size() < particle.capacity()) lcd::print(1, "Failure");
    return particle;
}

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

std::vector<Particle> teleport(std::vector<Particle> particle, lemlib::Pose ΔPose) {
    for (int i = 0; i < particle.size(); i++) {
        particle[i].x = particle[i].x + ΔPose.x;
        particle[i].y = particle[i].y + ΔPose.y;
        particle[i].theta = wrap(particle[i].theta + ΔPose.theta, 0, 360);
    }
    return particle;
}

std::vector<Particle> filter(std::vector<Particle> particle) {
    std::vector<Particle> valid_particle;
    valid_particle.reserve(particle.size());
    for (int i = 0; i < particle.size(); i++) {
        if (particle[i].x < 72.0 && particle[i].x > -72.0 && particle[i].y < 72.0 && particle[i].y > -72.0) valid_particle.emplace_back(particle[i]);
    }
    return valid_particle;
}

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

void particle_sort(std::vector<Particle>& particle) {
    std::sort(particle.begin(), particle.end(), [](const Particle& a, const Particle& b) {
        return a.weight > b.weight;
    });
}

std::vector<Particle> resample(std::vector<Particle> old_cloud) {
    std::vector<Particle> new_cloud;
    new_cloud.reserve(500);
    for (int i = 0; i < 500; i++) {
        new_cloud.emplace_back(old_cloud[0]);
    }
    return new_cloud;
}

std::vector<Particle> weigh(std::vector<Particle> particle, lemlib::Pose ΔPose) {
    double linError = std::sqrt(std::pow(ΔPose.x, 2) + std::pow(ΔPose.y, 2));
    for (int i = 0; i < particle.size(); i++) {
        particle[i].weight = (linError * 2.0) * ΔPose.theta;
    }
    return particle;
}

std::vector<Particle> mcl(std::vector<Particle> particle, lemlib::Pose ΔPose) {
    particle = normalizer(weigh(filter(teleport(particle, ΔPose)), ΔPose));
    particle_sort(particle);
    particle_sort(normalizer(weigh(filter(teleport(particle, ΔPose)), ΔPose)));
}