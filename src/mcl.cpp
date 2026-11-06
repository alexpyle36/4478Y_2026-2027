// all other includes in devices
#include "devices.hpp" // IWYU pragma: keep
#include "lemlib/pose.hpp"
#include <vector>

struct Particle{
    double x;
    double y;
    double theta;
    double weight;
};

struct deltaPose{
    double x;
    double y;
    double theta;
};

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

std::vector<Particle> teleport(std::vector<Particle> particle, std::vector<deltaPose> ΔPose) {
    for (int i = 0; i < particle.size(); i++) {
        particle[i].x = particle[i].x + ΔPose[i].x;
        particle[i].y = particle[i].y + ΔPose[i].y;
        particle[i].theta = wrap(particle[i].theta + ΔPose[i].theta, 0, 360);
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

std::vector<deltaPose> poseError(std::vector<Particle> particle, lemlib::Pose raycastingPose) {
    std::vector<deltaPose> ΔPose;
    for (int i = 0; i < particle.size(); i++) {
        ΔPose[i].x = raycastingPose.x -  particle[i].x;
        ΔPose[i].y = raycastingPose.y -  particle[i].y;
        ΔPose[i].theta = raycastingPose.theta -  particle[i].theta;
    }
    return ΔPose;
}

std::vector<Particle> weigh(std::vector<Particle> particle, std::vector<deltaPose> ΔPose) {
    for (int i = 0; i < particle.size(); i++) {
        double linError = std::sqrt(std::pow(ΔPose[i].x, 2) + std::pow(ΔPose[i].y, 2));
        particle[i].weight = (linError * 2.0) * ΔPose[i].theta;
    }
    return particle;
}

std::vector<Particle> mcl(std::vector<Particle> particle, lemlib::Pose raycastingPose) {
    std::vector<deltaPose> ΔPose = poseError(particle, raycastingPose);
    particle = normalizer(weigh(filter(teleport(particle, ΔPose)), ΔPose));
    particle_sort(particle);
    return particle;
}