#pragma once

#include "lemlib/pose.hpp"

#include <array>
#include <cstddef>

class Ekf {
public:
    explicit Ekf(lemlib::Pose initialPose = lemlib::Pose(0, 0, 0),
                 double initialPositionVariance = 1.0,
                 double initialHeadingVariance = 0.1);

    void reset(lemlib::Pose pose, double positionVariance,
               double headingVariance);

    // Heading is 0 along +x and increases counter-clockwise; angles use radians.
    void predict(double forwardDistance, double turnRadians,
                 double positionProcessVariance,
                 double headingProcessVariance);

    // Pose headings use degrees; heading variances use squared radians.
    void updateMclPose(lemlib::Pose measuredPose,
                       double positionMeasurementVariance,
                       double headingMeasurementVariance);
    void updateRayCastingPose(lemlib::Pose measuredPose,
                              double positionMeasurementVariance,
                              double headingMeasurementVariance);

    lemlib::Pose getPose() const;

private:
    using Matrix3 = std::array<std::array<double, 3>, 3>;

    std::array<double, 3> state{};
    Matrix3 covariance{};

    void updatePose(lemlib::Pose measuredPose,
                    double positionMeasurementVariance,
                    double headingMeasurementVariance);
    void updateScalarMeasurement(std::size_t stateIndex, double measurement,
                                 double variance);
};

void ekf();
