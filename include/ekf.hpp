#pragma once

// Extended Kalman filter state used to smooth odometry and sensor data.
// The filter keeps an estimate of x, y, and heading with a covariance matrix
// that reflects our confidence in the current pose.
#include "lemlib/pose.hpp" // IWYU pragma: keep
#include <cmath> // IWYU pragma: keep
#include <array> // IWYU pragma: keep
#include <cstddef> // IWYU pragma: keep

class Ekf {
public:
    explicit Ekf(lemlib::Pose initialPose = lemlib::Pose(0, 0, 0),
                 double initialPositionVariance = 1.0,
                 double initialHeadingVariance = 0.1);

    void reset(lemlib::Pose pose, double positionVariance,
               double headingVariance);

    // Heading matches LemLib: radians internally, 0 = +y (up the field),
    // increasing clockwise. Pose headings passed in/out are degrees.
    void predict(double forwardDistance, double turnRadians,
                 double positionProcessVariance,
                 double headingProcessVariance);

    void updateMclPose(lemlib::Pose measuredPose,
                       double positionMeasurementVariance,
                       double headingMeasurementVariance);
    void updateRayCastingPose(lemlib::Pose measuredPose,
                              double positionMeasurementVariance,
                              double headingMeasurementVariance);

    lemlib::Pose getPose() const;

    // Debug getters
    double getXStdDev() const { return std::sqrt(covariance[0][0]); }   // inches
    double getYStdDev() const { return std::sqrt(covariance[1][1]); }   // inches
    double getHeadingStdDev() const {                                   // degrees
        return std::sqrt(covariance[2][2]) * 180.0 / M_PI;
    }
    double getLastInnovation(int i) const { return lastInnovation[i]; }

private:
    using Matrix3 = std::array<std::array<double, 3>, 3>;

    std::array<double, 3> state{};
    Matrix3 covariance{};
    std::array<double, 3> lastInnovation{};

    void updatePose(lemlib::Pose measuredPose,
                    double positionMeasurementVariance,
                    double headingMeasurementVariance);
    void updateScalarMeasurement(std::size_t stateIndex, double measurement,
                                 double variance);
};

extern Ekf poseEkf;
void ekfStart();

void ekf();
