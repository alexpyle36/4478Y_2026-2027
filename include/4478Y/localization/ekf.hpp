#pragma once

/**
 * @file ekf.hpp
 * @brief Extended Kalman filter interface for robot pose estimation.
 */
#include "lemlib/pose.hpp" // IWYU pragma: keep
#include <cmath> // IWYU pragma: keep
#include <array> // IWYU pragma: keep
#include <cstddef> // IWYU pragma: keep

class Ekf {
public:
    /**
     * @brief Initialize the filter with a pose and diagonal covariance.
     * @param initialPose Initial position in inches and heading in degrees.
     * @param initialPositionVariance Initial x/y variance in square inches.
     * @param initialHeadingVariance Initial heading variance in square radians.
     */
    explicit Ekf(lemlib::Pose initialPose = lemlib::Pose(0, 0, 0),
                 double initialPositionVariance = 1.0,
                 double initialHeadingVariance = 0.1);

    /** Reset the state and covariance to the supplied initial conditions. */
    void reset(lemlib::Pose pose, double positionVariance,
               double headingVariance);

    /**
     * @brief Predict pose and uncertainty after a robot-relative motion.
     * @param forwardDistance Signed travel distance in inches.
     * @param turnRadians Signed heading change in radians.
     * @param positionProcessVariance Process variance added to x and y.
     * @param headingProcessVariance Process variance added to heading.
     *
     * Heading follows LemLib's convention: zero points along +y and increases
     * clockwise. Pose headings at the public boundary are in degrees.
     */
    void predict(double forwardDistance, double turnRadians,
                 double positionProcessVariance,
                 double headingProcessVariance);

    /** Fuse a pose estimate produced by Monte Carlo localization. */
    void updateMclPose(lemlib::Pose measuredPose,
                       double positionMeasurementVariance,
                       double headingMeasurementVariance);

    /** Fuse a pose estimate produced by distance-sensor ray casting. */
    void updateRayCastingPose(lemlib::Pose measuredPose,
                              double positionMeasurementVariance,
                              double headingMeasurementVariance);

    /** @return Current filtered pose, with heading expressed in degrees. */
    lemlib::Pose getPose() const;

    /** @return Current x-position standard deviation in inches. */
    double getXStdDev() const { return std::sqrt(covariance[0][0]); }

    /** @return Current y-position standard deviation in inches. */
    double getYStdDev() const { return std::sqrt(covariance[1][1]); }

    /** @return Current heading standard deviation in degrees. */
    double getHeadingStdDev() const {
        return std::sqrt(covariance[2][2]) * 180.0 / M_PI;
    }

    /** @return Most recent measurement innovation for state index 0, 1, or 2. */
    double getLastInnovation(int i) const { return lastInnovation[i]; }

private:
    using Matrix3 = std::array<std::array<double, 3>, 3>;

    std::array<double, 3> state{}; ///< x, y, and heading in radians.
    Matrix3 covariance{}; ///< State covariance matrix.
    std::array<double, 3> lastInnovation{}; ///< Most recent residual per state.

    void updatePose(lemlib::Pose measuredPose,
                    double positionMeasurementVariance,
                    double headingMeasurementVariance);
    void updateScalarMeasurement(std::size_t stateIndex, double measurement,
                                 double variance);
};

/** Shared EKF instance used by localization tasks. */
extern Ekf poseEkf;

/** Reset the shared EKF from the calibrated chassis pose. */
void ekfStart();

/** Background task entry point for odometry-based EKF prediction. */
void ekf();
