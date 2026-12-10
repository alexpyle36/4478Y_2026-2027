/**
 * @file ekf.cpp
 * @brief Three-state extended Kalman filter for planar robot localization.
 *
 * The state is (x, y, heading); position is measured in inches and heading is
 * stored internally in radians.
 */
#include "4478Y/localization/ekf.hpp" // IWYU pragma: keep
#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"
#include "4478Y/misc/math.hpp"
#include <cmath>
#include "lemlib/pose.hpp"

Ekf poseEkf;

namespace {
/** Wrap a radian error to the shortest signed angular difference. */
double wrapSignedRadians(double angle) {
	return std::atan2(std::sin(angle), std::cos(angle));
}
} // namespace

/** Initialize the filter state and its diagonal covariance. */
Ekf::Ekf(lemlib::Pose initialPose, double initialPositionVariance,
	double initialHeadingVariance) {
	reset(initialPose, initialPositionVariance, initialHeadingVariance);
}

/** Reset pose, covariance, and innovation history to the supplied conditions. */
void Ekf::reset(lemlib::Pose pose, double positionVariance,
	double headingVariance) {
	state = {pose.x, pose.y, wrapRadians(lemlib::degToRad(pose.theta))};
	covariance = {};
	covariance[0][0] = positionVariance;
	covariance[1][1] = positionVariance;
	covariance[2][2] = headingVariance;
	lastInnovation = {};
}

/**
 * @brief Propagate the pose and covariance through a forward/turn motion.
 *
 * LemLib heading convention is used: zero points along +y and increases
 * clockwise. Process variances model uncertainty accumulated during motion.
 */
void Ekf::predict(double forwardDistance, double turnRadians,
	double positionProcessVariance,
	double headingProcessVariance) {
	const double midpointHeading = state[2] + turnRadians / 2.0;
	const double sinHeading = std::sin(midpointHeading);
	const double cosHeading = std::cos(midpointHeading);

	state[0] += forwardDistance * sinHeading;
	state[1] += forwardDistance * cosHeading;
	state[2] = wrapRadians(state[2] + turnRadians);

	// Linearize the motion model around the midpoint heading.
	const Matrix3 jacobian = {{{1.0, 0.0,  forwardDistance * cosHeading},
		{0.0, 1.0, -forwardDistance * sinHeading},
		{0.0, 0.0, 1.0}}};

	// Propagate covariance as J * P * J^T.
	Matrix3 predictedCovariance{};
	for (std::size_t row = 0; row < 3; ++row) {
		for (std::size_t column = 0; column < 3; ++column) {
			for (std::size_t i = 0; i < 3; ++i) {
				for (std::size_t j = 0; j < 3; ++j) {
					predictedCovariance[row][column] +=
						jacobian[row][i] * covariance[i][j] *
						jacobian[column][j];
				}
			}
		}
	}

	// Add motion-model uncertainty to each state dimension.
	predictedCovariance[0][0] += positionProcessVariance;
	predictedCovariance[1][1] += positionProcessVariance;
	predictedCovariance[2][2] += headingProcessVariance;
	covariance = predictedCovariance;
}

/** Apply an MCL pose as a measurement update. */
void Ekf::updateMclPose(lemlib::Pose measuredPose,
	double positionMeasurementVariance,
	double headingMeasurementVariance) {
	updatePose(measuredPose, positionMeasurementVariance,
		headingMeasurementVariance);
}

/** Apply a distance-sensor ray-casting pose as a measurement update. */
void Ekf::updateRayCastingPose(lemlib::Pose measuredPose,
	double positionMeasurementVariance,
	double headingMeasurementVariance) {
	updatePose(measuredPose, positionMeasurementVariance,
		headingMeasurementVariance);
}

/**
 * @brief Fuse x, y, and heading measurements in sequence.
 * @param measuredPose Observation in inches and degrees.
 * @param positionMeasurementVariance Measurement variance for x and y.
 * @param headingMeasurementVariance Heading measurement variance in square radians.
 */
void Ekf::updatePose(lemlib::Pose measuredPose,
	double positionMeasurementVariance,
	double headingMeasurementVariance) {
	updateScalarMeasurement(0, measuredPose.x, positionMeasurementVariance);
	updateScalarMeasurement(1, measuredPose.y, positionMeasurementVariance);
	updateScalarMeasurement(2, lemlib::degToRad(measuredPose.theta),
		headingMeasurementVariance);
	state[2] = wrapRadians(state[2]);
}

/** Perform a scalar Kalman update for one state component. */
void Ekf::updateScalarMeasurement(std::size_t stateIndex, 
								  double measurement,
								  double variance) {
	// Use the shortest signed angular difference for heading innovations.
	const double innovation =
		stateIndex == 2 ? wrapSignedRadians(measurement - state[stateIndex])
		: measurement - state[stateIndex];
	lastInnovation[stateIndex] = innovation; // Preserve the residual for diagnostics.

	const double innovationVariance =
		covariance[stateIndex][stateIndex] + variance;

	// Compute how each state component responds to this measurement.
	std::array<double, 3> kalmanGain{};
	for (std::size_t i = 0; i < 3; ++i) {
		kalmanGain[i] = covariance[i][stateIndex] / innovationVariance;
		state[i] += kalmanGain[i] * innovation;
	}

	// Reduce covariance after incorporating the observation.
	Matrix3 updatedCovariance = covariance;
	for (std::size_t row = 0; row < 3; ++row) {
		for (std::size_t column = 0; column < 3; ++column) {
			updatedCovariance[row][column] -=
				kalmanGain[row] * covariance[stateIndex][column];
		}
	}

	// Restore covariance symmetry after floating-point updates.
	for (std::size_t row = 0; row < 3; ++row) {
		for (std::size_t column = row + 1; column < 3; ++column) {
			const double average =
				(updatedCovariance[row][column] +
				updatedCovariance[column][row]) /
				2.0;
			updatedCovariance[row][column] = average;
			updatedCovariance[column][row] = average;
		}
	}
	covariance = updatedCovariance;
}

/** @return Current filtered pose, with heading converted to degrees. */
lemlib::Pose Ekf::getPose() const {
	return lemlib::Pose(state[0], state[1], lemlib::radToDeg(state[2]));
}

namespace {
/** Background task that feeds chassis odometry into the EKF prediction step. */
void ekf_fn() {
	lemlib::Pose last = chassis.getPose();
	while (true) {
		lemlib::Pose now = chassis.getPose();

		// Use the shortest signed turn across the 0/360-degree boundary.
		const double turnRadians = wrapSignedRadians(
			(now.theta - last.theta) * M_PI / 180.0);
		const double midHeadingRadians =
			last.theta * M_PI / 180.0 + turnRadians / 2.0;

		// Project field displacement onto the robot's midpoint forward axis.
		const double dx = now.x - last.x;
		const double dy = now.y - last.y;
		const double forward = dx * std::sin(midHeadingRadians) +
			dy * std::cos(midHeadingRadians);

		// Process-noise values are per update and should be tuned empirically.
		poseEkf.predict(forward, turnRadians, 0.0004, 0.000001);

		last = now;
		pros::delay(10);
	}
}
} // namespace

/**
 * @brief Reset the shared filter from the calibrated chassis pose.
 *
 * Call once after chassis calibration and before consuming the EKF estimate.
 */
void ekfStart() {
	poseEkf.reset(chassis.getPose(), 0.25, 0.0012);
}
