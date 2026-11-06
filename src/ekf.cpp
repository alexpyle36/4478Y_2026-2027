// TEAM: State estimation for better localization.
// This filter helps the robot maintain a smoother and more reliable pose estimate
// by combining useful motion information with sensor updates.
// TECH: The file implements an EKF with a 3-state model for x, y, and heading,
// including prediction and measurement update math using covariance and Kalman gain.
#include "devices.hpp" // IWYU pragma: keep
#include "ekf.hpp"

namespace {
constexpr double degreesToRadians = M_PI / 180.0;
constexpr double radiansToDegrees = 180.0 / M_PI;

// Wraps an angle in radians to (-pi, pi].
double wrapRadians(double angle) {
   return std::remainder(angle, 2.0 * M_PI);
}
} // namespace

Ekf poseEkf;

// Constructor: initialize the filter with the current pose and starting
// uncertainty. Lower variances mean "we trust this estimate more". This is
// where the filter begins life with a pose and a confidence level for that pose.
Ekf::Ekf(lemlib::Pose initialPose, double initialPositionVariance,
        double initialHeadingVariance) {
   reset(initialPose, initialPositionVariance, initialHeadingVariance);
}

// Resets the filter to a known pose and resets the covariance matrix to the
// starting uncertainty values.
void Ekf::reset(lemlib::Pose pose, double positionVariance,
               double headingVariance) {
   state = {pose.x, pose.y, wrapRadians(pose.theta * degreesToRadians)};
   covariance = {};
   covariance[0][0] = positionVariance;
   covariance[1][1] = positionVariance;
   covariance[2][2] = headingVariance;
   lastInnovation = {};
}

// Heading convention matches LemLib: 0 = +y (up the field), clockwise positive.
// So moving forward changes x by sin(heading) and y by cos(heading).
// Predicts the robot pose after a motion command.
// This step takes the last known pose, applies the expected movement, and bumps
// the uncertainty up a little because the real robot may not perfectly match the
// model.
void Ekf::predict(double forwardDistance, double turnRadians,
                 double positionProcessVariance,
                 double headingProcessVariance) {
   const double midpointHeading = state[2] + turnRadians / 2.0;
   const double sinHeading = std::sin(midpointHeading);
   const double cosHeading = std::cos(midpointHeading);

   state[0] += forwardDistance * sinHeading;
   state[1] += forwardDistance * cosHeading;
   state[2] = wrapRadians(state[2] + turnRadians);

   // Jacobian of the motion model: how a small heading error turns into
   // x and y error. d(x)/d(heading) = d*cos, d(y)/d(heading) = -d*sin.
   const Matrix3 jacobian = {{{1.0, 0.0,  forwardDistance * cosHeading},
                              {0.0, 1.0, -forwardDistance * sinHeading},
                              {0.0, 0.0, 1.0}}};

   // predictedCovariance = J * P * J^T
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

   // Process noise: extra doubt added because odometry isn't perfect.
   predictedCovariance[0][0] += positionProcessVariance;
   predictedCovariance[1][1] += positionProcessVariance;
   predictedCovariance[2][2] += headingProcessVariance;
   covariance = predictedCovariance;
}

void Ekf::updateMclPose(lemlib::Pose measuredPose,
                       double positionMeasurementVariance,
                       double headingMeasurementVariance) {
   updatePose(measuredPose, positionMeasurementVariance,
              headingMeasurementVariance);
}

void Ekf::updateRayCastingPose(lemlib::Pose measuredPose,
                              double positionMeasurementVariance,
                              double headingMeasurementVariance) {
   updatePose(measuredPose, positionMeasurementVariance,
              headingMeasurementVariance);
}

// Applies a measurement update from a sensor or localization source.
// The filter compares the measured pose with the current estimate, then adjusts
// the estimate using the Kalman gain so the robot trusts the measurement more
// when the sensor is reliable.
void Ekf::updatePose(lemlib::Pose measuredPose,
                    double positionMeasurementVariance,
                    double headingMeasurementVariance) {
   updateScalarMeasurement(0, measuredPose.x, positionMeasurementVariance);
   updateScalarMeasurement(1, measuredPose.y, positionMeasurementVariance);
   updateScalarMeasurement(2, measuredPose.theta * degreesToRadians,
                           headingMeasurementVariance);
   state[2] = wrapRadians(state[2]);
}

void Ekf::updateScalarMeasurement(std::size_t stateIndex, double measurement,
                                 double variance) {
   // Innovation: how wrong was the filter's guess? (heading wraps at +-pi)
   const double innovation =
       stateIndex == 2 ? wrapRadians(measurement - state[stateIndex])
                       : measurement - state[stateIndex];
   lastInnovation[stateIndex] = innovation; // saved for the debug display

   const double innovationVariance =
       covariance[stateIndex][stateIndex] + variance;

   // Kalman gain: how much to trust the measurement, per state variable.
   std::array<double, 3> kalmanGain{};
   for (std::size_t i = 0; i < 3; ++i) {
       kalmanGain[i] = covariance[i][stateIndex] / innovationVariance;
       state[i] += kalmanGain[i] * innovation;
   }

   // Uncertainty shrinks after absorbing a measurement.
   Matrix3 updatedCovariance = covariance;
   for (std::size_t row = 0; row < 3; ++row) {
       for (std::size_t column = 0; column < 3; ++column) {
           updatedCovariance[row][column] -=
               kalmanGain[row] * covariance[stateIndex][column];
       }
   }

   // Clean up tiny floating-point asymmetries.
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

lemlib::Pose Ekf::getPose() const {
   return lemlib::Pose(state[0], state[1], state[2] * radiansToDegrees);
}

namespace {
// Feeds the EKF's predict step using LemLib's odometry: every 10 ms, work out
// how far the robot moved and turned since the last tick.
void ekf_fn() {
   lemlib::Pose last = chassis.getPose();
   while (true) {
       lemlib::Pose now = chassis.getPose();

       // Turn since last tick (degrees, wrapped so 359 -> 1 counts as +2).
       const double turnDegrees = std::remainder(now.theta - last.theta, 360.0);
       const double midHeadingRadians =
           (last.theta + turnDegrees / 2.0) * degreesToRadians;

       // Distance moved along the robot's heading (negative when backing up).
       const double dx = now.x - last.x;
       const double dy = now.y - last.y;
       const double forward = dx * std::sin(midHeadingRadians) +
                              dy * std::cos(midHeadingRadians);

       // Starting variances: ~0.2 in of drift growth per second driving,
       // ~0.6 degrees of heading growth per second. Tune these later.
       poseEkf.predict(forward, turnDegrees * degreesToRadians, 0.0004,
                       0.000001);

       last = now;
       pros::delay(10);
   }
}
} // namespace

// Call once from initialize, AFTER chassis.calibrate().
// Starts the EKF state after the chassis has been calibrated.
// This should be called once during initialization so the filter begins from the
// robot's real current pose.
void ekfStart() {
   poseEkf.reset(chassis.getPose(), 0.25, 0.0012);
}