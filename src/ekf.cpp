#include "ekf.hpp"
#include <cmath>

namespace {
constexpr double degreesToRadians = M_PI / 180.0;
constexpr double radiansToDegrees = 180.0 / M_PI;

double wrapRadians(double angle) {
    return std::remainder(angle, 2.0 * M_PI);
}
} // namespace

Ekf::Ekf(lemlib::Pose initialPose, double initialPositionVariance, double initialHeadingVariance) {
    reset(initialPose, initialPositionVariance, initialHeadingVariance);
}

void Ekf::reset(lemlib::Pose pose, double positionVariance, double headingVariance) {
    state = {pose.x, pose.y, wrapRadians(pose.theta * degreesToRadians)};
    covariance = {};
    covariance[0][0] = positionVariance;
    covariance[1][1] = positionVariance;
    covariance[2][2] = headingVariance;
}

void Ekf::predict(double forwardDistance, double turnRadians, double positionProcessVariance, double headingProcessVariance) {
   const double midpointHeading = state[2] + turnRadians / 2.0;
   const double sinHeading = std::sin(midpointHeading);
   const double cosHeading = std::cos(midpointHeading);

   state[0] += forwardDistance * cosHeading;
   state[1] += forwardDistance * sinHeading;
   state[2] = wrapRadians(state[2] + turnRadians);
}

   const Matrix3 jacobian = {{{1.0, 0.0, -forwardDistance * sinHeading},
                              {0.0, 1.0, forwardDistance * cosHeading},
                              {0.0, 0.0, 1.0}}};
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

