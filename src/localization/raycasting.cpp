#include "4478Y/api.hpp" // IWYU pragma: keep
#include <sys/_intsup.h>

/**
 * @brief Estimate chassis pose from distance readings and field geometry.
 * @param distPose Fallback pose returned when the estimate fails validation.
 * @param ignoreError Bypass comparison with the current odometry estimate.
 * @return Sensor-derived pose when valid, otherwise `distPose`.
 */
lemlib::Pose DistanceSensors::rayCasting(const lemlib::Pose& distPose, const bool ignoreError) {
	// Field and sensor offsets are currently calibration constants.
	const double C = 3568.7;

	const double fHorOffset = 1; // temp
	const double rHorOffset = 2; // temp
	const double bHorOffset = 3; // temp
	const double lHorOffset = 4; // temp
	const double fVertOffset = 1; // temp
	const double rVertOffset = 2; // temp
	const double bVertOffset = 3; // temp
	const double lVertOffset = 4; // temp

	unsigned int frontWall;
	int rightSideOfWall;

	const double fDist = front.get_distance();
	const double rDist = right.get_distance();
	const double bDist = back.get_distance();
	const double lDist = left.get_distance();

	double A;
	double B;

	double distX;
	double distY;

	const double maxLinearError = 5;
	const double maxThetaError = 5;

	// Classify the nearest wall from the current chassis heading.
	if (chassis.getPose().theta >= 225 && chassis.getPose().theta < 315) frontWall = 4;
	else if (chassis.getPose().theta >= 135 && chassis.getPose().theta < 225) frontWall = 3;
	else if (chassis.getPose().theta >= 45 && chassis.getPose().theta < 135) frontWall = 2;
	else frontWall = 1;

	switch (frontWall) {
		case 1:
			A = fDist + bDist + fVertOffset + bVertOffset;
			B = fHorOffset + bHorOffset;
			if (chassis.getPose().theta < 45) rightSideOfWall = 1;
			else rightSideOfWall = -1;
			break;
		case 2:
			A = rDist + lDist + rVertOffset + lVertOffset;
			B = rHorOffset + lHorOffset;
			if (chassis.getPose().theta < 90) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
		case 3:
			A = bDist + fDist + bVertOffset + fVertOffset;
			B = bHorOffset + fHorOffset;
			if (chassis.getPose().theta < 180) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
		case 4:
			A = lDist + rDist + lVertOffset + rVertOffset;
			B = lHorOffset + rHorOffset;
			if (chassis.getPose().theta < 270) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
	}

	// Solve the sensor-to-wall geometry for a candidate heading and position.
	const double alpha = std::atan2(B, A);
	const double R = std::sqrt(std::pow(A, 2) + std::pow(B, 2));
	const double distTheta = lemlib::radToDeg(alpha + (rightSideOfWall * std::acos(C / R)));
	switch (frontWall) {
		case 1:
			distX = ((((C / 2) - (rDist + rVertOffset) * std::cos(distTheta))
					+ ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta)))
					/ 2) / MMTOIN;
			distY = ((((C / 2) - (fDist + fVertOffset) * std::cos(distTheta))
					+ ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta)))
					 / 2) / MMTOIN;
			break;
		case 2:
			distX = ((((C / 2) - (fDist + fVertOffset) * std::cos(distTheta))
			+ ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta)))
			 / 2) / MMTOIN;
			distY = ((((C / 2) - (lDist + rVertOffset) * std::cos(distTheta))
			+ ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta)))
			 / 2) / MMTOIN;
			break;
		case 3:
			distX = ((((C / 2) - (lDist + rVertOffset) * std::cos(distTheta))
			+ ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta)))
			/ 2) / MMTOIN;
			distY = ((((C / 2) - (bDist + bVertOffset) * std::cos(distTheta))
			+ ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta)))
			/ 2) / MMTOIN;
			break;
		case 4:
			distX = ((((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) 
			+ ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta)))
			/ 2) / MMTOIN;
			distY = ((((C / 2) - (rDist + rVertOffset) * std::cos(distTheta))
			+ ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) 
			/ 2) / MMTOIN;
			break;
	}

	// Reject estimates that disagree substantially with the odometry pose.
	const double xError = distX - chassis.getPose().x;
	const double yError = distY - chassis.getPose().y;
	const double linearError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
	const double thetaError = lemlib::angleError(chassis.getPose().theta,
												 distTheta, 
												 false);
	if (ignoreError || 
		(std::abs(linearError) < maxLinearError && 
		std::abs(thetaError) < maxThetaError)) {
			return lemlib::Pose(distX, distY, distTheta);
		}
	else return distPose;
}