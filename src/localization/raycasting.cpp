#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"
#include "4478Y/devices/distance.hpp"
#include "4478Y/misc/math.hpp"
#include <cmath>
#include <cstdint>

/**
 * @brief Estimate chassis pose from distance readings and field geometry.
 * @param distPose Fallback pose returned when the estimate fails validation.
 * @param ignoreError Bypass comparison with the current odometry estimate.
 * @return Sensor-derived pose when valid, otherwise `distPose`.
 */

constexpr float FIELD_LENGTH = 3568.7;

enum class Wall : std::uint8_t {
	North = 1,
	East = 2,
	South = 3,
	West = 4	
};

constexpr float fHorOffset = 1; // temp
	constexpr float rHorOffset = 2; // temp
	constexpr float bHorOffset = 3; // temp
	constexpr float lHorOffset = 4; // temp
	constexpr float fVertOffset = 1; // temp
	constexpr float rVertOffset = 2; // temp
	constexpr float bVertOffset = 3; // temp
	constexpr float lVertOffset = 4; // temp

lemlib::Pose DistanceSensors::rayCasting(const lemlib::Pose& distPose, const bool ignoreError) {
	// Field and sensor offsets are currently calibration constants.
	Wall frontWall;
	int rightSideOfWall;

	const float fDist = front.get_distance();
	const float rDist = right.get_distance();
	const float bDist = back.get_distance();
	const float lDist = left.get_distance();

	float A;
	float B;

	float distX;
	float distY;

	const float maxLinearError = 5;
	const float maxThetaError = 5;

	// Classify the nearest wall from the current chassis heading.
	if (chassis.getPose().theta >= 225 && chassis.getPose().theta < 315) frontWall = Wall::West;
	else if (chassis.getPose().theta >= 135 && chassis.getPose().theta < 225) frontWall = Wall::South;
	else if (chassis.getPose().theta >= 45 && chassis.getPose().theta < 135) frontWall = Wall::East;
	else frontWall = Wall::North;

	switch (frontWall) {
		case Wall::North:
			A = fDist + bDist + fVertOffset + bVertOffset;
			B = fHorOffset + bHorOffset;
			if (chassis.getPose().theta < 45) rightSideOfWall = 1;
			else rightSideOfWall = -1;
			break;
		case Wall::East:
			A = rDist + lDist + rVertOffset + lVertOffset;
			B = rHorOffset + lHorOffset;
			if (chassis.getPose().theta < 90) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
		case Wall::South:
			A = bDist + fDist + bVertOffset + fVertOffset;
			B = bHorOffset + fHorOffset;
			if (chassis.getPose().theta < 180) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
		case Wall::West:
			A = lDist + rDist + lVertOffset + rVertOffset;
			B = lHorOffset + rHorOffset;
			if (chassis.getPose().theta < 270) rightSideOfWall = -1;
			else rightSideOfWall = 1;
			break;
	}

	// Solve the sensor-to-wall geometry for a candidate heading and position.
	const float alpha = std::atan2(B, A);
	const float R = std::sqrt(std::pow(A, 2) + std::pow(B, 2));
	const float distTheta = lemlib::radToDeg(alpha + (rightSideOfWall * std::acos(FIELD_LENGTH / R)));
	switch (frontWall) {
		case Wall::North:
			distX = ((((FIELD_LENGTH / 2) - (rDist + rVertOffset) * std::cos(distTheta))
					+ ((FIELD_LENGTH / -2) + (lDist + lVertOffset) * std::cos(distTheta)))
					/ 2) / MM_TO_IN;
			distY = ((((FIELD_LENGTH / 2) - (fDist + fVertOffset) * std::cos(distTheta))
					+ ((FIELD_LENGTH / -2) + (bDist + bVertOffset) * std::cos(distTheta)))
					 / 2) / MM_TO_IN;
			break;
		case Wall::East:
			distX = ((((FIELD_LENGTH / 2) - (fDist + fVertOffset) * std::cos(distTheta))
			+ ((FIELD_LENGTH / -2) + (bDist + bVertOffset) * std::cos(distTheta)))
			 / 2) / MM_TO_IN;
			distY = ((((FIELD_LENGTH / 2) - (lDist + rVertOffset) * std::cos(distTheta))
			+ ((FIELD_LENGTH / -2) + (rDist + rVertOffset) * std::cos(distTheta)))
			 / 2) / MM_TO_IN;
			break;
		case Wall::South:
			distX = ((((FIELD_LENGTH / 2) - (lDist + rVertOffset) * std::cos(distTheta))
			+ ((FIELD_LENGTH / -2) + (rDist + rVertOffset) * std::cos(distTheta)))
			/ 2) / MM_TO_IN;
			distY = ((((FIELD_LENGTH / 2) - (bDist + bVertOffset) * std::cos(distTheta))
			+ ((FIELD_LENGTH / -2) + (fDist + fVertOffset) * std::cos(distTheta)))
			/ 2) / MM_TO_IN;
			break;
		case Wall::West:
			distX = ((((FIELD_LENGTH / 2) - (bDist + bVertOffset) * std::cos(distTheta)) 
			+ ((FIELD_LENGTH / -2) + (fDist + fVertOffset) * std::cos(distTheta)))
			/ 2) / MM_TO_IN;
			distY = ((((FIELD_LENGTH / 2) - (rDist + rVertOffset) * std::cos(distTheta))
			+ ((FIELD_LENGTH / -2) + (lDist + lVertOffset) * std::cos(distTheta))) 
			/ 2) / MM_TO_IN;
			break;
	}

	// Reject estimates that disagree substantially with the odometry pose.
	const float xError = distX - chassis.getPose().x;
	const float yError = distY - chassis.getPose().y;
	const float linearError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
	const float thetaError = lemlib::angleError(chassis.getPose().theta,
												 distTheta, 
												 false);
	if (ignoreError || 
		(std::abs(linearError) < maxLinearError && 
		std::abs(thetaError) < maxThetaError)) {
			return lemlib::Pose(distX, distY, distTheta);
	}
	else return distPose;
}