// TEAM: Distance sensing and object search behavior.
// These routines let the robot detect nearby objects and use range sensor data to
// estimate position or confirm a target is present before a motion decision.
// TECH: This file reads the front/right/back/left distance sensors and performs
// simple geometric checks and pose updates based on sensor measurements.
#include "devices.hpp" 
#include "lemlib/pose.hpp"

using namespace pros;

bool objectDetected = false;
Dist dir;

// Polls the selected distance sensor until the robot sees an object in range.
// This effectively turns the sensor into a simple detection trigger for turning
// and field-feature alignment routines. It is a basic object-search loop used
// before aiming a motion toward a target.
void findObject_fn() {
	while (true) {
		if (dir == Dist::FRONT) {
			if (front_sensor.get_object_size() > 100 && front_sensor.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::RIGHT) {
			if (right_sensor.get_object_size() > 100 && right_sensor.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::BACK) {
			if (back_sensor.get_object_size() > 100 && back_sensor.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::LEFT) {
			if (left_sensor.get_object_size() > 100 && left_sensor.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		delay(20);
	}
}

Task findObject(findObject_fn);

// Rotates the robot through a small window around the target heading while
// checking for an object. This is useful for a sensor sweep that narrows down an
// object's direction before moving toward it.
// In practical terms, this is a "scan then commit" behavior: turn a bit,
// look for the object, and only continue once the robot has a reliable estimate.
void turnToFind(float aproxTheta, Dist side) {
	dir = side;
	findObject.resume();
	chassis.turnToHeading(aproxTheta - 15, 2000);
	chassis.turnToHeading(aproxTheta, 2000);
	chassis.turnToHeading(aproxTheta + 15, 2000);
	chassis.turnToHeading(aproxTheta, 2000);
	findObject.suspend();
	objectDetected = false;
}

// Estimates the robot's pose using the distance sensors and current chassis
// state. This function tries to reject bad readings by checking whether the
// calculated position is close enough to the current estimate.
// This is a sanity check layer: if the sensor-based pose would drift wildly from
// the current one, we ignore it rather than corrupting the robot's state.
lemlib::Pose rayCasting(lemlib::Pose distPose) {
    // Variables

    const double C = 3568.7;

    const double fHorOffset = 1; // temp
    const double rHorOffset = 2; // temp
    const double bHorOffset = 3; // temp
    const double lHorOffset = 4; // temp
    const double fVertOffset = 1; // temp
    const double rVertOffset = 2; // temp
    const double bVertOffset = 3; // temp
    const double lVertOffset = 4; // temp

    int frontWall;
    int rightSideOfWall;

    double fDist = front_sensor.get_distance();
    double rDist = right_sensor.get_distance();
    double bDist = back_sensor.get_distance();
    double lDist = left_sensor.get_distance();

    double A;
    double B;

    double alpha;
    double R;
    double distTheta;
    double distX;
    double distY;

    const double maxLinearError = 5;
    const double maxThetaError = 5;

    double xError;
    double yError;
    double linearError;
    double thetaError;

    // Control structs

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

    // Math

    alpha = std::atan2(B, A);
    R = std::sqrt(std::pow(A, 2) + std::pow(B, 2));
    distTheta = alpha + (rightSideOfWall * std::acos(C / R));
    switch (frontWall) {
        case 1:
            distX = (((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 2:
            distX = (((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 3:
            distX = (((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 4:
            distX = (((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2;
            break;
    }

    // Conversions

    distTheta = 180 * distTheta / M_PI;
    distX /= 25.4;
    distY /= 25.4;

    // Sanity check

    xError = distX - chassis.getPose().x;
    yError = distY - chassis.getPose().y;
    linearError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
    thetaError = lemlib::angleError(chassis.getPose().theta, distTheta, false);
    if (std::abs(linearError) < maxLinearError && std::abs(thetaError) < maxThetaError) distPose = lemlib::Pose(distX, distY, distTheta);
    
    // Return

    return distPose;
}

lemlib::Pose rayCasting(float x, float y, float theta) {
    // Variables
    lemlib::Pose distPose(x, y, theta);

    const double C = 3568.7;

    const double fHorOffset = 1; // temp
    const double rHorOffset = 2; // temp
    const double bHorOffset = 3; // temp
    const double lHorOffset = 4; // temp
    const double fVertOffset = 1; // temp
    const double rVertOffset = 2; // temp
    const double bVertOffset = 3; // temp
    const double lVertOffset = 4; // temp

    int frontWall;
    int rightSideOfWall;

    double fDist = front_sensor.get_distance();
    double rDist = right_sensor.get_distance();
    double bDist = back_sensor.get_distance();
    double lDist = left_sensor.get_distance();

    double A;
    double B;

    double alpha;
    double R;
    double distTheta;
    double distX;
    double distY;

    const double maxLinearError = 5;
    const double maxThetaError = 5;

    double xError;
    double yError;
    double linearError;
    double thetaError;

    // Control structs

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

    // Math

    alpha = std::atan2(B, A);
    R = std::sqrt(std::pow(A, 2) + std::pow(B, 2));
    distTheta = alpha + (rightSideOfWall * std::acos(C / R));
    switch (frontWall) {
        case 1:
            distX = (((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 2:
            distX = (((C / 2) - (fDist + fVertOffset) * std::cos(distTheta)) + ((C / -2) + (bDist + bVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 3:
            distX = (((C / 2) - (lDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (rDist + rVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2;
            break;
        case 4:
            distX = (((C / 2) - (bDist + bVertOffset) * std::cos(distTheta)) + ((C / -2) + (fDist + fVertOffset) * std::cos(distTheta))) / 2;
            distY = (((C / 2) - (rDist + rVertOffset) * std::cos(distTheta)) + ((C / -2) + (lDist + lVertOffset) * std::cos(distTheta))) / 2;
            break;
    }

    // Conversions

    distTheta = 180 * distTheta / M_PI;
    distX /= 25.4;
    distY /= 25.4;

    // Sanity check

    xError = distX - chassis.getPose().x;
    yError = distY - chassis.getPose().y;
    linearError = std::sqrt(std::pow(xError, 2) + std::pow(yError, 2));
    thetaError = lemlib::angleError(chassis.getPose().theta, distTheta, false);
    if (std::abs(linearError) < maxLinearError && std::abs(thetaError) < maxThetaError) distPose = lemlib::Pose(distX, distY, distTheta);
    
    // Return

    return distPose;
}