#include "main.h" // IWYU pragma: keep
#include "4478Y/devices/devices.hpp"
#include "4478Y/devices/distance.hpp"

/**
 * @brief Bind each logical sensor direction to its physical distance sensor.
 * @param f Front-facing sensor.
 * @param r Right-facing sensor.
 * @param b Back-facing sensor.
 * @param l Left-facing sensor.
 */
DistanceSensors::DistanceSensors(pros::Distance& f, pros::Distance& r, pros::Distance& b, pros::Distance& l)
	: front(f), right(r), back(b), left(l) {}

/**
 * @brief Poll the selected sensor while the chassis is moving.
 *
 * Motion is canceled when an object-size reading enters the accepted range;
 * otherwise polling ends when chassis motion stops.
 */
void DistanceSensors::findObject_fn() {
	while (true) {
		if (!chassis.isInMotion()) break;
		if (dir == Dist::FRONT) {
			if (front.get_object_size() > 100 && front.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::RIGHT) {
			if (right.get_object_size() > 100 && right.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::BACK) {
			if (back.get_object_size() > 100 && back.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		if (dir == Dist::LEFT) {
			if (left.get_object_size() > 100 && left.get_object_size() < 200) {
				chassis.cancelMotion();
				objectDetected = true;
				break;
			}
			else {
				objectDetected = false;
			}
		}
		pros::delay(20);
	}
}

/**
 * @brief Search for an object by checking the sensor at nearby headings.
 * @param aproxTheta Nominal heading around which to sweep, in degrees.
 * @param side Sensor direction to poll during the sweep.
 */
void DistanceSensors::turnToFind(const float aproxTheta, const Dist side) {
	dir = side;
	chassis.turnToHeading(aproxTheta - 15, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta + 15, 500);
	findObject_fn();
	chassis.turnToHeading(aproxTheta, 500);
	findObject_fn();
	chassis.waitUntilDone();
	objectDetected = false;
}