#pragma once
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep

/** Groups the four distance sensors and field-alignment helpers. */
class DistanceSensors {
    public:
        /** Identifies which sensor is used during an object scan. */
        enum class Dist {
            FRONT,
            RIGHT,
            BACK,
            LEFT
        };

        /** Bind the sensor wrapper to front, right, back, and left sensors. */
        explicit DistanceSensors(pros::Distance& f, pros::Distance& r, pros::Distance& b, pros::Distance& l);

        /** Poll the selected sensor until an object is detected or chassis motion ends. */
        void findObject_fn();

        /** Sweep around an approximate heading while checking the selected sensor. */
        void turnToFind(float aproxTheta, Dist side);

        /**
         * @brief Estimate pose from distance readings and the known field boundaries.
         * @param distPose Fallback pose returned when the estimate fails validation.
         * @param ignoreError Return the sensor estimate without comparing it to odometry.
         */
        lemlib::Pose rayCasting(const lemlib::Pose& distPose, bool ignoreError = false);
    private:
        pros::Distance front;
        pros::Distance right;
        pros::Distance back;
        pros::Distance left;
        Dist dir = Dist::FRONT;
        bool objectDetected = false;
};