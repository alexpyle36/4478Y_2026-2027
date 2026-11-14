#pragma once

// Hardware declarations for the robot's core subsystems.
// These objects are used by drive code, autonomous routines, sensing, and
// feedback/debug tasks throughout the project.
#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "autonroutes.hpp" // IWYU pragma: keep
#include "devices.hpp" // IWYU pragma: keep
#include "drivercontrol.hpp" // IWYU pragma: keep
#include "ekf.hpp" // IWYU pragma: keep
#include "math.hpp" // IWYU pragma: keep
#include "initialize.hpp" // IWYU pragma: keep
#include "mcl.hpp" // IWYU pragma: keep
#include "more.hpp" // IWYU pragma: keep
#include "pid.hpp" // IWYU pragma: keep
#include "math.hpp" // IWYU pragma: keep
#include <algorithm> // IWYU pragma: keep
#include <cmath> // IWYU pragma: keep
#include <vector> // IWYU pragma: keep
#include <random> // IWYU pragma: keep
#include <array> // IWYU pragma: keep
#include <cstddef> // IWYU pragma: keep

extern const double pinHeight;

enum class Goal {
    ALLIANCE,
    NEUTRAL,
    CENTER
};

struct scoreParams {
    int maxspeed = -1;
    bool inHalfPins = false;
    Goal goalType = Goal::ALLIANCE;
};

struct moveParams {
    int maxspeed = -1; // Use the cascade's maximum speed.
    bool up = true;
};

class Cascade {
    public:
        explicit Cascade(pros::AbstractMotor& motorgroup);

        void score(double height, int timeout, scoreParams params = {});
        
        void setZeroPos(double inches = 0.0);

        void move(moveParams params = {});

        void brake();

        double getHeight();

        int maxMotorSpeed();

        bool isOverheated();

    private:
        pros::MotorGroup motors;

        static const int startingHeight;

        static const int inchesToDegrees(double inches);

        static const double degreesToInches(double deg);

        static const double perimeter;

        void pid(double target, int maxSpeed, int timeout);
};



class Claw{
    public:
        explicit Claw(pros::adi::DigitalOut& pnuematic);

        enum clawState {
            CLOSED = false,
            OPEN = true
        };

        void setClaw(clawState state);

        clawState getState();
    private:
        pros::adi::DigitalOut piston;
        clawState currentClawState = CLOSED;
        
};



class DistanceSensors {
    public:
        enum class Dist {
            FRONT,
            RIGHT,
            BACK,
            LEFT
        };

        explicit DistanceSensors(pros::Distance& f, pros::Distance& r, pros::Distance& b, pros::Distance& l);

        void findObject_fn();

        void turnToFind(float aproxTheta, Dist side);

        lemlib::Pose rayCasting(const lemlib::Pose& distPose, bool ignoreError = false);
    private:
        pros::Distance front;
        pros::Distance right;
        pros::Distance back;
        pros::Distance left;
        Dist dir = Dist::FRONT;
        bool objectDetected = false;
};

extern pros::Controller master;
extern pros::MotorGroup left_mg;
extern pros::MotorGroup right_mg;
extern Cascade cascade;
extern Claw claw;
extern pros::Imu imu;
extern DistanceSensors distanceSensors;
extern lemlib::Chassis chassis;