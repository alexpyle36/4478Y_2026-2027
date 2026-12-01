#pragma once
#include "pros/motor_group.hpp"
#include <cstdint>

using namespace pros;

class Drivetrain {
    public:
        explicit Drivetrain(pros::MotorGroup& leftMotors, 
                            pros::MotorGroup& rightMotors, 
                            float wheelDiameter, 
                            float rpm);

    private:
        pros::MotorGroup leftM;
        pros::MotorGroup rightM;
};

struct driveParams {
	std::uint32_t timeout = 999999;
	int maxSpeed = 600;
};

struct turnParams {
	int timeout = 999999;
	int maxSpeed = 600;
};

class Chassis {
    public: 
        Chassis(Drivetrain drivetrain);

        void drive(const float target, const driveParams params = {});

        void turnTo(const float targetHeading, const turnParams params = {});

        void coordinateTracking();

    private:
        Drivetrain drivemotors;

        
};