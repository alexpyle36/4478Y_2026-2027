/**
 * @file initialize.cpp
 * @brief Startup sequence and operator-facing telemetry tasks.
 */
#include "main.h"  // IWYU pragma: keep
#include "4478Y/competition/autonRoutes.hpp"
#include "4478Y/competition/initialize.hpp"
#include "4478Y/devices/devices.hpp"
#include "4478Y/misc/math.hpp"

using namespace pros;

/** Temperature threshold used to flag overheated subsystems. */
const int maxTemp = 50;

/**
 * @brief Report chassis heading, pose, and subsystem temperatures.
 *
 * Runs continuously as a background task. Autonomous mode suppresses the
 * temperature status text so it does not overwrite the pose display.
 */
void mainDisp_fn() {
    float theta;
    while (true) {
        int overheated = 0;
        theta = chassis.getPose().theta;
        theta = wrapDegrees(theta);
        lcd::print(1, "Theta: %.2f", theta);
        if (cascade.isOverheated()) {
            overheated += 1;
        }
        // is_over_temp() returns a bool, so comparing it to maxTemp (50)
        // was always false. use get_temperature() for the actual reading.
        if (left_mg.get_temperature(0) >= maxTemp || left_mg.get_temperature(1) >= maxTemp || right_mg.get_temperature(0) >= maxTemp || right_mg.get_temperature(1) >= maxTemp) {
            overheated += 2;
        }
        if (!autonIsRuning) {
            master.print(2, 0, "C: %.3f", cascade.getHeightAll(false));
            /*switch (overheated) {
                case 0:
                    master.print(2, 0, "Heated: None   ");
                    break;
                case 1:
                    master.print(2, 0, "Heated: Cascade");
                    break;
                case 2:
                    master.print(2, 0, "Heated: Drive  ");
                    break;
                case 3:
                    master.print(2, 0, "Heated: All    ");
                    break;
            }*/
        }
        else if (expectedHeading == 0 && expectedDistance == 0) master.print(2, 0, "θ: %.3f", chassis.getPose().theta);
        delay(100);
    }
}

/** Setpoints consumed by the PID tuning telemetry task; zero disables a readout. */
double expectedHeading = 0;
double expectedDistance = 0;

/** Continuously display current heading and distance against tuning setpoints. */
void pidErrorDisp_fn() {
    while (true) {
        if (expectedHeading != 0) master.print(2, 0, "Theta Error: %.2f", chassis.getPose().theta - expectedHeading);
        if (expectedDistance != 0) master.print(2, 0, "Dist: %.2f", chassis.getPose().y);
        delay(100);
    }
}

/**
 * @brief Initialize the LCD, calibrate the chassis, and configure startup devices.
 *
 * Starts the telemetry task after display and chassis initialization.
 */
void initialize_fn() {
    lcd::initialize();
    left_mg.set_gearing_all(pros::MotorGearset::blue);
    right_mg.set_gearing_all(pros::MotorGearset::blue);
    leftF.set_gearing(pros::MotorGearset::blue);
    leftB.set_gearing(pros::MotorGearset::blue);
    rightF.set_gearing(pros::MotorGearset::blue);
    rightB.set_gearing(pros::MotorGearset::blue);
    chassis.calibrate();
    while (imu.is_calibrating()) {
        delay(20);
        master.rumble(".-.-");
    }
    Task mainDisp(mainDisp_fn);
    claw.setState(Pneumatic::OPEN);
    cascade.setZeroPos(0);
    left_mg.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_mg.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);   
}