// TEAM: Startup and debug dashboard.
// This file prepares the robot for use and starts the live telemetry that helps
// operators and programmers monitor the robot during testing.
// TECH: It includes sensor calibration, task startup, and LCD/console output for
// debugging motion, temperature, and pose-related behavior.
#include "devices.hpp" // IWYU pragma: keep

using namespace pros;

const int maxTemp = 50;

// Prints live robot telemetry to the LCD display.
// This is mainly used during testing and debugging so the operator can see
// orientation, drivetrain motion, and motor health without a laptop.
// It acts like a compact dashboard for the robot while a match or test is
// running.
void mainDisp_fn() {
    int overheated = 0;
    float theta;
    while (true) {
        theta = chassis.getPose().theta;
        theta = wrapDegrees(theta);
        lcd::print(1, "Theta: %.2f", theta);
        if (cascade.isOverheated()) {
            overheated += 1;
        }
        if (left_mg.is_over_temp(0) >= maxTemp || left_mg.is_over_temp(1) >= maxTemp || right_mg.is_over_temp(0) >= maxTemp || right_mg.is_over_temp(1) >= maxTemp) {
            overheated += 2;
        }
        if (!autonIsRuning) {
                switch (overheated) {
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
            }
        }
        else if (!pidOn) master.print(2, 0, "X: %.2f, Y: %.2f, θ: %.2f", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
        delay(100);
    }
}

double expectedHeading = 0;
double expectedDistance = 0;

// Debug output for tracking position/heading error during tuning.
// This is useful when verifying that the motor controllers are moving the robot
// toward the expected target and not drifting off course. During testing, this
// is the quickest way to see whether the robot is tracking the desired target or
// correcting in the wrong direction.
void pidErrorDisp_fn() {
    while (true) {
        if (expectedHeading != 0) master.print(2, 0, "Theta Error: %.2f", chassis.getPose().theta - expectedHeading);
        if (expectedDistance != 0) master.print(2, 0, "Dist: %.2f", chassis.getPose().y);
        delay(20);
    }
}

Task mainDisp(mainDisp_fn);
Task pidErrorDisp_task(pidErrorDisp_fn);

bool pidOn = true;

void pidErrorDisp(const double expectedTheta, const double expectedDist) {
    expectedHeading = expectedTheta;
    expectedDistance = expectedDist;
    if (!pidOn) {
        pidErrorDisp_task.resume();
        pidOn = !pidOn;
    } else {
        pidErrorDisp_task.suspend();
        pidOn = !pidOn;
    }
}

void pidErrorDisp() {
    if (!pidOn) {
        pidErrorDisp_task.resume();
        pidOn = !pidOn;
    } else {
        pidErrorDisp_task.suspend();
        pidOn = !pidOn;
    }
}

// Performs the robot's startup setup sequence.
// It initializes the display, pauses non-essential tasks, calibrates the chassis,
// and starts the main telemetry loop before enabling competition behaviors.
// This is the routine that turns a fresh robot into a test-ready robot.
void initialize_fn() {
    lcd::initialize();
    buttons.suspend();
    pidErrorDisp();
    chassis.calibrate(); // calibrate sensors
    mainDisp.resume();
    claw.setClaw(Claw::CLOSED);
    //distanceSensors.rayCasting(chassis.getPose(), true);
    //ekfStart(); // start the EKF
}