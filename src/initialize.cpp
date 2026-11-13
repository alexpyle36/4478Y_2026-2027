// TEAM: Startup and debug dashboard.
// This file prepares the robot for use and starts the live telemetry that helps
// operators and programmers monitor the robot during testing.
// TECH: It includes sensor calibration, task startup, and LCD/console output for
// debugging motion, temperature, and pose-related behavior.
#include "devices.hpp" // IWYU pragma: keep

using namespace pros;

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
        if (left_mg.is_over_temp(0) >= 50 || left_mg.is_over_temp(1) >= 50 || right_mg.is_over_temp(0) >= 50 || right_mg.is_over_temp(1) >= 50) {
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
        else master.print(2, 0, "Cascade: %f", cascade.getHeight()); //master.print(2, 0, "X: %.2f, Y: %.2f, θ: %.2f", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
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

bool on = true;

void pidErrorDisp(double expectedTheta, double expectedDist) {
    expectedHeading = expectedTheta;
    expectedDistance = expectedDist;
    if (!on) {
        pidErrorDisp_task.resume();
        on = !on;
    } else {
        pidErrorDisp_task.suspend();
        on = !on;
    }
}

void pidErrorDisp() {
    if (!on) {
        pidErrorDisp_task.resume();
        on = !on;
    } else {
        pidErrorDisp_task.suspend();
        on = !on;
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