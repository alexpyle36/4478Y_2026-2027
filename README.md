# 4478Y VEX V5 Robot Code

This repository contains the C++ control software for the 4478Y VEX V5 robot. It is a PROS project targeting V5 and uses LemLib for chassis control and odometry. The project configuration lists PROS kernel 4.2.2, LemLib 0.5.6, and LVGL 9.2.0.

## Project status

The PROS autonomous callback currently calls `right3_4_match_auto()` directly. There is no active autonomous selector in `competition_initialize()`, and the `autonRoute()` dispatcher is not called by the competition callback.

The right-side routine currently runs its preload and one matchload scoring cycle. The code for its next cycle is commented out. Other autonomous routines are present, but their presence in the source does not mean they are selected or field-tested:

| Routine | Current state in source |
| --- | --- |
| `right3_4_match_auto()` | Called directly from `autonomous()`; later route code is commented out. |
| `left3_4_match_auto()` | Implemented; its source comment says it has not been tested on the robot. |
| `three_pin_match_auto(quadrant)` | Implements quadrant-dependent three-pin paths; available through `autonRoute()`. |
| `seven_pin_skills_auto()` | Runs the three-pin route followed by additional scoring actions. |
| `AWPAuton(quadrant)` | Partial active sequence; later route code is commented out. |
| `four_pin_auto(quadrant)` | Currently sets an initial pose but does not run a driving or scoring cycle. |

`autonRoute()` can dispatch the named strategies, but it is not wired into the current competition callback.

## Competition behavior

### Initialization

The PROS `initialize()` callback calls `initialize_fn()`, which initializes the LCD, configures the drive motors, calibrates the LemLib chassis, and waits for the IMU calibration to finish. It then starts a display task, opens the claw, zeros the cascade lift encoder position, and sets the drivetrain brake mode to hold.

The display task reports chassis heading and, depending on competition mode, pose or subsystem temperature status.

### Autonomous

When autonomous mode starts, the callback marks autonomous as active and calls `right3_4_match_auto()`. It does not call `autonRoute()` or choose a route based on alliance or field quadrant.

### Driver control

`opcontrol()` starts a background task for mechanism buttons and continuously reads the left and right Y-axis sticks for tank drive.

| Controller input | Action |
| --- | --- |
| Left Y / Right Y | Tank-drive left and right sides |
| B | Toggle the claw open or closed |
| R1 | Raise the cascade while held |
| L1 | Lower the cascade while held |
| Both or neither R1/L1 | Brake the cascade |
| X | Close both `pullToggle` and `toggleLock` |
| L2 | Close `pullToggle` and open `toggleLock` |
| R2 | Close `toggleLock` and open `pullToggle` |

The X, L2, and R2 actions use new-press detection. If more than one of those buttons is newly pressed in the same polling cycle, no toggle action is selected.

## Hardware configuration

Port assignments below are taken from the device constructors in `src/devices/devices.cpp`. Negative motor ports indicate reversed motor direction in the PROS configuration.

| Device | Smart port / ADI port | Configuration |
| --- | --- | --- |
| Left drivetrain motors | 11, 12 | Both reversed; blue gearset |
| Right drivetrain motors | 19, 20 | Blue gearset |
| Cascade lift motors | 1, 2, 9, 10 | Ports 2 and 10 reversed; green gearset |
| IMU | 15 | Chassis inertial sensor |
| Horizontal rotation sensor | 5 | LemLib tracking wheel |
| Front distance sensor | 13 | Distance sensor |
| Right distance sensor | 14 | Distance sensor |
| Back distance sensor | 16 | Distance sensor |
| Left distance sensor | 17 | Distance sensor |
| Claw pneumatic output | A | Three-wire ADI output |
| Toggle-lock pneumatic output | B | Three-wire ADI output |
| Pull-toggle pneumatic output | C | Three-wire ADI output |

The drivetrain configuration uses an 11.5-inch track width, a LemLib `NEW_275` wheel, and a 450 RPM drivetrain setting.

## Build

A PROS V5-compatible toolchain is required. The repository's Makefile sets `quick` as the default target:

```sh
make
```

This is equivalent to:

```sh
make quick
```

The `all` target cleans generated build output before building:

```sh
make all
```

The checked-in Makefiles do not specify an upload command. Use the team's configured PROS deployment workflow for uploading to a V5 brain.

## Calibration and testing notes

- The cascade spool diameter in `src/devices/cascade.cpp` is set to `1.0` inch as a photo-based estimate. The source comments say to measure the screw-based spool and calibrate lift travel before relying on height targets.
- The left-side 3/4 route is explicitly marked untested in its source comments. Other routes should also be validated on the robot before competition use; this README does not claim they have been tested.
- Verify that the physical robot's wiring matches the port table before running or changing hardware-control code.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/competition/` | PROS competition callbacks, driver controls, initialization, and autonomous routes |
| `src/devices/` | Hardware instances and device/subsystem implementations |
| `src/localization/` | Localization-related code |
| `src/misc/` | Motion-control, PID, math, and helper implementations |
| `include/4478Y/` | Project headers organized by subsystem |
| `include/lemlib/`, `include/liblvgl/`, `include/pros/` | Library and PROS headers |
| `firmware/` | Bundled static libraries, linker scripts, and firmware build support |
| `Makefile`, `common.mk`, `project.pros` | Project build and PROS configuration |
