# Performance and Runtime Reliability Review

**Reviewed revision:** `addadc065d19109ab5a74cceddf9dec742284130`
**Scope:** Static review of active robot code in `src/` and relevant project headers in `include/4478Y/`.
**Excluded:** The `left3_4` autonomous routine and left-route-specific findings.
**Validation:** No build, timing benchmark, or on-robot test was performed. Findings distinguish confirmed source behavior from unmeasured runtime impact.

## Findings

### 1. High — Cascade commands share mutable state across asynchronous tasks

**Evidence:** `src/devices/cascade.cpp:62-86,116-120,132-135,178-191`; `include/4478Y/devices/cascade.hpp:89-98`.

`score()` writes `pidTarget`, `pidMaxSpeed`, and `pidTimeout`, then starts a PID task by default. An active PID loop reads these values while also consulting and writing the shared `isActive` flag. A new score request can therefore change the target/settings of an in-progress move, and simultaneous tasks can race on the same state and motors. The source establishes the unsynchronized access; match-time frequency and visible impact have not been measured.

**Recommendation:** Give a single persistent lift-control task ownership of the motors. Send it immutable commands through a synchronized queue or mailbox, with explicit wait, supersede, and cancel semantics.

**Validation needed:** On a safe test setup, issue overlapping score requests, cancellation, and manual lift input. Log accepted targets and motor-command ownership; verify that requests cannot silently retarget or interrupt one another.

### 2. High — Right autonomous route can hand the drivetrain between active controllers

**Evidence:** `src/competition/autonroutes.cpp:258-264`; `include/lemlib/chassis/chassis.hpp:654`.

The right-side route calls `chassis.moveToPose(...)` without the `async` argument, whose LemLib default is `true`. It then starts lift work and calls synchronous `drivePID(-17, ...)` without waiting for the LemLib motion to finish. Both controllers can consequently issue drivetrain commands at the same time. Whether the earlier motion normally finishes within the intervening work is unknown.

**Recommendation:** Make this controller handoff explicit: run `moveToPose` synchronously, or wait for its completion before starting `drivePID`. Audit other active route boundaries for the same default-async assumption.

**Validation needed:** On a safely cleared field, log motion state and drivetrain commands across this transition. Confirm there is only one active drivetrain controller and the route reaches a repeatable pose.

### 3. Medium — Asynchronous drive task startup and replacement are not serialized

**Evidence:** `src/misc/motionControl.cpp:228-245,352-371`.

`drivePidRunning` becomes true inside the worker, after task creation. A second request can arrive before that update and proceed as though no worker exists. Replacement logic waits at most 500 ms, then may launch another task without confirming that the prior worker ended. The worker also resets the shared stop flag on startup, which can clear a newer stop request.

**Recommendation:** Serialize state transitions: mark a request active before launching it, prevent a late-starting worker from clearing a newer stop request, and wait for an explicit completion signal before replacement. A persistent motion task would avoid repeated task allocation and startup races.

**Validation needed:** Exercise back-to-back requests and stop/replacement requests during worker startup. Verify only one drivetrain worker is active and stop requests are not lost.

### 4. Medium — Fixed waits do not confirm right-route async moves have completed

**Evidence:** `src/competition/autonroutes.cpp:247-250,265-268`; `src/misc/motionControl.cpp:356-371`.

The right route waits 500 ms after selected asynchronous pushes before starting the next action. This delay is always paid, but it does not prove that the worker has finished: early completion wastes autonomous time, while a move lasting longer than 500 ms can overlap the next drivetrain command.

**Recommendation:** Expose a reliable completion signal and wait on it at sequential route boundaries. Keep fixed delays only where overlap is intentional and measured.

**Validation needed:** Measure push completion times under representative battery and field conditions, then verify the full route's timing and scoring after any handoff change.

### 5. Medium — Drive PID timing assumes a 20 ms interval despite variable work time

**Evidence:** `src/misc/motionControl.cpp:106,135,158,200,268,310,346`.

The drive PID loops perform sensor reads, calculations, and motor commands before a relative 20 ms delay. The synchronous loop also writes LCD telemetry on every iteration. Derivative calculations use the nominal 20 ms value rather than measured elapsed time, so actual sample periods may be longer or less consistent.

**Recommendation:** Measure loop intervals first. If jitter is material, throttle or move telemetry out of the control loop and evaluate fixed-period scheduling or elapsed-time-based derivatives. Retune and robot-test any control-loop timing changes.

**Validation needed:** Record iteration timestamps with telemetry enabled and disabled; compare interval distributions, settling time, overshoot, and timeout frequency.

### 6. Low/medium — Cascade feedback creates a vector in each control iteration

**Evidence:** `src/devices/cascade.cpp:70,150-156`; `include/pros/motor_group.hpp:918`.

The lift PID loop calls `getHeightAll()` every iteration, and that function iterates over `motors.get_position_all()`, which returns a `std::vector<double>` by value. This can add repeated allocation/copy work to a nominal 10 ms control loop. Its effect on jitter or memory pressure is not measured.

**Recommendation:** If timing measurements show a cost, calculate the same average from a fixed number of scalar motor reads or fixed-size storage.

**Validation needed:** Compare measured height values and iteration-time distributions before and after any change; retain it only if the readings remain equivalent and timing improves.

## Areas not identified as current hotspots

The localization and distance-search helpers have no active call sites in the competition path found during this review. Their existence alone does not establish a runtime cost; profile them if they are enabled later.

## Highest-value next work

1. Establish single-owner cascade command handling.
2. Serialize drivetrain controller handoffs, starting with the right-route `moveToPose` → `drivePID` transition.
3. Measure controller loop timing before changing PID scheduling or gains.

All three affect motor behavior or route timing and require controlled robot validation; this static review does not establish that any proposed change is safe for competition use.
