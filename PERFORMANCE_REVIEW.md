# Performance and Enhancement Review

**Reviewed snapshot:** `7d87aeb048f2b03036eee4a2978d5ff56576dab9`
**Scope:** Static review of the PROS/LemLib VEX V5 code under `src/`, `include/4478Y/`, and relevant library headers. No source code or robot behavior was changed.

This review identifies code-level risks and optimization candidates, not measured bottlenecks. No build, robot run, or timing benchmark was performed. Items marked as potential need runtime measurement before treating their impact as confirmed.

## Changes and fixes reflected in this review

The latest application-code change is `3182c14` (“fix post-pin-1 weird turn…”). There are no later source or build-configuration changes on `main`; subsequent commits added documentation. This review includes the `3182c14` fixes and does not list the fixed symptoms as open findings:

- The left 3/4 route now turns synchronously before its custom drive, correcting the reported turn/drive fight (`src/competition/autonroutes.cpp:191-193,209`).
- The left route now drives forward toward its staging point instead of using a negative drive distance that would travel the wrong direction (`src/competition/autonroutes.cpp:191-193`).
- Both 3/4 routes use 500 ms delays after async pushes before starting the next motion (`src/competition/autonroutes.cpp:185,205,220,250,268`). These waits address the earlier overlap symptom by allowing time for the push, but remain fixed-time heuristics; see finding 6.

These are source-level fixes only; no on-robot measurements or competition-run verification were available.

## Findings

### 1. High — Cascade commands share mutable state across asynchronous tasks

**Evidence:** `include/4478Y/devices/cascade.hpp:15-20,90-98`; `src/devices/cascade.cpp:62-85,96-122,132-135,178-191`; `src/competition/drivercontrol.cpp:62-65`.

`score()` writes `pidTarget`, `pidMaxSpeed`, and `pidTimeout`, then starts a task by default. An active `pid()` loop reads those same fields on every iteration. `isActive` is also a plain `bool` read and written by the task, `move()`, `waitUntilDone()`, and `cancelMotion()` without synchronization. If a new score request arrives while a previous one is running, the active move can adopt the new target/settings; concurrent accesses are a data race. A newly started task waits on `isActive`, but this does not protect the shared command fields. Manual lift input also waits in `move()` while the asynchronous task is active, delaying button handling.

**Impact:** Lift moves may change target unexpectedly or contend for lift motor commands. Extra waiting tasks and delayed manual input are possible. The source establishes the shared-state hazard; whether and how often the competition routes overlap commands has not been measured.

**Recommended enhancement:** Give one persistent lift-control task sole ownership of the lift motors. Send it an immutable command (target, speed, timeout, and cancel/supersede policy) through a synchronized mailbox or queue. Avoid creating a new controller task for every `score()` call.

**Verification:** On a safe test setup, issue two asynchronous score requests before the first completes, then test cancellation and manual input during a score. Log accepted targets and motor-command ownership; confirm the first request is either completed or explicitly cancelled, never silently retargeted, and manual input responds according to the chosen policy.

### 2. High — Active autonomous can hand the drivetrain between two controllers without waiting

**Evidence:** `src/competition/main.cpp:172-177`; `src/competition/autonroutes.cpp:258-264`; `include/lemlib/chassis/chassis.hpp:654`.

The active `autonomous()` callback calls `right3_4_match_auto()`. In that route, `chassis.moveToPose(...)` at line 258 omits the `async` argument; LemLib declares that argument with a default of `true`. After a 200 ms delay and lift command, the route calls synchronous `drivePID(-17, ...)` at line 263 without first waiting for the LemLib motion to finish. If the LemLib move is still active, both it and the custom PID routine can command the same drivetrain motors. The recent synchronous-turn fixes do not address this separate `moveToPose` handoff.

**Impact:** Potential conflicting motor outputs, inaccurate path tracking, and unpredictable route timing. The code permits overlap; whether the 3-inch move completes within the 200 ms delay on the robot is unknown.

**Recommended enhancement:** Make the intended sequencing explicit at this boundary: either run the LemLib move synchronously or wait for it to finish before starting `drivePID`. Audit other autonomous calls that rely on LemLib's default asynchronous behavior, preserving only overlaps that are intentional.

**Verification:** In a controlled field test, record chassis pose and motion state around this transition. Confirm there is only one drivetrain controller issuing commands at a time and that the route still reaches the intended loader-entry pose.

### 3. Medium — `drivePIDAsync()` does not fully serialize task startup and shutdown

**Evidence:** `src/misc/motionControl.cpp:228-245,356-376`.

`drivePidRunning` is set inside the worker, after the task has been created. A second request arriving before that assignment can observe `false` and proceed as though no worker exists. When stopping an active task, the caller waits at most 500 ms, then continues to allocate and launch another task without checking that the previous worker actually stopped. The worker also resets the shared stop flag when it starts.

**Impact:** Under rapid repeated requests or scheduling delays, a stop request could be cleared or two tasks could briefly command the drivetrain. This is a source-level scheduling risk; it was not reproduced dynamically.

**Recommended enhancement:** Serialize task state transitions under a single owner or mutex. Mark a request as active before launching the worker, do not clear a newer stop request from inside a late-starting worker, and wait for an explicit completion signal before launching a replacement. Consider a persistent motion task rather than allocating a task per request.

**Verification:** Exercise back-to-back requests, stop requests during startup, and replacement after the 500 ms wait while logging worker state and motor-command ownership. Confirm there is never more than one drivetrain controller active.

### 4. Medium — PID loop timing includes work time and synchronous LCD output

**Evidence:** `src/misc/motionControl.cpp:106,135,158,200,268,310,346,533`; `src/devices/cascade.cpp:62-86`; `src/misc/pid.cpp:25-38`.

The synchronous drive PID prints telemetry to the PROS LCD every iteration, then sleeps for 20 ms. Its derivative calculation divides by the nominal `pollingRate` of 20 ms. The asynchronous drive loop also sleeps 20 ms after doing its work, and the cascade PID sleeps 10 ms after its work. These are relative delays, so the actual loop interval is work time plus the requested delay; the LCD call adds work to the synchronous loop. `driveProfiled()` uses `delay_until`, but these PID loops do not. The separate `PID::update()` implementation accumulates integral and derivative terms per call without receiving elapsed time.

**Impact:** Actual sample periods may be longer or more variable than the value used by the derivative calculation, and frequent display updates may add avoidable work. The size of either effect is unmeasured; the gains may also be tuned around the current behavior.

**Recommended enhancement:** First measure loop intervals. Gate or throttle diagnostic output in a test build, then evaluate a fixed-period loop and/or derivative calculation based on measured elapsed time. Do not change loop timing or gains in competition code without retuning and robot validation.

**Verification:** Capture iteration timestamps with diagnostics enabled and disabled; compare median and tail loop intervals, settling time, overshoot, and timeout frequency on the robot.

### 5. Low/medium — The cascade feedback loop materializes a vector on every sample

**Evidence:** `src/devices/cascade.cpp:70,85-86,150-156`; `include/pros/motor_group.hpp:918`.

Each cascade PID iteration calls `getHeightAll()`, which iterates over `motors.get_position_all()`. The PROS API returns `std::vector<double>` by value, so the feedback loop materializes a temporary vector each sample (nominally 100 Hz, with processing time added to the 10 ms sleep). `isOverheated()` uses the same vector-returning pattern, but only in the slower display path.

**Impact:** Likely avoidable heap and copying work in a timing-sensitive loop. Its contribution to jitter or memory pressure has not been measured.

**Recommended enhancement:** If profiling shows measurable cost, read the configured motor positions into fixed scalar variables or fixed-size storage and compute the same average without constructing a vector.

**Verification:** Compare the old and new averaged position values over the lift travel range, then measure PID iteration-time distribution and heap activity while the lift is moving. Keep this change only if the measurements improve without changing height readings.

### 6. Low/medium — Fixed waits stand in for asynchronous motion completion

**Evidence:** `src/competition/autonroutes.cpp:181-185,202-205,218-220,247-250,265-268`; `src/misc/motionControl.cpp:356-376`.

The `3182c14` fix increased waits after selected `drivePIDAsync()` pushes to 500 ms before the next drivetrain action. This mitigates the previously reported overlap, but the delay does not confirm that the worker has finished. If a move finishes early, the remaining delay still consumes autonomous time; if it is active beyond 500 ms, the next action may overlap it. The source comments show that the waits are intentional, but actual completion times are not recorded.

**Impact:** The 500 ms route delay is certain; wasted time and an unreliable handoff are possible, but their magnitude and likelihood need on-robot timing data.

**Recommended enhancement:** Expose a reliable completion signal from the drive task and wait on that at sequential route boundaries, retaining overlap only where it is intentional.

**Verification:** Time each async move on the field and compare its completion time with the fixed delay. Validate the complete route and its scoring timing after changing any wait.

## Not currently a runtime hotspot

The source search found no active call sites for the EKF/MCL/localization pipeline or `DistanceSensors::turnToFind()`. Do not count these modules as current CPU hotspots without confirming they are started from another entry point. If `turnToFind()` is enabled later, review its behavior first: it launches default-asynchronous turns, polls while checking chassis motion, and unconditionally clears `objectDetected` before returning (`src/devices/distance.cpp:73-84`).

## Three highest-value enhancements

1. **Establish single-owner lift command handling.** This addresses the clearest shared-state and motor-ownership risk. It changes how overlapping requests are resolved, so it requires explicit command semantics and robot testing.
2. **Serialize drivetrain controller handoffs.** Start with the active right-side route's `moveToPose` → `drivePID` transition, then audit other omitted async arguments. Validate route pose and timing on the field.
3. **Measure and stabilize controller timing.** Record loop intervals before tuning; throttle diagnostic output and assess fixed-period scheduling only with measured data.

**Behavior-preserving candidates:** Adding measurement-only diagnostics to a non-competition test build and making existing async/sync intent explicit in comments or unchanged arguments can be done without changing the robot's command sequence. No control-loop or autonomous-logic change can be declared safe for competition from this static review alone. The vector-to-scalar read change is a low-risk candidate, but it still needs an equivalence check and on-robot validation.
