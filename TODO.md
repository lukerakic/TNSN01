# searchrobot TODO

Findings from the review on 2026-11-28. Ordered by dependency: each block stands on the previous one.

## 1. Drive (blocking)
- [x] 1a. Encoder ISR adds speed instead of ±1 tick (`drive.cpp:32-33`); direction from commanded direction
- [x] 1b. Units mixed: counts named mm; average progress and speed in counts, target in mm/s; one conversion boundary
- [x] 1c. Non-atomic reads of ISR variables (`driveGetAverageOdemetry`, `driveUpdateActualMotorSpeed`)
- [x] 1d. STOPPED never writes PWM 0 (`doStoppedRoutine`); `motorReset()` unused
- [x] 1e. Target 0 must give PWM exactly 0; no active reverse braking (P controller flips sign)
- [x] 1f. Feedforward + PI (anti-windup, integral reset on 0 / sign change); I/D currently per µs
- [x] 1g. Speed quantization (~5 ticks per 5 ms window): longer window or filter
- [x] 1h. First control step after a stop uses stale time and ticks (dt of seconds); `driveStop()` should refresh them

## 2. Main loop and start
- [x] 2a. `lastTime` never updated (`searchrobot.ino:91`); deltaTime = uptime
- [x] 2b. Nothing ever leaves STOPPED; user input mode never read (bridge input mode -> navigation)
- [x] 2c. `attachInterrupt` on pins 8/12 (not interrupt pins); polling only
- [x] 2d. Transition mechanism with entry actions (save odometry/time, reset angle, arm detector)
- [ ] 2e. Refuse NAVIGATING until the line sensor has been calibrated since power-on (otherwise raw values are used silently)
- [ ] 2f. Telemetry: a profile per test step (drive / line / navigation) chosen by a define; add mode, PWM, integral, ticks, D, control signal, detector phase, cell/heading/index, loop duration; plotter-friendly `label:value` format; labels in `F()`; getters in the modules

## 3. Linesensor detector lifecycle
- [x] 3a. Buffer cleared on navigation state change; pre-trigger evidence lost (`linesensor.cpp:216-219`); restart into same state doesn't reset; reset sets odometry reference to 0 instead of current
- [x] 3b. Detector keyed on navigation STATE and own phase; make it phase-only, armed by navigation
- [x] 3c. Valid-row count in ring buffer; `linesensorIsDetectingLine` reads cleared rows -> instant RECOVERING
- [x] 3d. `abnormalityStartIndex + ...;` missing `=` (`linesensor.cpp:175`)
- [x] 3e. Classifier vacuous truth (LINE_END -> STRAIGHT_T); use edge-dark length counting instead of AND
- [ ] 3f. Ignore/arm distance after a turn (re-trigger on same junction)
- [x] 3g. Overflow -> OFF leaves navigation stuck in Examining
- [x] 3h. Silent guarded phase setters; Consume -> WATCHING vs doc OFF
- [x] 3i. Row spacing 1 mm, trigger rows, window before trigger: reconcile doc vs code

## 4. Navigation
- [x] 4a. Turning end conditions inverted; AROUND never ends
- [x] 4b. Turn angle reference never set at entry; accumulates across turns
- [x] 4c. Aligning state (sensor-to-axle distance) before pivot
- [x] 4d. Turning ends on line under center (angle-only in gap cells moved to 4k)
- [x] 4e. Heading and cell never updated (heading done; cell moved to 4f)
- [x] 4f. Cell and route index per cell (round(distance / 300)), bounds check, finish
- [x] 4g. Conflict handling -> Stopped + print; MISSING/UNKNOWN handled
- [x] 4h. Per-state speeds instead of shared `speedAdjustmentValue`
- [ ] 4i. Timeouts / bounds in every waiting state (Examining, Turning, Recovering)
- [ ] 4j. Recovering implementation (stopgap now: transition to STOPPED)
- [ ] 4k. Gap cells (2,4), (3,3) via map expectation; turns in gap cells end on the angle alone
- [ ] 4l. Return leg to exit (route ends at (2,6)); `nextDirToExit`
- [ ] 4m. Heading hold on distance difference (dL - dR) for straight driving without line (Examining, gap cells)
- [x] 4n. No-map test strategy behind a compile-time `#define`: random exit at junctions, AROUND at line ends
- [x] 4o. Event prints, always on (not behind DEBUG): stop reason + pose in STOPPED's entry action, later a log per junction; reasons as `F()` strings
- [ ] 4p. Route-per-junction test strategy for uneven test courses: one `{expected feature, turn action}` per capture, index +1 per capture; strategy define replaces `NAVIGATION_USE_MAP`

## 5. Cleanup
- [x] 5a. Delete stale `src/utils/maze_data.h` (same include guard, different `Cell`)
- [x] 5b. `stateToString` -> `const char*`
- [x] 5c. `#define DARK_ABOVE 600;` trailing semicolons
- [x] 5d. `#pragma once` in `navigation.cpp`; redundant guard + pragma in `maze_data.h`
- [x] 5e. `linesensorClassify` takes buffer by value and shadows global; row helpers not `const`

## Measurements
- [ ] M1. COUNTS_PER_REV: 10 hand turns -> 9600?
- [ ] M2. Axle length (track width)
- [ ] M3. Sensor-to-axle distance
- [ ] M4. Max speed under load, and the PWM -> speed curve (deadband, k) for feedforward

## Only if testing shows the need
- Acceleration ramp on the targets in drive, if the wheels slip or the robot jerks at starts/stops (check: does Aligning's distance match a ruler?)
- Turning as a controller (pivot speed from the remaining angle, P first), if turns overshoot or stop short of the line (check: angle at the end of the turn vs target)
