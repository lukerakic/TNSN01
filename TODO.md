# searchrobot TODO

Findings from the review on 2026-11-28, updated 2026-12-05 after the hardware tests. Ordered by dependency: each block stands on the previous one.

## 1. Drive (blocking)
- [x] 1a. Encoder ISR adds speed instead of ±1 tick (`drive.cpp:32-33`); direction from commanded direction
- [x] 1b. Units mixed: counts named mm; average progress and speed in counts, target in mm/s; one conversion boundary
- [x] 1c. Non-atomic reads of ISR variables (`driveGetAverageOdemetry`, `driveUpdateActualMotorSpeed`)
- [x] 1d. STOPPED never writes PWM 0 (`doStoppedRoutine`); `motorReset()` unused
- [x] 1e. Target 0 must give PWM exactly 0; no active reverse braking (P controller flips sign)
- [x] 1f. Feedforward + PI (anti-windup, integral reset on 0 / sign change); I/D currently per µs
- [x] 1g. Speed quantization (~5 ticks per 5 ms window): longer window or filter
- [x] 1h. First control step after a stop uses stale time and ticks (dt of seconds); `driveStop()` should refresh them
- [ ] 1i. Speed measurement still coarse: 1 tick ≈ 0.21 mm ≈ 21 mm/s per 10 ms window, `SPEED_LOW_PASS_FILTER_K 1.0` (no filter); at 50 mm/s `act` jumps 38/57. Longer window or filter K ≈ 0.3-0.5. Before 1k
- [ ] 1j. Integral grows even with KI 0 and only resets on target 0 / sign change; reset on state change or large target change (otherwise FOLLOWING's I carries into EXAMING/ALIGNING)
- [ ] 1k. KI > 0 (after 1i, 1j): P-only leaves ~190 at target 200, ~45 at target 50; also covers the left wheel's higher start-up friction
- [ ] 1l. EXAMING doesn't slow down: from 200 to target 50 the P term goes negative -> PWM 0 -> robot coasts through the junction at 120-195 mm/s. Accept (and drop EXAMING_SPEED) or brake / slow down before the junction
- [ ] 1m. Saturation factor `targetSpeedScale`: same factor on both targets (keeps ratio), requested targets untouched, triggered on steady-state need (FF + KI·I) > ~230 PWM (not on P transients), down fast / up slow, 0.1 <= s <= 1, reset in `driveStop()`, `scale:` in telemetry. Protection for higher speeds / weak battery; not active at 200 mm/s
- [ ] 1n. `driveStop()` doesn't reset `controlSignalLeft/Right` -> stale PWM in telemetry after a stop

## 2. Main loop and start
- [x] 2a. `lastTime` never updated (`searchrobot.ino:91`); deltaTime = uptime
- [x] 2b. Nothing ever leaves STOPPED; user input mode never read (bridge input mode -> navigation)
- [x] 2c. `attachInterrupt` on pins 8/12 (not interrupt pins); polling only
- [x] 2d. Transition mechanism with entry actions (save odometry/time, reset angle, arm detector)
- [ ] 2e. Refuse NAVIGATING until the line sensor has been calibrated since power-on (otherwise raw values are used silently)
- [ ] 2f. Telemetry: a profile per test step (drive / line / navigation) chosen by a define; add mode, PWM, integral, ticks, D, control signal, detector phase, loop duration; plotter-friendly `label:value` format; labels in `F()`; getters in the modules. Navigation fields: 2g
- [ ] 2g. Navigation telemetry: fill `debugPrintNavigationTelemetry` with cell, heading, route index, planned and next turn action. Read-only getters in `navigation.h`; the next action is computed in navigation per strategy (ROUTE: route entry, MAP: `relativeTurn` to the route direction, RANDOM / end of route: UNKNOWN). Enum names via `turnActionToString` / `directionToString`, inline in `cell.h`, `F()` strings. The stop report uses the same getter and names (replaces 5g)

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
- [ ] 3j. Straight-through junctions sometimes classified `LINE` -> route index not advanced -> next junction "route turn not possible" (lab course runs 1-2, 2026-11-30; run 3 completed). Diagnose with 4q + row print (rows of the branch); then `MINIMUM_BRANCH_MM`, `DARK_ABOVE`/`LIGHT_BELOW` or junction speed (1l) (#16)
- [ ] 3k. Line following KP 3 / KD 0 works at 200 mm/s (KP 30 oscillated). If FOLLOWING is raised: add KD, start ≈ 15 × KP (derivative is per mm)
- [ ] 3l. Row undersampling: at high speed or in slow loops the rows end up further apart than 3 mm (~1.8 mm per loop at 200 mm/s, more when `loopMaxUs` spikes), so branches lose rows. Report the row spacing (`deltaOdometry` when a row is pushed) to debug like `debugReportLoopDuration`, print the max as `rowMaxMm` next to `loopMaxUs`; > ~4.5 mm is noticeably coarse, ≥ 6 mm skips a whole row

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
- [ ] 4k. Gap cells (2,4), (3,3) via map expectation; turns in gap cells end on the angle alone (#14)
- [ ] 4l. Return leg to exit (route ends at (2,6)); `nextDirToExit` (#15)
- [ ] 4m. Heading hold on distance difference (dL - dR) for straight driving without line (Examining, gap cells) (#14)
- [x] 4n. No-map test strategy behind a compile-time `#define`: random exit at junctions, AROUND at line ends
- [x] 4o. Event prints, always on (not behind DEBUG): stop reason + pose in STOPPED's entry action, later a log per junction; reasons as `F()` strings
- [x] 4p. Route strategy: one `TURN_ACTION` per capture (`ROUTE_FOR_STRATEGY_ROUTE` in `maze_data`), index +1 per accepted capture, conflict check against the feature; `NAVIGATION_STRATEGY_CHOICE` selects MAP / RANDOM / ROUTE
- [ ] 4q. Capture log per feature, always on: feature, route index, planned action, average odometry (the "log per junction" part of 4o)
- [ ] 4r. Cylinder pickup as a state chain like a junction: FOLLOWING (ultrasonic sees an object) -> confirm it is a cylinder (the "person", a wooden block) and not a wall: consistent readings, and the measured distance clearly shorter than the distance to the next wall ahead from the map (needs 4s, same distance lookup as 4t) -> APPROACHING (drive measured distance minus grab distance) -> GRABBING (servo sequence) -> FOLLOWING (#17)
- [ ] 4s. Localization in MAP mode: pose (cell, heading, progress since last junction) kept up to date continuously, not only at captures (printed by 2g); verify it after the recent changes (#18)
- [ ] 4t. Distance to the next junction from the map (needs 4s): slow down to EXAMING speed some distance before it, so the junction is examined at low speed and not overrun; fixes the coasting in 1l at its source (#19)
- [ ] 4u. Turn overshoot: the robot keeps rotating after TURNING ends (~27° at 200 mm/s pivot, ~120° total for a RIGHT, 2026-12-05), FOLLOWING loses the line -> false LINE_END. Pivot fast until the minimum angle, then search slowly; if it still overshoots, settle with targets 0 (driver short brake, check MDD3A truth table) before FOLLOWING

## 5. Cleanup
- [x] 5a. Delete stale `src/utils/maze_data.h` (same include guard, different `Cell`)
- [x] 5b. `stateToString` -> `const char*`
- [x] 5c. `#define DARK_ABOVE 600;` trailing semicolons
- [x] 5d. `#pragma once` in `navigation.cpp`; redundant guard + pragma in `maze_data.h`
- [x] 5e. `linesensorClassify` takes buffer by value and shadows global; row helpers not `const`
- [ ] 5f. Temporary route inside `planActionsFromFeatureWithStrategyRoute` -> `maze_data` as the lab test course (or remove)
- [ ] 5h. Remove commented-out debug prints (sensor values, turn angle) once diagnosis is done
- [ ] 5i. Remove the obstacle check from `searchrobot.ino` (orchestration in main); replaced by 4r
- [ ] 5j. `doServosGrabAndLiftRoutine()` is called from navigation's GRABBING routine; call it from the main loop every pass, navigation only starts it and checks done

## 6. Hardware
- [ ] 6a. Encoder noise at high motor current: without filter the odometry counted up to ~2x at 230-255 PWM. Stopgap: ISR glitch filter `ENCODER_MIN_TICK_INTERVAL_US 150` (safe up to ~470 mm/s). Odometry verified only up to ~160 PWM (~230 mm/s). Fix: external pull-ups ~4.7 kΩ on pins 3/7, 1-10 nF to GND, 100 nF across motor terminals, encoder wires away from motor wires; then re-run the encoder test and try lowering/removing the filter
- [ ] 6b. Line sensor reads darker under motor load (floor 400 -> ~990); workaround `DARK_ABOVE 850 / LIGHT_BELOW 750`. Same root cause as 6a (supply/ground); after the fix lower the thresholds (helps 3j)

## Measurements
- [ ] M1. COUNTS_PER_REV / wheel diameter: scale within ~5 % (100 PWM, 2 s: odometry 313 mm vs tape ~330, 2026-11-30). For exact: long run (100 PWM, 5 s) with precise tape, then `WHEEL_DIMATER_MM = 65 · tape / odometry`
- [x] M2. Axle length (track width): 178 mm (`AXEL_LENGTH_MM`)
- [x] M3. Sensor-to-axle distance: 62 mm (`SENSOR_TO_AXEL_LENGTH_MM`) -> aligning distance ≈ 40 mm
- [x] M4. PWM -> speed curve (`src/utils/encoder_test`, 2026-11-30): linear 40-160 PWM -> feedforward DB 12, K 0.655; v_max ≈ 390 mm/s at 255 (tape-verified); points 180-245 inflated by encoder noise (6a); left wheel starts at ~25 PWM, right at ~15. Note: left forward pin moved 10 -> 13 (other timer) afterwards; re-check the left curve. Half-empty battery run still to do

## Only if testing shows the need
- Acceleration ramp on the targets in drive, if the wheels slip or the robot jerks at starts/stops (check: does Aligning's distance match a ruler?)
- Turning as a controller (pivot speed from the remaining angle, P first), if 4u's two-speed pivot still overshoots or stops short of the line (check: angle at the end of the turn vs target)
- Active reverse braking in drive (reverses 1e), if 4u's slow search and settle leave too much overshoot; needs channel B, otherwise odometry counts the wrong direction while braking
- Encoder channel B for the real wheel direction, if odometry or the turn angle is wrong after pivots (a coasting wheel is counted in the commanded direction)
