# searchrobot (TNSN01 Service Robotics, LTH)

A student team's autonomous search-and-rescue robot for a 7x7 line maze. Arduino Leonardo, built with arduino-cli. Progress and open work live in `TODO.md`.

## The team

- Several people work on this repo, each on their own branch (e.g. `wip/<name>`, `<name>-on-wip/<other>`), merged through pull requests on GitHub. Several Claude sessions may be in use at once.
- Files can change between your turns because a teammate pushed or someone edited locally. Treat what's on disk as the current state, check `git log` before assuming who changed what, and never revert someone else's change; point it out instead.
- The person you're talking to may not have written the code in question. Say which commit or file it comes from rather than assuming it's theirs.
- Hardware is shared: the robot may be running someone else's build. Don't upload unless asked.

## Shared conventions

- Personal preferences (how much code Claude writes, whether it may commit, tone) belong in each person's own `CLAUDE.local.md` (git-ignored) or `~/.claude/CLAUDE.md`, not here. Teammates' sessions can behave differently; don't assume one person's preferences apply to everyone.
- Keep `TODO.md` lean: no sub-steps or duplicates, ask before adding items. "Maybe needed" ideas go under "Only if testing shows the need", with the symptom that would trigger them.

## Build

- Uploading and the serial monitor go through the Arduino IDE (open `searchrobot/searchrobot.ino`). The Leonardo is native USB, so the baud rate doesn't limit printing.
- To check that it compiles without the IDE: `arduino-cli compile --fqbn arduino:avr:leonardo searchrobot/` from the repo root (add `--warnings all --clean` to see warnings). Compiling only; don't upload from the CLI.
- Code lives in `searchrobot/src/<module>/`; includes inside `src/` are relative (`"../drive/drive.h"`). Every `.cpp` under `src/` is compiled, so optional code is switched off with `#if` inside the file.

## Hardware

- Leonardo: 2560 B RAM, interrupt pins 0, 1, 2, 3, 7. The Servo library takes Timer1, so no motor PWM on 9 or 10.
- Motors: 2x DFRobot FIT0458 (120:1) via MDD3A. Pins: right fwd 6, right back 5, left fwd 13, left back 11 (see `drive.h`).
- Encoders: channel A only, RISING, `INPUT_PULLUP`; left pin 3, right pin 7. Direction comes from the commanded direction. 960 counts per rev, wheel 65 mm (≈ 0.21 mm per tick).
- Line sensor: Pololu QTR-8A, 6 of 8 sensors on A5..A0. `sensorValues[0]` = A5 = rightmost. Read by our own code in `linesensor.cpp` with the same math as the Pololu QTRSensors library (no longer used): `linesensorReadLineBlack` gives 0..5000, center 2500.
- Ultrasonic SRF05: TRIG 4, ECHO 2. Servos (FS5106B): claw 10, arm 9.
- Input: three-position lever, pin 8 = navigate, pin 12 = calibrate, middle = idle (polled). Serial commands too (`serial_input.h`): `drive` / `stop`, `exit` to start the shortest exit route from the tracked pose while navigating, servo angles in IDLE. `SERIAL_INPUT_ENABLED` false compiles the module out (~2.6 KB flash); can be false for runs without USB.
- Measured: feedforward deadband 12 PWM, slope 0.655 PWM per mm/s (linear 40-160 PWM); v_max ≈ 390 mm/s at 255. Left wheel needs ~25 PWM to start, right ~15.
- Known issues (TODO 6): encoder noise at high motor current (stopgap: 150 µs glitch filter in the ISRs; odometry trusted up to ~160 PWM), and the line sensor reads darker under motor load (thresholds raised to 850/750).
- Geometry (`navigation.cpp`): axle length `AXEL_LENGTH_MM` 178 mm, sensor-to-axle `SENSOR_TO_AXEL_LENGTH_MM` 62 mm, so the aligning distance is ≈ 40 mm.

## Maze and mission

- 7x7 cells of 300 mm, (row, col), row 0 at top. Black tape (25 mm) between cell centers.
- Start and exit: (6,3), exit south; the line leaves west at the start (heading WEST).
- Gap cells without tape: (2,4) (a T) and (3,3) (a straight). One crossing at (5,1). Known cylinder at (3,1); two more placed randomly. All three are carried at once back to the exit; total time scores, max 6 min.

## Architecture

Modules (`searchrobot/src/`):
- `drive`: motors, encoders, odometry, per-wheel speed loop. Takes target speeds in mm/s.
- `sensor/linesensor`: QTR-8A reading and calibration, line error and steering signal, evidence rows, junction detector.
- `sensor/ultrasonic`: non-blocking distance to whatever is in front (SRF05, averaged), and an obstacle flag with stop/release hysteresis.
- `servo`: claw and arm servos, and a non-blocking grab-and-lift sequence for picking up a cylinder.
- `navigation`: the orchestrator. State machine, pose, map and strategy; decides what the other modules should do.
- `input`: mode from the lever, plus serial commands. `utils`: ring buffer, state, debug/telemetry, `encoder_test`.

How they fit together:
- `searchrobot.ino` stays lean: setup, reading the mode, and calling each module's continuous update (`doXRoutine`) every loop. No decision logic there.
- All continuous updates of every module are called from the main loop, never from another module.
- All orchestration lives in `navigation`. It pulls values from other modules (line feature, odometry, distance) and sets their targets or starts their actions (target speeds, arm/disarm detector, start grab), but doesn't run their updates.
- Navigation is the only writer of STATE, through `navigationTransitionToState()`, which saves the entry time and runs the entry action.
- Two levels: MODE (IDLE / CALIBRATING / NAVIGATING, from the lever or serial) and STATE (FOLLOWING, EXAMING, ALIGNING, TURNING, RECOVERING, GRABBING, STOPPED, UNKNOWN). Entering NAVIGATING calls `navigationStart()` (a new run from the start cell). Exit mode selects the shortest exit route from the current cell, then uses the normal movement states.
- Loop in NAVIGATING: read STATE once -> linesensor -> navigation -> drive; then throttled telemetry. Each module keeps its own timing.
- Units: mm, mm/s, degrees as float; ticks as `volatile long` copied with interrupts off; PWM as signed int16 clamped to ±255.

### Drive
- API in mm/s per wheel (`driveSetTargetMotorSpeed`), distances in mm; only mm leave the module.
- Every 10 ms: measure speed -> feedforward (deadband + k·|v|, 0 -> 0) + PI (anti-windup, I reset on target 0 / sign change) -> clamp -> PWM never opposite to the target (no active braking). KP 1, KI 0 for now.
- Decided: speeds stay absolute mm/s. A ratio-preserving saturation factor on both targets is designed (TODO 1m), not built.

### Linesensor
- Error = (position − 2500) / 2500, −1..1, positive = line to the left. PD control signal (D per mm driven); currently KP 3, KD 0.
- One 6-bit evidence row per `LINESENSOR_DISTANCE_BETWEEN_SCANS_MM` (3 mm) of progress, hysteresis `DARK_ABOVE`/`LIGHT_BELOW`, ring buffer of 64 rows. At most one row per loop.
- Detector, driven only by its phase (navigation arms/disarms it): WATCHING (feature start for 9 mm: center + an edge dark, or all light) -> RECORDING (feature end for 9 mm: center only, or all light) -> CAPTURED (classified) -> consume -> OFF. Overflow -> UNKNOWN. Branch = edge dark in ≥ `MINIMUM_BRANCH_MM` (15 mm); straight = center dark in the end rows. `LINE` means a false alarm.
- Calibration is hardcoded per `TERRAIN` in `linesensor.cpp` (1 = maze, 2 = lab tape). A CALIBRATING sweep prints paste-ready arrays and then reloads the saved values.

### Navigation
- FOLLOWING: ratio steering, inner wheel = speed·(1 − |u|). EXAMING: straight at fixed speed until CAPTURED, then plan. ALIGNING (LEFT/RIGHT only): drive sensor-to-axle minus capture distance so the axle is over the junction. TURNING: pivot; angle from (dR − dL) / axle; ends past target − 30° with the line centered under the center sensors, stops past target + 45°. GRABBING: servo grab-and-lift, then STOPPED. RECOVERING: stopgap -> STOPPED.
- Strategy by `NAVIGATION_STRATEGY_CHOICE`: MAP (cells = round(distance / 300) along the exploration route), RANDOM (random allowed exit), ROUTE (one `TURN_ACTION` per accepted capture; currently a temporary lab route inside the function). EXITING follows each cell's precomputed shortest-next-direction to the exit. All check the feature with `lineFeatureAllowsTurnAction`; a conflict sets a stop reason and goes to STOPPED.
- Speeds are per-state defines in mm/s (FOLLOWING 200, EXAMING 50, ALIGNING 50, TURNING 100).

## Code conventions

- `enum class` with UPPER_CASE values. Functions carry a module prefix (`driveX`, `linesensorX`, `navigationX`); per-loop work is `doXRoutine`.
- Module-internal functions and variables are `static` in the .cpp. Header functions are `inline`. Arrays are defined in the .cpp and declared `extern` in the header (the length too). `#pragma once` everywhere.
- Constants as `#define`, expressions in outer parentheses, physical units in the name (`_MM`, `_MM_PER_SECOND`, `_DEGREES`). Derived values are computed from their parts and checked with `static_assert`.
- Printed strings in `F("...")`.
- All printing goes through `src/utils/debug.h`: messages with `DEBUG_PRINT(...)` / `DEBUG_PRINTLN(...)` (any number of arguments, on with `DEBUG_MESSAGES`), telemetry in `debug.cpp` (on with `DEBUG_TELEMETRY`). No `Serial.print` in other modules. Both flags false for runs without USB.
- Events are one line `event:<name>,label:value,...`; enums printed by name (`lineFeatureToString`, `turnActionToString`, `directionToString`).
- `xToString` helpers return `F()` strings and are defined in a .cpp with `__attribute__((noinline))`: with LTO the compiler otherwise copies the switch into every call site, which costs flash.
- Robot-frame quantities are positive = left (turn angle, line error, steering, higher row bit). Map headings (DIRECTIONS) are clockwise N, E, S, W; convert only with `leftOf` / `rightOf` / `relativeTurn` / `newHeadingAfterAppliedTurnAction`.

## Testing and debugging

- Telemetry: `src/utils/debug.h` (`DEBUG_TELEMETRY`, `TELEMETRY_PROFILE`, interval 500 ms), `label:value` lines starting with `t:`. Common: loopAvgUs, loopMaxUs, mmPerLoop, rowLagMaxMm, mode, state. Drive profile: ticks, dist, tgt, act, pwm, int.
- Events (`DEBUG_MESSAGES`): `stop` (on STOPPED: reason, cell, heading, index, next turn in the route, feature, action), `capture` (detector overflow: feature and the evidence rows), `turnStart`, `turning` (every 250 ms), `turnStall`, `objectDetected`, `approachDone`, `cylinder`, `exiting`. Example: `event:stop,reason:end of route,row:6,col:3,heading:WEST,index:5,routeTurn:LEFT,feature:LINE_END,action:UNKNOWN`.
- Motor curve: `src/utils/encoder_test.h` (`ENCODER_TEST`). Not included by `searchrobot.ino`; to run it, include it and call `encoderTestHandleLoop()` in `loop()`. Check odometry against a tape measure.
- Test logs (`*.txt`) are git-ignored.
