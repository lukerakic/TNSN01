# searchrobot (TNSN01 Service Robotics, LTH)

Autonomous search-and-rescue robot for a 7x7 line maze. Arduino Leonardo, arduino-cli on Fedora.

## How I want to work with you

- I'm learning. Prefer explanations, hints, trade-offs and design discussion over finished code.
- I write the code myself unless I explicitly ask you to write it.
- When I paste code "for context", don't correct it. When I ask about compile errors in one file, answer only for that file.
- When I do ask for code: no comments unless I ask, and keep my naming.
- Discuss your recommendation and why; don't just list options.
- No commiting either

## Build

- From the repo root: `arduino-cli compile --fqbn arduino:avr:leonardo searchrobot/`
- Upload: add `-u -p <port>` (or `arduino-cli upload`), monitor with `arduino-cli monitor -p <port>`.
- Sketch code lives in `searchrobot/src/` subfolders; includes inside `src/` are relative (`"../drive/drive.h"`).

## Hardware

- Leonardo: 2560 B RAM. Interrupt pins 0,1,2,3,7. The Servo library takes Timer1, which disables PWM on 9 and 10.
- Motors: 2x DFRobot FIT0458 (120:1, 160 rpm no-load @ 6 V) via MDD3A.
  - Pins: right fwd 6, right back 9, left fwd 10, left back 11 (9 and 10 conflict with Servo).
  - Encoders: channel A only, left on pin 2, right on pin 7, RISING. Direction comes from the commanded direction.
  - COUNTS_PER_REV 960 (rising edges on A; verify: 10 hand turns should give 9600). Wheel 65 mm, about 0.213 mm per tick.
- Line sensor: Pololu QTR-8A, 6 of 8 sensors, pins A5..A0. sensorValues[0] = A5 = rightmost. readLineBlack position 0..5000, center 2500, returns 0/5000 when the line is lost (last side).
- User input: three-position lever, pin 8 = navigate, pin 12 = calibrate, middle = idle (polled, debounced 30 ms; no interrupts, 8 and 12 aren't interrupt pins).
- Unmeasured placeholders: axle length (track width, 100 mm placeholder), sensor-to-axle distance (sensor in front of the axle, guessed about 50 mm), max speed (estimate about 300 mm/s at 5 V under load; cruise about 200, examine/align about 100), feedforward deadband (40 PWM guess) and slope (0.72 PWM per mm/s guess).
- One loop pass is about 3 ms (QTR: 6 sensors x 4 samples x about 0.1 ms per analogRead), so roughly 1-2 passes per mm at 200 mm/s.

## Maze and mission

- 7x7 cells of 300 mm, (row, col), row 0 at top. Lines run between cell centers (solid black tape, 25 mm wide).
- Start and exit: cell (6,3). Exit is south. At the start the line leaves west (heading WEST).
- Line-free gap cells: (2,4) (a T without tape) and (3,3) (a straight without tape). Neighbors keep their half of the tape up to the gap edge.
- One crossing at (5,1). Known cylinder at (3,1). Two more cylinders are placed randomly and must be searched for. All three are carried at once, then back to the exit. Total time decides the score; max 6 min.
- Map: `cell.h` (Cell class: walls N,E,S,W in bits 0-3, lines in bits 4-7; DIRECTIONS is clockwise N,E,S,W; TURN_ACTION) and `maze_data.h/.cpp` (table defined once in the .cpp, `extern` in the header; EXPLORATION_ROUTE has one direction per cell-to-cell move).

## Architecture

- Modules: `drive` (motors, encoders, odometry, speed loop), `linesensor` (QTR, error, line correction, evidence buffer, junction detector), `navigation` (state machine, pose, map, plan), `input` (mode switch), `utils` (ring buffer, state).
- Information is pulled, never pushed. Navigation is the only module that writes STATE; others report and navigation decides.
- Two levels: the mode (MODE: IDLE / CALIBRATING / NAVIGATING, from the lever) and the navigation state (STATE: FOLLOWING, EXAMING, ALIGNING, TURNING, RECOVERING, STOPPED, UNKNOWN). The loop switches on the mode in `doMainRoutine`; IDLE and CALIBRATING call `driveStop()`.
- Run start: on the edge into NAVIGATING the loop calls `navigationStart()` (restart semantics: lever off and on = a new run from the start cell). `navigationStart()` calls `linesensorStart()` before transitioning to FOLLOWING.
- Loop order in NAVIGATING: read STATE once -> linesensor (every pass) -> navigation -> drive; then throttled telemetry. Each module keeps its own timing (drive every 10 ms with its own dt; linesensor rows every 3 mm). A shared control tick was considered and not needed now.
- Transitions: `navigationTransitionToState()` (static in navigation.cpp) is the only caller of `stateSetState()`. It saves the entry time and runs the new state's entry action.
- Units: mm, mm/s and degrees as float. Tick counts as long (volatile, copied with interrupts off). PWM as signed int16 clamped to +-255, written as uint8 magnitude.

### Drive

- Interface: set target speed per wheel (signed float mm/s), stop, distance per wheel (mm), average progress (mm), measured speed, stalled flag.
- Interrupts add the wheel's direction sign (+1/-1) per tick. The sign is set where PWM is written, keeps its last value on PWM 0 (coasting), starts at +1. Tick counters are `volatile long`, always copied with interrupts off; ticks are converted to mm in one helper, and only mm leave the module.
- Per control step (every 10 ms): measure speed (low-pass filter, off by default) -> feedforward (deadband + k x |target|, sign restored, 0 -> 0) + PI (I in seconds; anti-windup flag per wheel set at the end of the step when the output was limited; integral reset in the setter when the target becomes 0 or changes sign; D kept at 0) -> clamp +-255 -> PWM never opposite to the target, target 0 means PWM exactly 0 -> write PWM.
- Open-loop (feedforward only, KP = KI = 0) is the fallback if PI can't be tuned.
- Not implemented yet: scale both targets if one is unreachable (keeps the curve), acceleration ramp, stall check.

### Linesensor

- Error = (position - 2500) / 2500, so -1..1; negative means the line is to the right.
- Control signal: PD, no I (the clamp happens in navigation, and I would wind up across junctions). P is computed from the position on every pass; D per mm driven (speed independent), updated once per row, filtered. No D kick on start.
- The sensor position is read on every pass. Evidence rows: one 6-bit row per 3 mm of forward progress, pushed whatever the detector phase. Bit 0 = rightmost, hysteresis dark > 600 / light < 400, RingBuffer of 64 rows (about 190 mm) that counts its valid rows.
- The detector does not read STATE; it is driven only by its own phase, which navigation controls. Arm (WATCHING) always works and resets the detector: counters, captured result and buffer. Disarm (OFF) always works. Consume returns the result and goes to OFF. `linesensorStart()` resets for a new run (odometry reference = current, D).
- Phases: OFF -> arm -> WATCHING (3 rows of feature start: center + edge dark, or all light) -> RECORDING (counter reset; 3 rows of feature end: center only, or all light) -> CAPTURED (classified) -> consume -> OFF. If the body passes 63 rows: CAPTURED with UNKNOWN.
- Classification: the body runs from the trigger to just before the 3 end rows. Branch if an edge is dark in at least 12 mm of the body (counted, threshold in mm); straight if the center is dark in all 3 end rows. LINE_FEATURE values follow the L S R bits. No window before the trigger.
- Line visible: true while fewer than 3 valid rows; otherwise true if any of the last 3 rows has something dark.
- Postponed: ignore distance after arm (re-triggering is unlikely once Aligning exists).

### Navigation

- Pose: cell, heading (N,E,S,W), progress at the last junction. No sub-cell x/y and no in-between headings; angles exist only during maneuvers.
- States: Following, Examining, Aligning, Turning, Crossing gap, Recovering, Stopped. At most one transition per tick; entry actions save wheel distances and time.
- Following: ratio steering. a = clamp(correction, -1, 1); outer wheel = cruise, inner = cruise x (1 - |a|); negative a -> right wheel is inner. No wheel reversal while following.
- Examining: drive straight slowly with a heading hold (not PD). On CAPTURED: cells moved = round(distance since last junction / 300); advance the pose and the route index by that many cells; desired direction from the route -> relative turn -> consistency check (feature has the exit; skipped route letters were straight; later: the map's expected feature). Conflict -> Stopped + print everything (first version).
- Aligning (LEFT and RIGHT only; STRAIGHT goes to Following, AROUND needs no aligning): drive a fixed distance from the capture so the axle ends over the junction center. Distance = sensor-to-axle distance - (half tape width + end rows x row spacing), about 50 - 21.5 = 28 mm; a define built from the parts, checked positive at compile time.
- Entry actions today: Following = arm the detector; Aligning = target position (progress + aligning distance); Turning = detector off, angle 0, odometry reference; Stopped = print the stop report. Speeds are per-state defines in mm/s used directly in each routine (Following = cruise 200, Examining = 0.5 x cruise, Turning and Aligning fixed 60). Recovering is a stopgap that goes straight to Stopped. An UNKNOWN or LINE capture: UNKNOWN goes to Stopped, LINE (false trigger) back to Following without counting.
- Strategy: `planActionsFromFeature` chooses with `NAVIGATION_USE_MAP` (plain `if`, both compile) between `...WithMap` (cells = round(distance since last capture / 300), consistency/bounds checks, route lookup) and `...WithoutMap` (random allowed exit, for test courses with arbitrary junction spacing). Both use `lineFeatureAllowsTurnAction` (one table of exits). Conflicts set UNKNOWN + a stop reason. Planned: a GRABBING state for picking up cylinders.
- Stop report: every stop sets `stopReason` (an `F()` string); Stopped's entry action prints it with cell, heading, index, route direction, last feature and planned action (always, not behind DEBUG).
- Turning: angle = (dR - dL) / axle length x 180/pi, measured from state entry, positive = left. Targets: left +90, right -90, around 180 (pivots left). Ends when turned >= |target| - 30 deg and |line error| < 0.25; stops with a reason past |target| + 45 deg. In gap cells (4k, not built) it should end on the angle alone. The heading is updated when the turn ends (`newHeadingAfterAppliedTurnAction` in cell.h, the inverse of `relativeTurn`).
- Recovering: bounded search toward the last-seen side -> Following, or Stopped.
- Milestones: line following only -> random walk (pick a random existing exit, U-turn at line ends, dead-reckoned cell pose and a log per junction) -> map matching -> BFS planner to a target cell (replaces the fixed route) -> gaps -> cylinders.

## Code conventions

- `enum class` with UPPER_CASE names; enums need `};`. Name functions with a module prefix (`driveX`, `linesensorX`, `navigationX`).
- Module-internal functions and variables are `static` in the .cpp (avoids "multiple definition" link errors).
- Free functions defined in headers must be `inline`. Arrays: define in the .cpp, declare `extern` in the header.
- `#pragma once` in every header. Name functions return `const char*`.
- Constants as `#define` (not `constexpr`), for consistency; every define that is an expression gets outer parentheses. Tunables in physical units (mm, mm/s, degrees) with the unit in the name; derived values computed from the parts, checked with `static_assert` (with a message).
- Strings that are printed go in `F("...")` to keep them out of RAM.
- Sign conventions: robot-frame quantities are positive = left (math convention): turn angle, line error, steering, higher row bit. Map headings (DIRECTIONS) are clockwise (compass); convert only with `leftOf` / `rightOf` / `relativeTurn` / `newHeadingAfterAppliedTurnAction`, never arithmetic on the enum.

## Where we are (handoff, 2026-11-29)

- Progress is tracked in `TODO.md` (sections 1-3 done except 3f; section 4 mostly done; open: 2e, 2f steps 4-5, 3f, 4i, 4j, 4k, 4l, 4m, measurements M1-M4). Nothing has been tested on hardware yet.
- Next step: 4i, timeouts/bounds in every waiting state. Open question: measure limits in time or distance? (Think about a blocked wheel: PWM but no forward movement, so no rows are pushed and distance never grows.) `stateEntryTimeInMilliSeconds` is already saved in every transition for this.
- 2e: not needed now; the plan is to hardcode the calibration values later.
- 2f: telemetry lives in `src/utils/debug.h/.cpp` (`DEBUG`, `TELEMETRY_PROFILE`, interval). Done: common part (t, loopMaxUs, mode, state) and drive profile (ticks, dist, tgt, act, pwm, int). Deferred until those parts are tested: line profile (needs a D getter) and navigation profile (needs a getter struct).
- Working preferences learned along the way:
  - Keep `TODO.md` lean: no sub-steps, decisions or duplicates; ask before adding items. "Maybe needed" ideas go in its "Only if testing shows the need" section with the symptom that would trigger them (ramp, turning as a controller).
  - Don't build speculative features before hardware testing.
  - I suggest commit messages in the style `fix:` / `feature:` / `refactor:`; the user commits.
- Hardware test ladder, bottom up: 1) encoders (M1: 10 hand turns = 9600 ticks, drive profile in IDLE) 2) drive open loop (KP = KI = 0, fit feedforward deadband and k, M4) 3) line following on a straight line (tune KP/KD) 4) the detector (print rows and counters at captures) 5) Aligning and Turning (measure M2, M3), with `NAVIGATION_USE_MAP false` on a test course first.
- Reading the stop report: heading/direction 0 N, 1 E, 2 S, 3 W; feature 0 LINE, 1 LEFT_TURN, 2 RIGHT_TURN, 3 LEFT_T, 4 RIGHT_T, 5 STRAIGHT_T, 6 CROSSING, 7 LINE_END, 8 MISSING, 9 UNKNOWN; action 0 STRAIGHT, 1 LEFT, 2 RIGHT, 3 AROUND, 4 UNKNOWN. At the gap cells (2,4) and (3,3) the robot will stop with LINE_END until 4k.
- Compile with warnings: `arduino-cli compile --fqbn arduino:avr:leonardo --warnings all --clean searchrobot/` (the default hides warnings; the remaining ones come from QTR and the Arduino core).