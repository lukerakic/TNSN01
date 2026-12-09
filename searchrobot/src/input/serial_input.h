#pragma once
#include <Arduino.h>

// Commands from Serial Monitor. Type and press Enter:
//
//   drive     -> start navigating, same as the drive switch (both switches must be off)
//   stop      -> stop navigating that was started with 'drive'
//   exit      -> shortest-path exit from the tracked pose (while navigating)
//
// Servo test commands, only in MODE::IDLE (not driving or calibrating):
//
//   50        -> claw to 50 degrees
//   1500      -> claw to a 1500 us pulse
//   1 50      -> claw (servo 1) to 50 degrees
//   2 170     -> arm (servo 2) to 170 degrees
//   2 1200    -> arm to a 1200 us pulse
//
// 0..180 is degrees, SERVO_MIN/MAX_PULSE_MICRO_SECONDS is a pulse width in us.
// Servo commands typed in any other mode are thrown away.

// false compiles the whole module out (both functions below do nothing), which saves
// flash. The lever still selects the mode and exit mode still starts after the last
// cylinder; only the typed commands are gone. Can be false for runs without USB.
#define SERIAL_INPUT_ENABLED true

void serialInputPrintHelp();

// Call every loop. Reads characters without blocking and runs a command on Enter.
void doSerialInputRoutine();
