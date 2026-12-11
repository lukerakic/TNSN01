#pragma once
#include <Arduino.h>

// Signal wires (orange). Power the servos from their own 5V supply and
// connect its GND to the Arduino GND.
// The Servo library uses Timer1, which disables PWM on pins 9 and 10,
// so no motor pin may be on 9 or 10.
#define SERVO_PIN_CLAW 10
#define SERVO_PIN_ARM 9

// FS5106B: about 180 degrees of travel over 700..2300 us (Pololu product page).
// attach() maps 0..180 degrees onto this range and clamps every pulse to it.
// Pulses outside it make the servo drive toward a position it can't reach.
#define SERVO_MIN_PULSE_MICRO_SECONDS 700
#define SERVO_MAX_PULSE_MICRO_SECONDS 2300

// Position at startup. Same as the end of grab and lift.
#define SERVO_CLAW_START_ANGLE_DEGREES 50
#define SERVO_ARM_START_ANGLE_DEGREES 60

// Time given to each step of grab and lift before the next one starts, by the servo
// that moved in that step.
// FS5106B: about 0.18 s per 60 degrees at 4.8 V, so the 125 degree arm move takes ~0.4 s.
#define SERVO_GRAB_AND_LIFT_ARM_STEP_MILLI_SECONDS 1000
// The claw only moves 40 degrees (~0.12 s), plus a little time to grip.
#define SERVO_GRAB_AND_LIFT_CLAW_STEP_MILLI_SECONDS 250

void servosInit();

// 0..180 degrees, higher values are clamped to 180.
void servosSetClawAngle(uint8_t degrees);
void servosSetArmAngle(uint8_t degrees);

// Pulse width, clamped to SERVO_MIN/MAX_PULSE_MICRO_SECONDS.
void servosSetClawMicroSeconds(uint16_t microSeconds);
void servosSetArmMicroSeconds(uint16_t microSeconds);

uint16_t servosGetClawMicroSeconds();
uint16_t servosGetArmMicroSeconds();

// Grab and lift: arm 175, claw 10, arm 50, claw 50 (the claw rests at 50 before it).
// Start it once, then call doServosGrabAndLiftRoutine() every loop until done.
void servosStartGrabAndLift();
void doServosGrabAndLiftRoutine();
bool servosIsGrabAndLiftDone();
