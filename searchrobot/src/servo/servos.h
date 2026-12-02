#pragma once
#include <Arduino.h>

// Signal wires (orange). Power the servos from their own 5V supply and
// connect its GND to the Arduino GND.
// The Servo library uses Timer1, which disables PWM on pins 9 and 10,
// so no motor pin may be on 9 or 10.
#define SERVO_PIN_1 9
#define SERVO_PIN_2 10

// Attaches both servos. The servos start getting pulses from here on
// and move to SERVO_START_ANGLE_DEGREES.
#define SERVO_START_ANGLE_DEGREES 90
void servosInit();

// 0..180 degrees, higher values are clamped to 180.
void servo1SetAngle(uint8_t degrees);
void servo2SetAngle(uint8_t degrees);
