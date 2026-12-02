#pragma once
#include <Arduino.h>

// SRF05 / HY-SRF05: leave the OUT pin unconnected (separate TRIG and ECHO mode).
#define ULTRASONIC_PIN_TRIG 4
#define ULTRASONIC_PIN_ECHO 2   // interrupt-capable on Leonardo (also I2C SDA, so no I2C while used)

#define ULTRASONIC_MEASURE_INTERVAL_MILLI_SECONDS 100

// Echoes from further away than this count as "nothing in range".
#define ULTRASONIC_MAX_DISTANCE_MILLI_METER 1000

void ultrasonicInit();

// Call every loop. Never blocks: it starts a measurement every
// ULTRASONIC_MEASURE_INTERVAL_MILLI_SECONDS and picks up the result
// once the echo interrupt has timed it.
void doUltrasonicRoutine();

// Distance from the last measurement. Only valid when ultrasonicIsObjectInRange() is true.
float ultrasonicGetDistanceMilliMeter();

// False if the last measurement got no echo within ULTRASONIC_MAX_DISTANCE_MILLI_METER.
bool ultrasonicIsObjectInRange();
