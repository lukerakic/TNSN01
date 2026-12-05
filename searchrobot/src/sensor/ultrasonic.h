#pragma once
#include <Arduino.h>

// SRF05 / HY-SRF05: leave the OUT pin unconnected (separate TRIG and ECHO mode).
#define ULTRASONIC_PIN_TRIG 4
#define ULTRASONIC_PIN_ECHO 2   // interrupt-capable on Leonardo (also I2C SDA, so no I2C while used)

// The SRF05 datasheet asks for at least 50 ms between triggers so echoes from the
// previous ping have died out. Faster can give false close readings.
#define ULTRASONIC_MEASURE_INTERVAL_MILLI_SECONDS 50

// Echoes from further away than this, and measurements with no echo,
// are out of range. A single one is discarded and doesn't count toward the average.
#define ULTRASONIC_MAX_DISTANCE_MILLI_METER 1000

// This many out-of-range measurements in a row means nothing is in front:
// the average is cleared and the obstacle counts as gone.
#define ULTRASONIC_MISSES_FOR_NO_OBJECT 3

// The distance used everywhere is the average of the last this many valid measurements.
#define ULTRASONIC_AVERAGE_COUNT 3

// Obstacle detection on the averaged distance. The obstacle counts as gone only
// once the average is above the release distance, so it doesn't flicker at 80 mm.
#define ULTRASONIC_STOP_DISTANCE_MILLI_METER 80
#define ULTRASONIC_RELEASE_DISTANCE_MILLI_METER 100

void ultrasonicInit();

// Call every loop. Never blocks: it starts a measurement every
// ULTRASONIC_MEASURE_INTERVAL_MILLI_SECONDS and picks up the result
// once the echo interrupt has timed it.
void doUltrasonicRoutine();

// Average of the last ULTRASONIC_AVERAGE_COUNT valid measurements.
// Returns ULTRASONIC_MAX_DISTANCE_MILLI_METER when there is no object in front.
float ultrasonicGetDistanceMilliMeter();

// False before the first valid measurement and after ULTRASONIC_MISSES_FOR_NO_OBJECT
// out-of-range measurements in a row, until the next valid one.
bool ultrasonicIsObjectInRange();

// True from when the averaged distance drops below ULTRASONIC_STOP_DISTANCE_MILLI_METER
// until it rises above ULTRASONIC_RELEASE_DISTANCE_MILLI_METER.
bool ultrasonicIsObstacleClose();
