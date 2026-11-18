#pragma once
#include <Arduino.h>

#define OUTPUT_PIN_RIGHT_GO_FORWARD 6
#define OUTPUT_PIN_RIGHT_GO_BACKWARD 9
#define OUTPUT_PIN_LEFT_GO_FORWARD 10
#define OUTPUT_PIN_LEFT_GO_BACKWARD 11

#define INPUT_PIN_LEFT_IS_DRIVING 2      // interrupt-capable on Leonardo
#define INPUT_PIN_RIGHT_IS_DRIVING 7     // interrupt-capable on Leonardo

struct odometry_t {
    float leftMotorDistanceCountMilliMeter; 
    float rightMotorDistanceCountMilliMeter;
};

const int maxMotorSpeed = 255;             // 0-255
const float countsPerRev = 960.0;       // verify by turning the wheel one full turn by hand
const float wheelDiameterMm = 65.0;     // change to your wheel 

odometry_t driveGetOdometry(void);

void driveUpdateMotorSpeed(uint8_t controlSignalToMotorSpeedAdjustment);

void driveInit(void);