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

struct speed_t {
    uint8_t motorSpeedLeft;
    uint8_t motorSpeedRight;
    uint8_t baseMotorSpeed;
    int8_t motorSteeringAdjustmentValue;
};

const uint8_t MAX_MOTOR_SPEED = 50;             // 0-255

odometry_t driveGetOdometry();

speed_t driveGetMotorSpeed();

void driveUpdate();

void driveSetSteering(int8_t controlSignalToMotorSpeedAdjustment);

void driveSetBaseSpeed(uint8_t);

void driveInit();