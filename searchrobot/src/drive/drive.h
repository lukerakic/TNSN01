#pragma once
#include <Arduino.h>
#include "../utils/state.h"

// Motor pins avoid 9 and 10: the Servo library uses Timer1, which disables PWM on them.
#define OUTPUT_PIN_RIGHT_GO_FORWARD 6    // Timer4
#define OUTPUT_PIN_RIGHT_GO_BACKWARD 5   // Timer3
#define OUTPUT_PIN_LEFT_GO_FORWARD 13    // Timer4
#define OUTPUT_PIN_LEFT_GO_BACKWARD 11   // Timer0

#define INPUT_PIN_LEFT_IS_DRIVING 3     // interrupt-capable on Leonardo
#define INPUT_PIN_RIGHT_IS_DRIVING 7     // interrupt-capable on Leonardo

struct Odometry {
    float leftMotorDistanceMilliMeter; 
    float rightMotorDistanceMilliMeter;
};

struct EncoderTicks {
    long leftEncoderTicks;
    long rightEncoderTicks;
};

struct Speed {
    float targetMotorSpeedLeftMilliMeterPerSecond;
    float targetMotorSpeedRightMilliMeterPerSecond;
    float actualMotorSpeedLeftMilliMeterPerSecond;
    float actualMotorSpeedRightMilliMeterPerSecond;
};

struct MotorSignal{
    float errorLeftSpeed;
    float errorRightSpeed;
    float accumulatedErrorLeftSpeed;
    float accumulatedErrorRightSpeed;
    float lastErrorLeftSpeed;
    float lastErrorRightSpeed;
    int16_t controlSignalLeft;
    int16_t controlSignalRight;
};

void driveInit();

Odometry driveGetOdometry();

EncoderTicks driveGetEncoderTicks();

Speed driveGetMotorSpeed();

float driveGetAverageOdemetry();

MotorSignal driveGetMotorSignal();

void driveSetTargetMotorSpeed(float targetMotorSpeedLeft, float targetMotorSpeedRight);

void writeToLeftMotor(uint8_t valueLeftGoForward, uint8_t valueLeftGoBackward);

void writeToRightMotor(uint8_t valueRightGoForward, uint8_t valueRightGoBackward);

void motorReset();

void doDriveRoutine(STATE state);

void driveStop();

