#pragma once
#include <Arduino.h>

#define input_go_forward 12
#define input_go_backward 8
#define output_right_go_forward 6
#define output_right_go_backward 9
#define output_left_go_forward 10
#define output_left_go_backward 11

#define input_left_is_driving 2      // interrupt-capable on Leonardo
#define input_right_is_driving 7     // interrupt-capable on Leonardo

const int maxMotorSpeed = 200;             // 0-255
const float countsPerRev = 960.0;       // verify by turning the wheel one full turn by hand
const float wheelDiameterMm = 65.0;     // change to your wheel 

void leftISR();

void rightISR();

float getDistanceMm(volatile long &count);

void setDirection(Direction dir);