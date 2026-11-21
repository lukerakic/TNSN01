#pragma once
#include <Arduino.h>

#define INPUT_PIN_TOGGLE_DRIVE 8
#define INPUT_PIN_TOGGLE_CALIBRATE 12

extern bool driveToggle;
extern bool calibrateToggle;

void userInputSetStatus(void);

void userInputInit(void);