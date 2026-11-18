#pragma once
#include <Arduino.h>

#define INPUT_PIN_TOGGLE_DRIVE 12

extern bool driveToggle;

void userInputPoll(void);

void userInputInit(void);