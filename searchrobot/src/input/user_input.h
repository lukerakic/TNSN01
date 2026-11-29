#pragma once
#include <Arduino.h>

#define INPUT_PIN_TOGGLE_DRIVE 8
#define INPUT_PIN_TOGGLE_CALIBRATE 12

enum class MODE{
    NAVIGATING,
    IDLE,
    CALIBRATING,
};

void userInputUpdateStatus();

MODE userInputGetState();

void userInputInit();