#pragma once
#include <Arduino.h>

#define INPUT_PIN_TOGGLE_DRIVE 8
#define INPUT_PIN_TOGGLE_CALIBRATE 12

enum class INPUT_STATE{
    NAVIGATING,
    STOPPED,
    CALIBRATING,
};

void userInputUpdateStatus();

INPUT_STATE userInputGetState();

void userInputInit();