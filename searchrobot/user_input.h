#pragma once
#include <Arduino.h>

#define INPUT_PIN_TOGGLE_DRIVE 8
#define INPUT_PIN_TOGGLE_CALIBRATE 12

enum class INPUT_STATE{
    NAVIGATING,
    CALIBRATING,
    STOPPED,
};

const char* userInputStateName(INPUT_STATE state);

INPUT_STATE userInputGetStatus();

void userInputSetStatus();

void userInputInit();