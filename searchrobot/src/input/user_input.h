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

// Start or stop driving from the terminal. Only has an effect while both switches
// are off, and any switch change turns it off again so the switches stay in control.
void userInputSetSerialDrive(bool on);

bool userInputIsSerialDriveOn();

void userInputInit();