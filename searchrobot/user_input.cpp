#include "user_input.h"

static bool driveToggle = false;
static bool calibrateToggle = false;

void userInputDriveTogglePoll(void){
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        driveToggle = true;
    } else {
        driveToggle = false;
    }
}

void userInputCalibrateToggle(void){
    if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        calibrateToggle = true;
    } else {
        calibrateToggle = false;
    }
}

void userInputSetStatus(void){
    userInputDriveTogglePoll();
    userInputCalibrateToggle();
}

void userInputInit(void){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_DRIVE), userInputDriveTogglePoll, CHANGE);
    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_CALIBRATE), userInputCalibrateToggle, CHANGE);
}