#include "user_input.h"

static bool driveToggle = false;

void userInputDriveTogglePoll(void){
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == HIGH)
        driveToggle = !driveToggle;
}

void userInputPoll(void){
    userInputDriveTogglePoll();
}

void userInputInit(void){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
}