#include "src/input/user_input.h"
#include "src/utils/state.h"

void userInputSetStatus(){
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        stateSetState(STATE::FOLLOWING);
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        stateSetState(STATE::CALIBRATING);
    } else {
        stateSetState(STATE::STOPPED);
    }
}

void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_DRIVE), userInputSetStatus, CHANGE);
    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_CALIBRATE), userInputSetStatus, CHANGE);
}