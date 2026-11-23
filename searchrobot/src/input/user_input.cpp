#include "user_input.h"


static INPUT_STATE state = INPUT_STATE::STOPPED;


void userInputUpdateStatus(){
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        state = INPUT_STATE::NAVIGATING;
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        state = INPUT_STATE::CALIBRATING;
    } else {
        state = INPUT_STATE::STOPPED;
    }
}

INPUT_STATE userInputGetState(){
    return state;
}


void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_DRIVE), userInputUpdateStatus, CHANGE);
    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_CALIBRATE), userInputUpdateStatus, CHANGE);
}